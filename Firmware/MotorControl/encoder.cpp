
#include "odrive_main.h"
#include <Drivers/STM32/stm32_system.h>
#include <bitset>

Encoder::Encoder(TIM_HandleTypeDef* timer, Stm32Gpio index_gpio,
                 Stm32Gpio hallA_gpio, Stm32Gpio hallB_gpio, Stm32Gpio hallC_gpio,
                 Stm32SpiArbiter* spi_arbiter) :
        timer_(timer), index_gpio_(index_gpio),
        hallA_gpio_(hallA_gpio), hallB_gpio_(hallB_gpio), hallC_gpio_(hallC_gpio),
        spi_arbiter_(spi_arbiter)
{
}

static void enc_index_cb_wrapper(void* ctx) {
    reinterpret_cast<Encoder*>(ctx)->enc_index_cb();
}

// v1.1 uses TIM2 CH1/CH2 on the CS pins. TIM2 is center-aligned for the
// brake PWM, so its capture requests sample the free-running TIM5 clock.
#if BOARD_V11
static TIM_HandleTypeDef& pwm_capture_timer = htim2;
static const uint32_t pwm_capture_af = GPIO_AF1_TIM2;
static const uint32_t pwm_dma_channel = DMA_CHANNEL_3;
static DMA_Stream_TypeDef* const pwm_dma_streams[] = {DMA1_Stream5, DMA1_Stream6};
static const IRQn_Type pwm_dma_irqs[] = {DMA1_Stream5_IRQn, DMA1_Stream6_IRQn};
static volatile uint32_t pwm_timestamps[2] = {};
#else
// Legacy boards keep TIM5 CH1/CH2 and capture the AB count via UART4's DMA streams.
static TIM_HandleTypeDef& pwm_capture_timer = htim5;
static const uint32_t pwm_capture_af = GPIO_AF2_TIM5;
static const uint32_t pwm_dma_channel = DMA_CHANNEL_6;
static DMA_Stream_TypeDef* const pwm_dma_streams[] = {DMA1_Stream2, DMA1_Stream4};
static const IRQn_Type pwm_dma_irqs[] = {DMA1_Stream2_IRQn, DMA1_Stream4_IRQn};
static volatile uint32_t pwm_counts[2] = {};
#endif
static Encoder* pwm_owners[2] = {};

static uint32_t pwm_take_dma_flags(unsigned channel) {
#if BOARD_V11
    unsigned shift = channel ? 16 : 6;
    uint32_t flags = DMA1->HISR >> shift;
    DMA1->HIFCR = 0x3d << shift;
#else
    uint32_t flags = channel ? DMA1->HISR : (DMA1->LISR >> 16);
    if (channel) DMA1->HIFCR = 0x3d; else DMA1->LIFCR = 0x3d << 16;
#endif
    return flags;
}

extern "C" bool encoder_pwm_dma_irq(unsigned channel) {
    if (channel >= 2 || !pwm_owners[channel]) return false;
    pwm_owners[channel]->pwm_edge();
    return true;
}

bool Encoder::apply_config(ODriveIntf::MotorIntf::MotorType motor_type) {
    config_.parent = this;

    update_pll_gains();

    if (config_.pre_calibrated) {
        if (config_.mode == Encoder::MODE_HALL && config_.hall_polarity_calibrated)
            is_ready_ = true;
        if (config_.mode == Encoder::MODE_SINCOS)
            is_ready_ = true;
        if (motor_type == Motor::MOTOR_TYPE_ACIM)
            is_ready_ = true;
    }

    return true;
}

void Encoder::Config_t::set_mode(Mode value) {
    if (mode == value) return;
    CRITICAL_SECTION() {
        if (parent->axis_->current_state_ != Axis::AXIS_STATE_IDLE || parent->axis_->motor_.is_armed_) {
            parent->set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
            return;
        }
        // The incremental and ABZP modes use the same AB counter and Z reference.
        const bool preserve_index_reference = parent->config_matches_mode() &&
                ((mode == MODE_INCREMENTAL && value == MODE_ABZP) ||
                 (mode == MODE_ABZP && value == MODE_INCREMENTAL)) &&
                pre_calibrated && use_index && use_index_offset &&
                (direction == 1 || direction == -1);
        mode = value;
        pre_calibrated = preserve_index_reference;
        hall_polarity_calibrated = false;
        hall_ab_calibration = {};
        pwm_phase_calibrated = false;
        parent->pwm_phase_initialized_ = false;
        parent->pwm_capture_active_ = false;
        parent->pwm_stop();
        if (!preserve_index_reference) {
            direction = 0;
            phase_offset = 0;
            phase_offset_float = 0.0f;
            use_index = false;
        }
        hall_edge_phcnt = hall_edge_defaults;
        parent->is_ready_ = false;
        parent->index_found_ = false;
        parent->index_pending_ = false;
        parent->hall_ab_offset_valid_ = false;
        parent->hall_ab_tracker_ = {};
        parent->mode_changed_ = true;
        parent->stop_idx_capture();
    }
}

void Encoder::Config_t::set_use_index(bool value) {
    if (value && mode != MODE_INCREMENTAL && mode != MODE_ABZP) {
        parent->set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        return;
    }
    use_index = value;
    parent->set_idx_subscribe();
}

void Encoder::Config_t::set_abs_spi_cs_gpio_pin(uint16_t value) {
    if (abs_spi_cs_gpio_pin == value) return;
    CRITICAL_SECTION() {
        if (parent->axis_->current_state_ != Axis::AXIS_STATE_IDLE || parent->axis_->motor_.is_armed_) {
            parent->set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
            return;
        }
        abs_spi_cs_gpio_pin = value;
        pre_calibrated = false;
        parent->is_ready_ = false;
        parent->mode_changed_ = true;
    }
}

bool Encoder::Config_t::prepare_pwm_config_change() {
    if (parent->axis_->current_state_ != Axis::AXIS_STATE_IDLE || parent->axis_->motor_.is_armed_) {
        parent->set_error(ERROR_PWM_CONFIG);
        return false;
    }
    pwm_phase_calibrated = false;
    if (parent->mode_ == MODE_ABZP) {
        parent->is_ready_ = parent->pwm_phase_initialized_ = false;
        parent->pwm_startup_.reset();
    }
    return true;
}

void Encoder::Config_t::set_pwm_phase_calibrated(bool value) {
    CRITICAL_SECTION() {
        if (pwm_phase_calibrated == value) return;
        if (!prepare_pwm_config_change()) return;
        if (value && !pwm_phase::Mapping{pwm_counts_per_period, pwm_duty_min,
                pwm_duty_max, pwm_direction, pwm_count_offset}.valid(cpr, parent->axis_->motor_.config_.pole_pairs)) {
            parent->set_error(ERROR_PWM_CONFIG);
            return;
        }
        pwm_phase_calibrated = value;
        parent->set_idx_subscribe();
    }
}

void Encoder::Config_t::set_pwm_gpio_pin(uint16_t value) {
    if (pwm_gpio_pin == value) return;
    CRITICAL_SECTION() {
        if (!prepare_pwm_config_change()) return;
        pwm_gpio_pin = value;
        parent->mode_changed_ = true;
        parent->pwm_stop();
        parent->pwm_capture_active_ = false;
    }
}

bool Encoder::validate_pwm_config() {
    auto pin = config_.pwm_gpio_pin;
    if (pin >= GPIO_COUNT || !get_gpio(pin) || config_.cpr <= 0 ||
            axis_->motor_.config_.pole_pairs <= 0 ||
            (config_.cpr % axis_->motor_.config_.pole_pairs != 0 &&
             config_.pwm_counts_per_period != config_.cpr)) return false;
#if HW_VERSION_MAJOR != 3 || HW_VERSION_MINOR < 3
    return false;
#endif
#if BOARD_V11
    if (pin != 7u + axis_->axis_num_) return false;
#else
    if (pin != 1 && pin != 2) return false;
    if (fibre::is_endpoint_ref_valid(odrv.config_.pwm_mappings[pin - 1].endpoint)) return false;
    if (odrv.config_.enable_uart_a) return false;
#endif
    auto gpio_mode = odrv.config_.gpio_modes[pin];
    if (gpio_mode != ODrive::GPIO_MODE_DIGITAL && gpio_mode != ODrive::GPIO_MODE_DIGITAL_PULL_UP &&
            gpio_mode != ODrive::GPIO_MODE_DIGITAL_PULL_DOWN) return false;
    if (odrv.config_.error_gpio_pin == pin) return false;
    for (const auto& axis : axes) {
        const auto& encoder = axis.encoder_;
        if ((encoder.config_.mode & MODE_FLAG_ABS) && encoder.config_.abs_spi_cs_gpio_pin == pin) return false;
        if (&axis != axis_ && encoder.config_.mode == MODE_ABZP &&
                encoder.config_.pwm_gpio_pin == pin) return false;
        if ((axis.config_.enable_step_dir || axis.config_.step_dir_always_on) &&
                (axis.config_.step_gpio_pin == pin || axis.config_.dir_gpio_pin == pin)) return false;
        if ((axis.min_endstop_.config_.enabled && axis.min_endstop_.config_.gpio_num == pin) ||
            (axis.max_endstop_.config_.enabled && axis.max_endstop_.config_.gpio_num == pin) ||
            axis.mechanical_brake_.config_.gpio_num == pin) return false;
    }
    return !config_.pwm_phase_calibrated || pwm_phase::Mapping{config_.pwm_counts_per_period,
        config_.pwm_duty_min, config_.pwm_duty_max, config_.pwm_direction, config_.pwm_count_offset}.valid(
            config_.cpr, axis_->motor_.config_.pole_pairs);
}

void Encoder::Config_t::set_pwm_counts_per_period(int32_t value) {
    CRITICAL_SECTION() {
        if (pwm_counts_per_period != value && prepare_pwm_config_change()) pwm_counts_per_period = value;
    }
}

void Encoder::Config_t::set_pwm_duty_min(float value) {
    CRITICAL_SECTION() {
        if (pwm_duty_min != value && prepare_pwm_config_change()) pwm_duty_min = value;
    }
}

void Encoder::Config_t::set_pwm_duty_max(float value) {
    CRITICAL_SECTION() {
        if (pwm_duty_max != value && prepare_pwm_config_change()) pwm_duty_max = value;
    }
}

void Encoder::Config_t::set_pwm_direction(int32_t value) {
    CRITICAL_SECTION() {
        if (pwm_direction != value && prepare_pwm_config_change()) pwm_direction = value;
    }
}

void Encoder::Config_t::set_pwm_count_offset(float value) {
    CRITICAL_SECTION() {
        if (pwm_count_offset != value && prepare_pwm_config_change()) pwm_count_offset = value;
    }
}

bool Encoder::config_matches_mode() {
    if (mode_changed_ || config_.mode != mode_) {
        is_ready_ = false;
        return false;
    }
    return true;
}

bool Encoder::validate_config() {
    if (config_.cpr <= 0) return false;
    switch (mode_) {
        case MODE_INCREMENTAL:
            return true;
        case MODE_ABZP:
            return validate_pwm_config();
        case MODE_HALL:
            return axis_->motor_.config_.pole_pairs > 0 &&
                   static_cast<int64_t>(config_.cpr) == 6LL * axis_->motor_.config_.pole_pairs;
        case MODE_HALL_AB:
            return uses_dedicated_hall && axis_->motor_.config_.pole_pairs > 0 &&
                   axis_->motor_.config_.motor_type == Motor::MOTOR_TYPE_HIGH_CURRENT &&
                   axis_->controller_.config_.load_encoder_axis == axis_->axis_num_;
        case MODE_SINCOS: {
            auto sin = config_.sincos_gpio_pin_sin;
            auto cos = config_.sincos_gpio_pin_cos;
            return config_.cpr == 6283 && sin != cos && sin < GPIO_COUNT && cos < GPIO_COUNT &&
                   get_gpio(sin) && get_gpio(cos) &&
                   channel_from_gpio(get_gpio(sin)) != UINT16_MAX &&
                   channel_from_gpio(get_gpio(cos)) != UINT16_MAX &&
                   odrv.config_.gpio_modes[sin] == ODrive::GPIO_MODE_ANALOG_IN &&
                   odrv.config_.gpio_modes[cos] == ODrive::GPIO_MODE_ANALOG_IN &&
                   !(odrv.config_.enable_uart_a && (sin == 1 || sin == 2 || cos == 1 || cos == 2));
        }
        case MODE_SPI_ABS_CUI:
        case MODE_SPI_ABS_AMS:
        case MODE_SPI_ABS_RLS:
        case MODE_SPI_ABS_MA732:
        case MODE_SPI_ABS_AEAT: {
            // shortcut: AEAT uses a 12-bit SSI position plus status/parity in one word;
            // add variable-length SSI framing before supporting other resolutions.
            if (mode_ == MODE_SPI_ABS_CUI) {
                if (config_.cpr != 4096 && config_.cpr != 16384) return false;
            } else if (config_.cpr != (mode_ == MODE_SPI_ABS_AEAT ? 4096 : 16384)) return false;
            auto cs = config_.abs_spi_cs_gpio_pin;
            if (cs >= GPIO_COUNT || !get_gpio(cs) ||
                cs == odrv.config_.error_gpio_pin ||
                odrv.config_.gpio_modes[cs] != ODrive::GPIO_MODE_DIGITAL) return false;
#if BOARD_V11
            if (cs != 7 && cs != 8) return false;
#endif
            for (const auto& axis : axes) {
                if (&axis == axis_) continue;
                if (axis.encoder_.config_.mode == MODE_ABZP && axis.encoder_.config_.pwm_gpio_pin == cs) return false;
                if ((axis.encoder_.config_.mode & MODE_FLAG_ABS) &&
                    axis.encoder_.config_.abs_spi_cs_gpio_pin == cs) return false;
            }
            return true;
        }
        default:
            return false;
    }
}

void Encoder::setup() {
    mode_ = config_.mode;
    if (mode_ != MODE_INCREMENTAL && mode_ != MODE_ABZP) config_.use_index = false;
    if (!validate_config()) {
        is_ready_ = false;
        set_error(mode_ == MODE_ABZP ? ERROR_PWM_CONFIG : ERROR_UNSUPPORTED_ENCODER_MODE);
        return;
    }
    if (mode_ == MODE_HALL_AB || mode_ == MODE_ABZP) {
        is_ready_ = false; // wait for the selected startup reference
        hall_ab_offset_valid_ = false;
        hall_ab_tracker_ = {};
    }
    if (mode_ == MODE_HALL_AB)
        hall_ab_tracker_.prepare(config_.hall_ab_calibration);
    if (mode_ == MODE_INCREMENTAL || mode_ == MODE_HALL_AB || mode_ == MODE_ABZP)
        HAL_TIM_Encoder_Start(timer_, TIM_CHANNEL_ALL);
#if BOARD_V11
    if (axis_->axis_num_ == 0 && (mode_ == MODE_INCREMENTAL || mode_ == MODE_ABZP)) {
        GPIO_InitTypeDef gpio{};
        gpio.Pin = index_gpio_.pin_mask_;
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pull = GPIO_PULLDOWN;
        gpio.Alternate = GPIO_AF2_TIM3;
        HAL_GPIO_Init(index_gpio_.port_, &gpio);
        HAL_NVIC_SetPriority(TIM3_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(TIM3_IRQn);
    }
#endif
    set_idx_subscribe();
    if (mode_ == MODE_ABZP) pwm_setup();

    spi_task_.config = {
        .Mode = SPI_MODE_MASTER,
        .Direction = SPI_DIRECTION_2LINES,
        .DataSize = SPI_DATASIZE_16BIT,
        .CLKPolarity = (mode_ == MODE_SPI_ABS_AEAT || mode_ == MODE_SPI_ABS_MA732) ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW,
        .CLKPhase = mode_ == MODE_SPI_ABS_AEAT ? SPI_PHASE_1EDGE : SPI_PHASE_2EDGE,
        .NSS = SPI_NSS_SOFT,
        .BaudRatePrescaler = mode_ == MODE_SPI_ABS_CUI ? SPI_BAUDRATEPRESCALER_32 : SPI_BAUDRATEPRESCALER_16,
        .FirstBit = SPI_FIRSTBIT_MSB,
        .TIMode = SPI_TIMODE_DISABLE,
        .CRCCalculation = SPI_CRCCALCULATION_DISABLE,
        .CRCPolynomial = 10,
    };

    spi_task_.cs_delay_us = mode_ == MODE_SPI_ABS_AEAT ? 1 : 0;

    if (mode_ == MODE_SPI_ABS_MA732) {
        abs_spi_dma_tx_[0] = 0x0000;
    }

    if(mode_ & MODE_FLAG_ABS){
        abs_spi_cs_pin_init();
        if (mode_ == MODE_SPI_ABS_AEAT) osDelay(3); // NSL high after power-up.

        if (axis_->controller_.config_.anticogging.pre_calibrated) {
            axis_->controller_.anticogging_valid_ = true;
        }
    }
}

void Encoder::set_error(Error error) {
    if (mode_ == MODE_ABZP) {
        pwm_phase_initialized_ = false;
        pwm_startup_.reset();
    }
    if (mode_ == MODE_HALL_AB || mode_ == MODE_ABZP) {
        is_ready_ = false;
        hall_ab_offset_valid_ = false;
        hall_ab_tracker_.ready = false;
        hall_ab_tracker_.locked = false;
        hall_ab_tracker_.failed = true;
        phase_.reset();
        phase_vel_.reset();
        axis_->motor_.disarm();
    }
    vel_estimate_valid_ = false;
    pos_estimate_valid_ = false;
    error_ |= error;
    axis_->error_ |= Axis::ERROR_ENCODER_FAILED;
}

bool Encoder::do_checks(){
    return config_matches_mode() && error_ == ERROR_NONE;
}

//--------------------
// Hardware Dependent
//--------------------

// Triggered when an encoder passes over the "Index" pin
// TODO: only arm index edge interrupt when we know encoder has powered up
// (maybe by attaching the interrupt on start search, synergistic with following)
void Encoder::enc_index_cb() {
    if (config_matches_mode() && (mode_ == MODE_INCREMENTAL || mode_ == MODE_ABZP) && config_.use_index) {
        // Only publish the edge here: resetting counters can interrupt update().
        index_count_ = static_cast<uint16_t>(timer_->Instance->CNT);
        index_capture_ab_ = static_cast<int32_t>(static_cast<uint32_t>(shadow_count_) +
                hall_ab::delta16(index_count_, static_cast<uint16_t>(shadow_count_)));
        index_pending_ = true;
    }
    stop_idx_capture();
}

#if BOARD_V11
void Encoder::on_index_capture() {
    const uint32_t cycles = DWT->CYCCNT;
    const uint32_t status = TIM3->SR;
    const uint32_t edges = status & (TIM_SR_CC3IF | TIM_SR_CC4IF);
    const uint32_t overcapture = TIM_SR_CC3OF | TIM_SR_CC4OF;
    if (!(TIM3->DIER & TIM_DIER_CC4IE)) return;
    const uint16_t rise_count = (edges & TIM_SR_CC4IF) ? static_cast<uint16_t>(TIM3->CCR4) : 0;
    if (edges & TIM_SR_CC3IF) (void)TIM3->CCR3;
    if (((status | TIM3->SR) & overcapture) || edges == (TIM_SR_CC3IF | TIM_SR_CC4IF)) {
        TIM3->SR = ~overcapture;
        index_have_rise_ = false;
        ++index_rejected_pulses_;
        return;
    }
    if (edges == TIM_SR_CC4IF) {
        index_rise_count_ = rise_count;
        index_rise_ab_ = static_cast<int32_t>(static_cast<uint32_t>(shadow_count_) +
                hall_ab::delta16(rise_count, static_cast<uint16_t>(shadow_count_)));
        index_rise_cycles_ = cycles;
        index_have_rise_ = true;
    } else if (edges == TIM_SR_CC3IF && index_have_rise_) {
        index_have_rise_ = false;
        uint32_t width_cycles = cycles - index_rise_cycles_;
        // Reject residual spikes after the hardware filter. Keep the rising AB
        // count as the index; the falling edge only qualifies the pulse.
        if (width_cycles < SystemCoreClock / 100000u) {
            ++index_rejected_pulses_;
            return;
        }
        if (config_matches_mode() && config_.use_index) {
            index_count_ = index_rise_count_;
            index_capture_ab_ = index_rise_ab_;
            index_pulse_width_cycles_ = width_cycles;
            index_pending_ = true;
        }
        stop_idx_capture();
    }
}

extern "C" void TIM3_IRQHandler(void) {
    COUNT_IRQ(TIM3_IRQn);
    encoders[0].on_index_capture();
}
#endif

void Encoder::apply_index_event() {
    CRITICAL_SECTION() {
        if (!index_pending_) return;
        index_pending_ = false;
        if (!config_.use_index || (mode_ != MODE_INCREMENTAL && mode_ != MODE_ABZP)) return;
        int32_t relative_shadow = hall_ab::delta16(static_cast<uint16_t>(shadow_count_), index_count_);
        int32_t relative_sample = hall_ab::delta16(static_cast<uint16_t>(tim_cnt_sample_), index_count_);
#if BOARD_V11
        if (axis_->axis_num_ == 0) {
            // CH4's rising edge can be more than half a counter wrap before
            // validation when the sensor is configured for a wide Z pulse.
            relative_shadow = static_cast<int32_t>(static_cast<uint32_t>(shadow_count_) -
                                                    static_cast<uint32_t>(index_capture_ab_));
            relative_sample = relative_shadow +
                    hall_ab::delta16(static_cast<uint16_t>(tim_cnt_sample_), static_cast<uint16_t>(shadow_count_));
        }
#endif
        if (config_.use_index_offset) {
            set_circular_count(relative_sample, false);
            // Rebase the sampled count without discarding motion since sampling.
            uint16_t old_sample = static_cast<uint16_t>(tim_cnt_sample_);
            reset_count_state(static_cast<int32_t>(config_.index_offset * config_.cpr) + relative_sample);
            timer_->Instance->CNT = static_cast<uint16_t>(timer_->Instance->CNT +
                static_cast<uint16_t>(shadow_count_) - old_sample);
        } else {
            // update() will still add this frame's AB delta when linear counting is preserved.
            set_circular_count(relative_shadow, false);
        }
        if (config_.pre_calibrated) {
            is_ready_ = true;
            if(axis_->controller_.config_.anticogging.pre_calibrated){
                axis_->controller_.anticogging_valid_ = true;
            }
        } else {
            // We can't use the update_offset facility in set_circular_count because
            // we also set the linear count before there is a chance to update. Therefore:
            // Invalidate offset calibration that may have happened before idx search
            is_ready_ = false;
        }
        index_found_ = true;
    }
}

void Encoder::stop_idx_capture() {
#if BOARD_V11
    if (axis_->axis_num_ == 0) {
        CRITICAL_SECTION() {
            TIM3->DIER &= ~(TIM_DIER_CC3IE | TIM_DIER_CC4IE);
            TIM3->CCER &= ~(TIM_CCER_CC3E | TIM_CCER_CC4E);
            TIM3->SR = ~(TIM_SR_CC3IF | TIM_SR_CC4IF | TIM_SR_CC3OF | TIM_SR_CC4OF);
            index_have_rise_ = false;
        }
        return;
    }
#endif
    index_gpio_.unsubscribe(enc_index_cb_wrapper, this);
}

void Encoder::set_idx_subscribe(bool override_enable) {
    if (mode_changed_ || config_.mode != mode_ || (mode_ != MODE_INCREMENTAL && mode_ != MODE_ABZP)) {
        stop_idx_capture();
        return;
    }
    if (config_.use_index && (override_enable || !config_.find_idx_on_lockin_only) &&
            (mode_ != MODE_ABZP || !config_.pwm_phase_calibrated || override_enable)) {
#if BOARD_V11
        if (axis_->axis_num_ == 0) {
            CRITICAL_SECTION() {
                if (!(TIM3->DIER & TIM_DIER_CC4IE)) {
                    TIM3->SR = ~(TIM_SR_CC3IF | TIM_SR_CC4IF | TIM_SR_CC3OF | TIM_SR_CC4OF);
                    index_have_rise_ = false;
                    TIM3->DIER |= TIM_DIER_CC3IE | TIM_DIER_CC4IE;
                    TIM3->CCER |= TIM_CCER_CC3E | TIM_CCER_CC4E;
                }
            }
            return;
        }
#endif
        if (!index_gpio_.subscribe(true, false, enc_index_cb_wrapper, this)) {
            odrv.misconfigured_ = true;
        }
    } else {
        stop_idx_capture();
        index_pending_ = false;
    }
}

void Encoder::update_pll_gains() {
    pll_kp_ = 2.0f * config_.bandwidth;  // basic conversion to discrete time
    pll_ki_ = 0.25f * (pll_kp_ * pll_kp_); // Critically damped

    // Check that we don't get problems with discrete time approximation
    if (!(current_meas_period * pll_kp_ < 1.0f)) {
        set_error(ERROR_UNSTABLE_GAIN);
    }
}

void Encoder::check_pre_calibrated() {
    if (!config_matches_mode()) {
        config_.pre_calibrated = false;
        return;
    }
    if (config_.mode == MODE_HALL_AB) {
        config_.pre_calibrated = config_.pre_calibrated && config_.hall_polarity_calibrated &&
            config_.hall_ab_calibration.matches(config_.cpr, axis_->motor_.config_.pole_pairs,
                                                config_.direction, config_.hall_polarity);
        return;
    }
    // TODO: restoring config from python backup is fragile here (ACIM motor type must be set first)
    if (axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_ACIM) {
        if (!is_ready_)
            config_.pre_calibrated = false;
        if ((mode_ == MODE_INCREMENTAL || mode_ == MODE_ABZP) && !index_found_ &&
                !(mode_ == MODE_ABZP && config_.pwm_phase_calibrated && pwm_phase_initialized_))
            config_.pre_calibrated = false;
    }
}

// Function that sets the current encoder count to a desired 32-bit value.
void Encoder::set_linear_count(int32_t count) {
    // Disable interrupts to make a critical section to avoid race condition
    uint32_t prim = cpu_enter_critical();

    reset_count_state(count);
    timer_->Instance->CNT = count;

    cpu_exit_critical(prim);
}

void Encoder::reset_count_state(int32_t count) {
    shadow_count_ = count;
    index_pending_ = false;
    pos_estimate_counts_ = (float)count;
    tim_cnt_sample_ = count;

    if (mode_ == MODE_ABZP) {
        pwm_capture_.reset();
        pwm_discard_pending_ = true;
        pwm_frame_count_ = 0;
        pwm_have_valid_frame_ = pwm_valid_ = pwm_phase_initialized_ = false;
        pwm_startup_.reset();
    }
}

// Function that sets the CPR circular tracking encoder count to a desired 32-bit value.
// Note that this will get mod'ed down to [0, cpr)
void Encoder::set_circular_count(int32_t count, bool update_offset) {
    // Disable interrupts to make a critical section to avoid race condition
    uint32_t prim = cpu_enter_critical();

    if (update_offset) {
        config_.phase_offset += count - count_in_cpr_;
        config_.phase_offset = mod(config_.phase_offset, config_.cpr);
    }

    // Update states
    count_in_cpr_ = mod(count, config_.cpr);
    pos_cpr_counts_ = (float)count_in_cpr_;

    cpu_exit_critical(prim);
}

bool Encoder::run_index_search() {
    if (!config_matches_mode() || (mode_ != MODE_INCREMENTAL && mode_ != MODE_ABZP)) {
        set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        return false;
    }
    CRITICAL_SECTION() {
        config_.use_index = true;
        index_found_ = index_pending_ = false;
#if BOARD_V11
        if (axis_->axis_num_ == 0) {
            // Arm once lock-in reaches the commanded direction, after alignment.
            stop_idx_capture();
        } else
#endif
        set_idx_subscribe(true);
    }

    bool success = axis_->run_lockin_spin(axis_->config_.calibration_lockin, false);
#if BOARD_V11
    if (axis_->axis_num_ == 0 && !success) stop_idx_capture();
#endif
    return success;
}

bool Encoder::run_direction_find() {
    if (!config_matches_mode()) return false;
    int32_t init_enc_val = shadow_count_;

    Axis::LockinConfig_t lockin_config = axis_->config_.calibration_lockin;
    lockin_config.finish_distance = lockin_config.vel * 3.0f; // run for 3 seconds
    lockin_config.finish_on_distance = true;
    lockin_config.finish_on_enc_idx = false;
    lockin_config.finish_on_vel = false;
    bool success = axis_->run_lockin_spin(lockin_config, false);

    if (success) {
        // Check response and direction
        if (shadow_count_ > init_enc_val + 8) {
            // motor same dir as encoder
            config_.direction = 1;
        } else if (shadow_count_ < init_enc_val - 8) {
            // motor opposite dir as encoder
            config_.direction = -1;
        } else {
            config_.direction = 0;
        }
    }

    return success;
}


bool Encoder::run_hall_polarity_calibration() {
    if (!config_matches_mode() || (mode_ != MODE_HALL && mode_ != MODE_HALL_AB)) {
        set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        return false;
    }
    if (mode_ == MODE_HALL_AB) {
        if (axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_HIGH_CURRENT ||
            !(std::isfinite(config_.calib_scan_omega) && config_.calib_scan_omega > 0.0f) ||
            !(std::isfinite(axis_->config_.calibration_lockin.accel) && axis_->config_.calibration_lockin.accel > 0.0f) ||
            !(std::isfinite(axis_->config_.calibration_lockin.ramp_time) && axis_->config_.calibration_lockin.ramp_time > 0.0f)) {
            set_error(ERROR_HALL_AB_CALIBRATION_FAILED);
            return false;
        }
        CRITICAL_SECTION() {
            config_.hall_ab_calibration.calibrated = false;
            config_.pre_calibrated = false;
            hall_ab_offset_valid_ = false;
            hall_ab_tracker_ = {};
            is_ready_ = false;
        }
    }
    Axis::LockinConfig_t lockin_config = axis_->config_.calibration_lockin;
    if (mode_ == MODE_HALL_AB) {
        lockin_config.current = axis_->motor_.config_.calibration_current;
        lockin_config.vel = std::abs(config_.calib_scan_omega);
        lockin_config.accel = std::abs(lockin_config.accel);
    }
    lockin_config.finish_distance = lockin_config.vel * 3.0f; // run for 3 seconds
    lockin_config.finish_on_distance = true;
    lockin_config.finish_on_enc_idx = false;
    lockin_config.finish_on_vel = false;

    auto loop_cb = [this](bool const_vel) {
        if (const_vel)
            sample_hall_states_ = true;
        // No need to cancel early
        return true;
    };

    config_.hall_polarity_calibrated = false;
    states_seen_count_.fill(0);
    bool success = axis_->run_lockin_spin(lockin_config, false, loop_cb);
    sample_hall_states_ = false;
    if (mode_ == MODE_HALL_AB) {
        success = success && axis_->check_for_errors() && odrv.error_ == ODrive::ERROR_NONE;
    }

    if (success) {
        std::bitset<8> state_seen;
        std::bitset<8> state_confirmed;
        for (int i = 0; i < 8; i++) {
            if (states_seen_count_[i] > 0)
                state_seen[i] = true;
            if (states_seen_count_[i] > 50)
                state_confirmed[i] = true;
        }
        if (!(state_seen == state_confirmed)) {
            set_error(ERROR_ILLEGAL_HALL_STATE);
            return false;
        }

        // Hall effect sensors can be arranged at 60 or 120 electrical degrees.
        // Out of 8 possible states, 120 and 60 deg arrangements each miss 2 states.
        // ODrive assumes 120 deg separation - if a 60 deg setup is used, it can
        // be converted to 120 deg states by flipping the polarity of one sensor.
        uint8_t states = state_seen.to_ulong();
        uint8_t hall_polarity = 0;
        auto flip_detect = [](uint8_t states, unsigned int idx)->bool {
            return (~states & 0xFF) == (1<<(0+idx) | 1<<(7-idx));
        };
        if (flip_detect(states, 0)) {
            hall_polarity = 0b000;
        } else if (flip_detect(states, 1)) {
            hall_polarity = 0b001;
        } else if (flip_detect(states, 2)) {
            hall_polarity = 0b010;
        } else if (flip_detect(states, 3)) {
            hall_polarity = 0b100;
        } else {
            set_error(ERROR_ILLEGAL_HALL_STATE);
            return false;
        }
        config_.hall_polarity = hall_polarity;
        config_.hall_polarity_calibrated = true;
    }

    return success;
}

bool Encoder::run_hall_phase_calibration() {
    if (!config_matches_mode() || (mode_ != MODE_HALL && mode_ != MODE_HALL_AB)) {
        set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        return false;
    }
    if (mode_ == MODE_HALL_AB) return run_hall_ab_calibration();
    Axis::LockinConfig_t lockin_config = axis_->config_.calibration_lockin;
    lockin_config.finish_distance = lockin_config.vel * 30.0f; // run for 30 seconds
    lockin_config.finish_on_distance = true;
    lockin_config.finish_on_enc_idx = false;
    lockin_config.finish_on_vel = false;

    auto loop_cb = [this](bool const_vel) {
        if (const_vel)
            sample_hall_phase_ = true;
        // No need to cancel early
        return true;
    };

    // TODO: There is a race condition here with the execution in Encoder::update.
    // We should evaluate making thread execution synchronous with the control loops
    // at least optionally.
    // Perhaps the new loop_sync feature will give a loose timing guarantee that may be sufficient
    calibrate_hall_phase_ = true;
    config_.hall_edge_phcnt.fill(0.0f);
    hall_phase_calib_seen_count_.fill(0);
    bool success = axis_->run_lockin_spin(lockin_config, false, loop_cb);
    if (error_ & ERROR_ILLEGAL_HALL_STATE)
        success = false;

    if (success) {
        // Check deltas to dicern rotation direction
        float delta_phase = 0.0f;
        for (int i = 0; i < 6; i++) {
            int next_i = (i == 5) ? 0 : i+1;
            delta_phase += wrap_pm_pi(config_.hall_edge_phcnt[next_i] - config_.hall_edge_phcnt[i]);
        }
        // Correct reverse rotation
        if (delta_phase < 0.0f) {
            config_.direction = -1;
            for (int i = 0; i < 6; i++)
                config_.hall_edge_phcnt[i] = wrap_pm_pi(-config_.hall_edge_phcnt[i]);
        } else {
            config_.direction = 1;
        }
        // Normalize edge timing to 1st edge in sequence, and change units to counts
        float offset = config_.hall_edge_phcnt[0];
        for (int i = 0; i < 6; i++) {
            float& phcnt = config_.hall_edge_phcnt[i];
            phcnt = fmodf_pos((6.0f / (2.0f * M_PI)) * (phcnt - offset), 6.0f);
        }
    } else {
        config_.hall_edge_phcnt = hall_edge_defaults;
    }

    calibrate_hall_phase_ = false;
    return success;
}

bool Encoder::uses_m1_encoder_port() const {
    return axis_->axis_num_ == 1;
}

float Encoder::get_hall_ab_edge(uint8_t edge, bool reverse) {
    if (edge >= 6 || !config_.hall_ab_calibration.calibrated) return NAN;
    return reverse ? config_.hall_ab_calibration.reverse[edge] : config_.hall_ab_calibration.forward[edge];
}

bool Encoder::run_hall_ab_calibration() {
    if (!config_matches_mode() || mode_ != MODE_HALL_AB || !hall_ab_offset_valid_ || !config_.hall_polarity_calibrated ||
        config_.cpr <= 0 || axis_->motor_.config_.pole_pairs <= 0 ||
        (config_.direction != 1 && config_.direction != -1) ||
        !(config_.hall_ab_calib_max_error > 0.0f && config_.hall_ab_calib_max_error < 0.5f) ||
        !(config_.calib_range > 0.0f && config_.calib_range <= 0.1f) ||
        !(std::isfinite(config_.calib_scan_omega) && config_.calib_scan_omega > 0.0f) ||
        axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_HIGH_CURRENT ||
        !(std::isfinite(axis_->config_.calibration_lockin.accel) && axis_->config_.calibration_lockin.accel > 0.0f) ||
        !(std::isfinite(axis_->config_.calibration_lockin.ramp_time) && axis_->config_.calibration_lockin.ramp_time > 0.0f)) {
        set_error(ERROR_HALL_AB_CALIBRATION_FAILED);
        return false;
    }

    hall_ab::Calibration result;
    result.cpr = config_.cpr;
    result.pole_pairs = axis_->motor_.config_.pole_pairs;
    result.ab_direction = config_.direction;
    result.polarity = config_.hall_polarity;
    CRITICAL_SECTION() {
        config_.hall_ab_calibration.calibrated = false;
        config_.pre_calibrated = false;
        hall_ab_calibrating_ = true;
    }

    bool success = true;
    for (int direction : {1, -1}) {
        Axis::LockinConfig_t lockin = axis_->config_.calibration_lockin;
        // Always use the explicitly configured motor calibration current.
        lockin.current = axis_->motor_.config_.calibration_current;
        lockin.ramp_distance = direction * hall_ab::tau;
        lockin.accel = std::abs(lockin.accel);
        lockin.vel = direction * config_.calib_scan_omega;
        lockin.finish_distance = direction * 3.0f * hall_ab::tau * result.pole_pairs;
        lockin.finish_on_distance = true;
        lockin.finish_on_vel = false;
        lockin.finish_on_enc_idx = false;
        CRITICAL_SECTION() {
            hall_ab_collector_ = {};
            hall_ab_calibration_direction_ = direction;
        }
        auto callback = [this](bool constant_velocity) {
            hall_ab_collecting_ = constant_velocity;
            return true;
        };
        success = axis_->run_lockin_spin(lockin, false, callback);
        CRITICAL_SECTION() { hall_ab_collecting_ = false; }
        auto& edges = direction > 0 ? result.forward : result.reverse;
        success = success && error_ == ERROR_NONE &&
            hall_ab_collector_.finish(edges, result.pole_pairs, config_.hall_ab_calib_max_error,
                config_.calib_range, direction * config_.direction, result.max_deviation);
        if (!success) break;
        if (direction > 0) result.hall_direction = hall_ab_collector_.hall_direction;
        else success = result.hall_direction == hall_ab_collector_.hall_direction;
        if (!success) break;
    }
    result.calibrated = success;
    hall_ab::Tracker tracker;
    success = success && tracker.prepare(result);
    CRITICAL_SECTION() {
        // A protection IRQ or host cancellation can arrive after the scan's
        // terminal condition. Validate and publish as one transaction.
        success = success && error_ == ERROR_NONE && axis_->check_for_errors() &&
            odrv.error_ == ODrive::ERROR_NONE &&
            axis_->requested_state_ == Axis::AXIS_STATE_UNDEFINED &&
            result.metadata_matches(config_.cpr, axis_->motor_.config_.pole_pairs,
                                    config_.direction, config_.hall_polarity);
        hall_ab_collecting_ = false;
        hall_ab_calibrating_ = false;
        hall_ab_tracker_ = success ? tracker : hall_ab::Tracker{};
        is_ready_ = false;
        if (success) config_.hall_ab_calibration = result;
    }
    if (!success) {
        hall_ab_offset_valid_ = false;
        set_error(ERROR_HALL_AB_CALIBRATION_FAILED);
    }
    return success;
}


// @brief Turns the motor in one direction for a bit and then in the other
// direction in order to find the offset between the electrical phase 0
// and the encoder state 0.
bool Encoder::run_offset_calibration() {
    if (!config_matches_mode() || !validate_config()) {
        set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        return false;
    }
    CRITICAL_SECTION() {
        config_.pre_calibrated = false;
        is_ready_ = false;
        if (mode_ == MODE_ABZP) config_.pwm_phase_calibrated = false;
    }
    const float start_lock_duration = 1.0f;
    if (mode_ == MODE_HALL_AB) {
        CRITICAL_SECTION() {
            config_.hall_ab_calibration.calibrated = false;
            config_.pre_calibrated = false;
            hall_ab_offset_valid_ = false;
            hall_ab_tracker_ = {};
            is_ready_ = false;
        }
        // The bench host configures at least two mechanical turns per scan.
        if (!(config_.cpr > 0 && axis_->motor_.config_.pole_pairs > 0 &&
              std::isfinite(config_.calib_scan_distance) &&
              config_.calib_scan_distance >= 4.0f * M_PI * axis_->motor_.config_.pole_pairs * 0.999f &&
              std::isfinite(config_.calib_scan_omega) && config_.calib_scan_omega > 0.0f)) {
            set_error(ERROR_CPR_POLEPAIRS_MISMATCH);
            return false;
        }
    }

    // Require index found if enabled
    if (config_.use_index && !index_found_) {
        set_error(ERROR_INDEX_NOT_FOUND_YET);
        return false;
    }

    if (config_.mode == MODE_HALL && !config_.hall_polarity_calibrated) {
        set_error(ERROR_HALL_NOT_CALIBRATED_YET);
        return false;
    }

    // We use shadow_count_ to do the calibration, but the offset is used by count_in_cpr_
    // Therefore we have to sync them for calibration
    if (mode_ == MODE_HALL_AB || mode_ == MODE_INCREMENTAL || mode_ == MODE_ABZP)
        set_linear_count(count_in_cpr_);
    else
        shadow_count_ = count_in_cpr_;

    CRITICAL_SECTION() {
        // Reset state variables
        axis_->open_loop_controller_.Idq_setpoint_ = {0.0f, 0.0f};
        axis_->open_loop_controller_.Vdq_setpoint_ = {0.0f, 0.0f};
        axis_->open_loop_controller_.phase_ = 0.0f;
        axis_->open_loop_controller_.phase_vel_ = 0.0f;

        float max_current_ramp = axis_->motor_.config_.calibration_current / start_lock_duration * 2.0f;
        axis_->open_loop_controller_.max_current_ramp_ = max_current_ramp;
        axis_->open_loop_controller_.max_voltage_ramp_ = max_current_ramp;
        axis_->open_loop_controller_.max_phase_vel_ramp_ = INFINITY;
        axis_->open_loop_controller_.target_current_ = axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL ? axis_->motor_.config_.calibration_current : 0.0f;
        axis_->open_loop_controller_.target_voltage_ = axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL ? 0.0f : axis_->motor_.config_.calibration_current;
        axis_->open_loop_controller_.target_vel_ = 0.0f;
        axis_->open_loop_controller_.total_distance_ = 0.0f;
        axis_->open_loop_controller_.phase_ = axis_->open_loop_controller_.initial_phase_ = wrap_pm_pi(0 - config_.calib_scan_distance / 2.0f);

        axis_->motor_.current_control_.enable_current_control_src_ = (axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL);
        axis_->motor_.current_control_.Idq_setpoint_src_.connect_to(&axis_->open_loop_controller_.Idq_setpoint_);
        axis_->motor_.current_control_.Vdq_setpoint_src_.connect_to(&axis_->open_loop_controller_.Vdq_setpoint_);
        
        axis_->motor_.current_control_.phase_src_.connect_to(&axis_->open_loop_controller_.phase_);
        axis_->acim_estimator_.rotor_phase_src_.connect_to(&axis_->open_loop_controller_.phase_);

        axis_->motor_.phase_vel_src_.connect_to(&axis_->open_loop_controller_.phase_vel_);
        axis_->motor_.current_control_.phase_vel_src_.connect_to(&axis_->open_loop_controller_.phase_vel_);
        axis_->acim_estimator_.rotor_phase_vel_src_.connect_to(&axis_->open_loop_controller_.phase_vel_);
    }
    axis_->wait_for_control_iteration();

    axis_->motor_.arm(&axis_->motor_.current_control_);

    // go to start position of forward scan for start_lock_duration to get ready to scan
    for (size_t i = 0; i < (size_t)(start_lock_duration * 1000.0f); ++i) {
        if (!axis_->motor_.is_armed_) {
            return false; // TODO: return "disarmed" error code
        }
        if (axis_->requested_state_ != Axis::AXIS_STATE_UNDEFINED) {
            axis_->motor_.disarm();
            return false; // TODO: return "aborted" error code
        }
        osDelay(1);
    }


    int32_t init_enc_val = shadow_count_;
    uint32_t num_steps = 0;
    int64_t encvaluesum = 0;

    CRITICAL_SECTION() {
        axis_->open_loop_controller_.target_vel_ = config_.calib_scan_omega;
        axis_->open_loop_controller_.total_distance_ = 0.0f;
    }

    // scan forward
    while ((axis_->requested_state_ == Axis::AXIS_STATE_UNDEFINED) && axis_->motor_.is_armed_) {
        bool reached_target_dist = axis_->open_loop_controller_.total_distance_.any().value_or(-INFINITY) >= config_.calib_scan_distance;
        if (reached_target_dist) {
            break;
        }
        encvaluesum += shadow_count_;
        num_steps++;
        osDelay(1);
    }

    // Check response and direction
    if (shadow_count_ > init_enc_val + 8) {
        // motor same dir as encoder
        config_.direction = 1;
    } else if (shadow_count_ < init_enc_val - 8) {
        // motor opposite dir as encoder
        config_.direction = -1;
    } else {
        // Encoder response error
        set_error(ERROR_NO_RESPONSE);
        axis_->motor_.disarm();
        return false;
    }

    // Check CPR
    float elec_rad_per_enc = axis_->motor_.config_.pole_pairs * 2 * M_PI * (1.0f / (float)(config_.cpr));
    float expected_encoder_delta = config_.calib_scan_distance / elec_rad_per_enc;
    calib_scan_response_ = std::abs(shadow_count_ - init_enc_val);
    if (std::abs(calib_scan_response_ - expected_encoder_delta) / expected_encoder_delta > config_.calib_range) {
        set_error(ERROR_CPR_POLEPAIRS_MISMATCH);
        axis_->motor_.disarm();
        return false;
    }

    CRITICAL_SECTION() {
        axis_->open_loop_controller_.target_vel_ = -config_.calib_scan_omega;
    }

    // scan backwards
    while ((axis_->requested_state_ == Axis::AXIS_STATE_UNDEFINED) && axis_->motor_.is_armed_) {
        bool reached_target_dist = axis_->open_loop_controller_.total_distance_.any().value_or(INFINITY) <= 0.0f;
        if (reached_target_dist) {
            break;
        }
        encvaluesum += shadow_count_;
        num_steps++;
        osDelay(1);
    }

    // Check cancellation/protection and publish the calibration atomically for every mode.
    bool success = false;
    CRITICAL_SECTION() {
        success = axis_->motor_.is_armed_ &&
            axis_->requested_state_ == Axis::AXIS_STATE_UNDEFINED && num_steps &&
            error_ == ERROR_NONE && axis_->check_for_errors() && odrv.error_ == ODrive::ERROR_NONE;
        axis_->motor_.disarm();
        if (success) {
            config_.phase_offset = encvaluesum / num_steps;
            int32_t residual = encvaluesum - ((int64_t)config_.phase_offset * (int64_t)num_steps);
            config_.phase_offset_float = (float)residual / (float)num_steps + 0.5f;
            if (mode_ == MODE_HALL_AB) hall_ab_offset_valid_ = true;
            is_ready_ = true;
        }
    }
    return success;
}

static bool decode_hall(uint8_t hall_state, int32_t* hall_cnt) {
    switch (hall_state) {
        case 0b001: *hall_cnt = 0; return true;
        case 0b011: *hall_cnt = 1; return true;
        case 0b010: *hall_cnt = 2; return true;
        case 0b110: *hall_cnt = 3; return true;
        case 0b100: *hall_cnt = 4; return true;
        case 0b101: *hall_cnt = 5; return true;
        default: return false;
    }
}

void Encoder::sample_now() {
    if (mode_changed_ || config_.mode != mode_) return;
    switch (mode_) {
        case MODE_HALL_AB:
        case MODE_ABZP:
        case MODE_INCREMENTAL: {
            tim_cnt_sample_ = (int16_t)timer_->Instance->CNT;
        } break;

        case MODE_HALL: {
            // do nothing: samples already captured in general GPIO capture
        } break;

        case MODE_SINCOS: {
            sincos_sample_s_ = get_adc_relative_voltage(get_gpio(config_.sincos_gpio_pin_sin)) - 0.5f;
            sincos_sample_c_ = get_adc_relative_voltage(get_gpio(config_.sincos_gpio_pin_cos)) - 0.5f;
        } break;

        case MODE_SPI_ABS_AMS:
        case MODE_SPI_ABS_CUI:
        case MODE_SPI_ABS_AEAT:
        case MODE_SPI_ABS_RLS:
        case MODE_SPI_ABS_MA732:
        {
            abs_spi_start_transaction();
            // Do nothing
        } break;

        default: {
           set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        } break;
    }

    // Sample all GPIO digital input data registers, used for HALL sensors for example.
    for (size_t i = 0; i < sizeof(ports_to_sample) / sizeof(ports_to_sample[0]); ++i) {
        port_samples_[i] = ports_to_sample[i]->IDR;
    }
}

bool Encoder::read_sampled_gpio(Stm32Gpio gpio) {
    for (size_t i = 0; i < sizeof(ports_to_sample) / sizeof(ports_to_sample[0]); ++i) {
        if (ports_to_sample[i] == gpio.port_) {
            return port_samples_[i] & gpio.pin_mask_;
        }
    }
    return false;
}

void Encoder::decode_hall_samples() {
    hall_state_ = (read_sampled_gpio(hallA_gpio_) ? 1 : 0)
                | (read_sampled_gpio(hallB_gpio_) ? 2 : 0)
                | (read_sampled_gpio(hallC_gpio_) ? 4 : 0);
}

bool Encoder::abs_spi_start_transaction() {
    if (mode_changed_ || config_.mode != mode_ || error_ != ERROR_NONE || !abs_spi_cs_gpio_) return false;
    if (mode_ & MODE_FLAG_ABS){
        if (Stm32SpiArbiter::acquire_task(&spi_task_)) {
            spi_task_.ncs_gpio = abs_spi_cs_gpio_;
            spi_task_.tx_buf = (uint8_t*)abs_spi_dma_tx_;
            spi_task_.rx_buf = (uint8_t*)abs_spi_dma_rx_;
            spi_task_.length = 1;
            spi_task_.on_complete = [](void* ctx, bool success) { ((Encoder*)ctx)->abs_spi_cb(success); };
            spi_task_.on_complete_ctx = this;
            spi_task_.next = nullptr;
            
            spi_arbiter_->transfer_async(&spi_task_, HW_VERSION_MAJOR == 3);
        } else {
            return false;
        }
    }
    return true;
}

uint8_t ams_parity(uint16_t v) {
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return v & 1;
}

uint8_t cui_parity(uint16_t v) {
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    return ~v & 3;
}

void Encoder::abs_spi_cb(bool success) {
    uint16_t pos;

    if (!success || mode_changed_ || config_.mode != mode_) {
        goto done;
    }

    switch (mode_) {
        case MODE_SPI_ABS_AMS: {
            uint16_t rawVal = abs_spi_dma_rx_[0];
            // check if parity is correct (even) and error flag clear
            if (ams_parity(rawVal) || ((rawVal >> 14) & 1)) {
                goto done;
            }
            pos = rawVal & 0x3fff;
        } break;

        case MODE_SPI_ABS_AEAT: {
            // Broadcom pub-005892: 12-bit angle, Ready/MHI/MLO, even parity.
            uint16_t rawVal = abs_spi_dma_rx_[0];
            if (ams_parity(rawVal) || (rawVal & 0x0e) != 0x08) goto done;
            pos = rawVal >> 4;
        } break;

        case MODE_SPI_ABS_CUI: {
            uint16_t rawVal = abs_spi_dma_rx_[0];
            // check if parity is correct
            if (cui_parity(rawVal)) {
                goto done;
            }
            pos = rawVal & 0x3fff;
            // AMT23 sends 12-bit positions left-aligned; parity still covers the full word.
            if (config_.cpr == 4096) pos >>= 2;
        } break;

        case MODE_SPI_ABS_RLS: {
            uint16_t rawVal = abs_spi_dma_rx_[0];
            pos = (rawVal >> 2) & 0x3fff;
        } break;

        case MODE_SPI_ABS_MA732: {
            uint16_t rawVal = abs_spi_dma_rx_[0];
            pos = (rawVal >> 2) & 0x3fff;
        } break;

        default: {
           set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
           goto done;
        } break;
    }

    pos_abs_ = pos;
    abs_spi_pos_updated_ = true;
    if (config_.pre_calibrated) {
        is_ready_ = true;
    }

done:
    Stm32SpiArbiter::release_task(&spi_task_);
}

void Encoder::abs_spi_cs_pin_init(){
    if (mode_changed_ || config_.mode != mode_ || !(mode_ & MODE_FLAG_ABS)) return;
    if (!validate_config()) {
        abs_spi_cs_gpio_ = {};
        set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        return;
    }
    // Decode and init cs pin
#if HW_VERSION_MAJOR == 4
    if (mode_ == MODE_SPI_ABS_MA732)
        abs_spi_cs_gpio_ = {GPIOA, GPIO_PIN_15};
    else
#else
    abs_spi_cs_gpio_ = get_gpio(config_.abs_spi_cs_gpio_pin);
#endif
    // Preload the idle level before enabling the output to avoid a CS glitch.
    abs_spi_cs_gpio_.write(true);
    abs_spi_cs_gpio_.config(GPIO_MODE_OUTPUT_PP, GPIO_PULLUP);
}

void Encoder::pwm_setup() {
    if (mode_ != MODE_ABZP) return;
    if (!validate_pwm_config()) { set_error(ERROR_PWM_CONFIG); return; }
#if BOARD_V11
    unsigned channel = axis_->axis_num_;
#else
    unsigned channel = config_.pwm_gpio_pin - 1;
#endif
    if (pwm_owners[channel] && pwm_owners[channel] != this) {
        set_error(ERROR_PWM_CONFIG);
        return;
    }
    pwm_gpio_ = get_gpio(config_.pwm_gpio_pin);
    GPIO_InitTypeDef gpio{};
    gpio.Pin = pwm_gpio_.pin_mask_;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Alternate = pwm_capture_af;
    HAL_GPIO_Init(pwm_gpio_.port_, &gpio);
    TIM_IC_InitTypeDef input{};
    input.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
    input.ICSelection = TIM_ICSELECTION_DIRECTTI;
    input.ICPrescaler = TIM_ICPSC_DIV1;
    if (HAL_TIM_IC_ConfigChannel(&pwm_capture_timer, &input, channel ? TIM_CHANNEL_2 : TIM_CHANNEL_1) != HAL_OK) {
        set_error(ERROR_PWM_CONFIG);
        return;
    }
    auto* timer = pwm_capture_timer.Instance;
    auto* dma = pwm_dma_streams[channel];
    dma->CR = 0;
    while (dma->CR & DMA_SxCR_EN) {}
#if BOARD_V11
    dma->PAR = reinterpret_cast<uint32_t>(&TIM5->CNT);
    dma->M0AR = reinterpret_cast<uint32_t>(&pwm_timestamps[channel]);
#else
    // The timer timestamps the edge; its DMA request snapshots the AB counter.
    dma->PAR = reinterpret_cast<uint32_t>(&timer_->Instance->CNT);
    dma->M0AR = reinterpret_cast<uint32_t>(&pwm_counts[channel]);
#endif
    dma->NDTR = 1;
    dma->FCR = DMA_SxFCR_FEIE;
    dma->CR = pwm_dma_channel | DMA_PRIORITY_VERY_HIGH | DMA_PDATAALIGN_WORD |
              DMA_MDATAALIGN_WORD | DMA_SxCR_CIRC | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE;
    pwm_take_dma_flags(channel);
    timer->SR = ~((TIM_SR_CC1IF | TIM_SR_CC1OF) << channel);
    pwm_capture_channel_ = channel;
    pwm_owners[channel] = this;
    pwm_capture_active_ = true;
    auto irq = pwm_dma_irqs[channel];
    HAL_NVIC_SetPriority(irq, 1, 0);
    HAL_NVIC_ClearPendingIRQ(irq);
    HAL_NVIC_EnableIRQ(irq);
    dma->CR |= DMA_SxCR_EN;
    timer->DIER |= TIM_DIER_CC1DE << channel;
    TIM5->CR1 |= TIM_CR1_CEN;
    timer->CCER |= TIM_CCER_CC1E << (4 * channel);
}

void Encoder::pwm_stop() {
    if (pwm_capture_channel_ < 0) return;
    unsigned channel = pwm_capture_channel_;
    auto* timer = pwm_capture_timer.Instance;
    timer->CCER &= ~(TIM_CCER_CC1E << (4 * channel));
    timer->DIER &= ~(TIM_DIER_CC1DE << channel);
    auto* dma = pwm_dma_streams[channel];
    dma->CR &= ~DMA_SxCR_EN;
    while (dma->CR & DMA_SxCR_EN) {}
    pwm_take_dma_flags(channel);
    pwm_capture_active_ = false;
}

void Encoder::pwm_edge() {
    unsigned channel = pwm_capture_channel_;
    uint32_t flags = pwm_take_dma_flags(channel);
    if (!pwm_capture_active_ || mode_changed_ || config_.mode != mode_) return;
    if (flags & 0x0d) { // DMA FIFO/direct-mode/transfer error: no usable count pairing.
        pwm_stop();
        set_error(ERROR_PWM_CONFIG);
        return;
    }
    if (!(flags & 0x20)) return;
    auto* timer = pwm_capture_timer.Instance;
    uint32_t before = timer->SR;
    uint32_t capture = channel ? timer->CCR2 : timer->CCR1; // clears CCxIF
#if BOARD_V11
    (void)capture;
    uint32_t timestamp = pwm_timestamps[channel];
    uint16_t count = timer_->Instance->CNT;
#else
    uint32_t timestamp = capture;
    uint16_t count = pwm_counts[channel];
#endif
    bool high = pwm_gpio_.read();
    // Allow the unfiltered timer input synchronizer to settle after the GPIO read.
    (void)timer->CNT;
    uint32_t after = timer->SR;
    if (pwm_discard_pending_ || !(before & (TIM_SR_CC1IF << channel)) ||
            ((before | after) & (TIM_SR_CC1OF << channel)) ||
            (after & (TIM_SR_CC1IF << channel))) {
        timer->SR = ~(TIM_SR_CC1OF << channel);
        pwm_discard_pending_ = false;
        pwm_capture_.invalidate();
        return;
    }
    pwm_capture_.edge(high, timestamp, count);
}

std::tuple<uint32_t, float, int32_t, bool> Encoder::get_pwm_sample() {
    auto [sequence, period, high, count, valid] = get_pwm_measurement();
    float duty = valid ? static_cast<float>(high) / static_cast<float>(period) : 0.0f;
    return {sequence, duty, count, valid};
}

std::tuple<uint32_t, uint32_t, uint32_t, int32_t, bool> Encoder::get_pwm_measurement() {
    pwm_phase::Frame frame;
    int32_t count;
    CRITICAL_SECTION() {
        frame = pwm_capture_.snapshot();
        count = shadow_count_ + static_cast<int16_t>(frame.count - static_cast<uint16_t>(shadow_count_));
    }
    bool valid = !mode_changed_ && config_.mode == mode_ && mode_ == MODE_ABZP && pwm_capture_active_ && pwm_have_valid_frame_ &&
            pwm_phase::valid_frame(frame, TIM_APB1_CLOCK_HZ) &&
            pwm_phase::fresh(TIM5->CNT, frame.timestamp, TIM_APB1_CLOCK_HZ / 50);
    return {frame.sequence, frame.period, frame.high, count, valid};
}

bool Encoder::update_pwm_phase() {
    if (mode_ != MODE_ABZP) {
        return true;
    }
    if (!pwm_capture_active_) {
        set_error(ERROR_PWM_CONFIG);
        return false;
    }
    pwm_phase::Frame frame;
    CRITICAL_SECTION() {
        frame = pwm_capture_.snapshot();
    }
    uint32_t now = TIM5->CNT;
    pwm_phase::Mapping mapping{config_.pwm_counts_per_period, config_.pwm_duty_min,
                              config_.pwm_duty_max, config_.pwm_direction,
                              config_.pwm_count_offset};
    if (config_.pwm_phase_calibrated &&
            !mapping.valid(config_.cpr, axis_->motor_.config_.pole_pairs)) {
        is_ready_ = false;
        set_error(ERROR_PWM_CONFIG);
        return false;
    }
    if (frame.sequence != pwm_frame_count_) {
        pwm_frame_count_ = frame.sequence;
        bool valid = pwm_phase::valid_frame(frame, TIM_APB1_CLOCK_HZ) &&
                pwm_phase::fresh(now, frame.timestamp, TIM_APB1_CLOCK_HZ / 50);
        float phase_count = 0.0f;
        if (valid) {
            pwm_period_ = static_cast<float>(frame.period) / static_cast<float>(TIM_APB1_CLOCK_HZ);
            pwm_duty_ = static_cast<float>(frame.high) / static_cast<float>(frame.period);
            pwm_duty_min_seen_ = std::min(pwm_duty_min_seen_, pwm_duty_);
            pwm_duty_max_seen_ = std::max(pwm_duty_max_seen_, pwm_duty_);
            pwm_capture_count_ = shadow_count_ + static_cast<int16_t>(frame.count - static_cast<uint16_t>(shadow_count_));
            valid = !config_.pwm_phase_calibrated || mapping.decode(pwm_duty_, &phase_count);
        }
        if (!valid) {
            ++pwm_invalid_frames_;
            pwm_startup_.reset();
        } else {
            pwm_have_valid_frame_ = true;
            pwm_last_valid_timestamp_ = frame.timestamp;
            // Allow up to 5 deg electrical (min 12 counts) so 12-bit mechanical PWM
            // dithering by +/-1 LSB at 65536 CPR still converges cleanly at rest.
            float startup_tol = std::max(12.0f,
                static_cast<float>(config_.cpr) / (static_cast<float>(axis_->motor_.config_.pole_pairs) * 72.0f));
            if (config_.pwm_phase_calibrated && config_.pre_calibrated &&
                    !pwm_phase_initialized_ && !axis_->motor_.is_armed_ && error_ == ERROR_NONE &&
                    pwm_startup_.feed(phase_count, pwm_capture_count_, mapping.counts, startup_tol)) {
                set_circular_count(pwm_startup_.circular_count(shadow_count_, config_.cpr), false);
                pwm_phase_initialized_ = true;
                is_ready_ = true;
            }
        }
    }
    pwm_valid_ = pwm_have_valid_frame_ &&
            pwm_phase::fresh(now, pwm_last_valid_timestamp_, TIM_APB1_CLOCK_HZ / 50);
    if (!pwm_valid_) {
        // Do not make an old frame appear fresh when TIM5 wraps again.
        pwm_have_valid_frame_ = false;
    }
    if (config_.pwm_phase_calibrated && !pwm_valid_) {
        bool was_initialized = pwm_phase_initialized_;
        pwm_phase_initialized_ = false;
        pwm_startup_.reset();
        is_ready_ = false;
        if (was_initialized && axis_->motor_.is_armed_) {
            set_error(ERROR_PWM_SIGNAL_LOST);
            return false;
        }
    }
    return true;
}

// Note that this may return counts +1 or -1 without any wrapping
int32_t Encoder::hall_model(float internal_pos) {
    int32_t base_cnt = (int32_t)std::floor(internal_pos);

    float pos_in_range = fmodf_pos(internal_pos, 6.0f);
    int pos_idx = (int)pos_in_range;
    if (pos_idx == 6) pos_idx = 5; // in case of rounding error
    int next_i = (pos_idx == 5) ? 0 : pos_idx+1;

    float below_edge = config_.hall_edge_phcnt[pos_idx];
    float above_edge = config_.hall_edge_phcnt[next_i];

    // if we are blow the "below" edge, we are the count under
    if (wrap_pm(pos_in_range - below_edge, 6.0f) < 0.0f)
        return base_cnt - 1;
    // if we are above the "above" edge, we are the count over
    else if (wrap_pm(pos_in_range - above_edge, 6.0f) > 0.0f)
        return base_cnt + 1;
    // otherwise we are in the nominal count (or completely lost)
    return base_cnt;
}

bool Encoder::update() {
    if (!config_matches_mode() || config_.cpr <= 0) {
        is_ready_ = false;
        pos_estimate_.reset();
        vel_estimate_.reset();
        phase_.reset();
        phase_vel_.reset();
        return false;
    }
    apply_index_event();
    if (mode_ == MODE_ABZP && config_.pwm_phase_calibrated &&
            !pwm_phase::Mapping{config_.pwm_counts_per_period, config_.pwm_duty_min,
                config_.pwm_duty_max, config_.pwm_direction, config_.pwm_count_offset}.valid(
                    config_.cpr, axis_->motor_.config_.pole_pairs)) {
        set_error(ERROR_PWM_CONFIG);
        return false;
    }
    int16_t count_sample = tim_cnt_sample_;
    bool hall_ab_config_valid = true;
    if (mode_ == MODE_HALL_AB) {
        // Freeze one coherent software snapshot before a higher-priority
        // sampling IRQ can replace it. GPIO capture and the encoder CNT have a small
        // fixed hardware read skew, but cannot now come from different cycles.
        CRITICAL_SECTION() {
            count_sample = tim_cnt_sample_;
            decode_hall_samples();
        }
        hall_ab_config_valid = config_.mode == mode_ && !config_.use_index &&
            config_.cpr > 0 && axis_->motor_.config_.pole_pairs > 0;
        if (!hall_ab_config_valid) {
            set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        }
        if (hall_ab_tracker_.failed && !axis_->motor_.is_armed_) {
            if (error_ == ERROR_NONE) {
                hall_ab_tracker_.reset(); // explicit clear_errors permits a fresh reference
                hall_ab_offset_valid_ = false;
            }
        }
    }
    // update internal encoder state.
    int32_t delta_enc = 0;
    int32_t pos_abs_latched = pos_abs_; //LATCH

    switch (mode_) {
        case MODE_HALL_AB: {
            delta_enc = hall_ab::delta16(static_cast<uint16_t>(count_sample),
                                        static_cast<uint16_t>(shadow_count_));
        } break;
        case MODE_ABZP:
        case MODE_INCREMENTAL: {
            //TODO: use count_in_cpr_ instead as shadow_count_ can overflow
            //or use 64 bit
            int16_t delta_enc_16 = (int16_t)tim_cnt_sample_ - (int16_t)shadow_count_;
            delta_enc = (int32_t)delta_enc_16; //sign extend
        } break;

        case MODE_HALL: {
            decode_hall_samples();
            if (sample_hall_states_) {
                states_seen_count_[hall_state_]++;
            }
            if (config_.hall_polarity_calibrated) {
                int32_t hall_cnt;
                if (decode_hall((hall_state_ ^ config_.hall_polarity), &hall_cnt)) {
                    if (calibrate_hall_phase_) {
                        if (sample_hall_phase_ && last_hall_cnt_.has_value()) {
                            int mod_hall_cnt = mod(hall_cnt - last_hall_cnt_.value(), 6);
                            size_t edge_idx;
                            if (mod_hall_cnt == 0) { goto skip; } // no count - do nothing
                            else if (mod_hall_cnt == 1) { // counted up
                                edge_idx = hall_cnt;
                            } else if (mod_hall_cnt == 5) { // counted down
                                edge_idx = last_hall_cnt_.value();
                            } else {
                                set_error(ERROR_ILLEGAL_HALL_STATE);
                                return false;
                            }

                            auto maybe_phase = axis_->open_loop_controller_.phase_.any();
                            if (maybe_phase) {
                                float phase = maybe_phase.value();
                                // Early increment to get the right divisor in recursive average
                                hall_phase_calib_seen_count_[edge_idx]++;
                                float& edge_phase = config_.hall_edge_phcnt[edge_idx];
                                if (hall_phase_calib_seen_count_[edge_idx] == 1)
                                    edge_phase = phase;
                                else {
                                    // circularly wrapped recursive average
                                    edge_phase += (phase - edge_phase) / hall_phase_calib_seen_count_[edge_idx];
                                    edge_phase = wrap_pm_pi(edge_phase);
                                }
                            }
                        }
                    skip:
                        last_hall_cnt_ = hall_cnt;

                        return true; // Skip all velocity and phase estimation
                    }

                    delta_enc = hall_cnt - count_in_cpr_;
                    delta_enc = mod(delta_enc, 6);
                    if (delta_enc > 3)
                        delta_enc -= 6;
                } else {
                    if (!config_.ignore_illegal_hall_state) {
                        set_error(ERROR_ILLEGAL_HALL_STATE);
                        return false;
                    }
                }
            }
        } break;

        case MODE_SINCOS: {
            float phase = fast_atan2(sincos_sample_s_, sincos_sample_c_);
            int fake_count = (int)(1000.0f * phase);
            //CPR = 6283 = 2pi * 1k

            delta_enc = fake_count - count_in_cpr_;
            delta_enc = mod(delta_enc, 6283);
            if (delta_enc > 6283/2)
                delta_enc -= 6283;
        } break;
        
        case MODE_SPI_ABS_RLS:
        case MODE_SPI_ABS_AMS:
        case MODE_SPI_ABS_CUI: 
        case MODE_SPI_ABS_AEAT:
        case MODE_SPI_ABS_MA732: {
            if (abs_spi_pos_updated_ == false) {
                // Low pass filter the error
                spi_error_rate_ += current_meas_period * (1.0f - spi_error_rate_);
                if (spi_error_rate_ > 0.05f) {
                    set_error(ERROR_ABS_SPI_COM_FAIL);
                    return false;
                }
            } else {
                // Low pass filter the error
                spi_error_rate_ += current_meas_period * (0.0f - spi_error_rate_);
            }

            abs_spi_pos_updated_ = false;
            delta_enc = pos_abs_latched - count_in_cpr_; //LATCH
            delta_enc = mod(delta_enc, config_.cpr);
            if (delta_enc > config_.cpr/2) {
                delta_enc -= config_.cpr;
            }

        }break;
        default: {
            set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
            return false;
        } break;
    }

    shadow_count_ += delta_enc;
    if (mode_ == MODE_HALL_AB && !hall_ab_config_valid) return false;
    count_in_cpr_ += delta_enc;
    count_in_cpr_ = mod(count_in_cpr_, config_.cpr);

    if (mode_ == MODE_ABZP && !update_pwm_phase()) return false;

    if(mode_ & MODE_FLAG_ABS)
        count_in_cpr_ = pos_abs_latched;

    // Memory for pos_circular
    float pos_cpr_counts_last = pos_cpr_counts_;

    //// run pll (for now pll is in units of encoder counts)
    // Predict current pos
    pos_estimate_counts_ += current_meas_period * vel_estimate_counts_;
    pos_cpr_counts_      += current_meas_period * vel_estimate_counts_;
    // Encoder model
    auto encoder_model = [this](float internal_pos)->int32_t {
        if (config_.mode == MODE_HALL)
            return hall_model(internal_pos);
        else
            return (int32_t)std::floor(internal_pos);
    };
    // discrete phase detector
    float delta_pos_counts = (float)(shadow_count_ - encoder_model(pos_estimate_counts_));
    float delta_pos_cpr_counts = (float)(count_in_cpr_ - encoder_model(pos_cpr_counts_));
    delta_pos_cpr_counts = wrap_pm(delta_pos_cpr_counts, (float)(config_.cpr));
    delta_pos_cpr_counts_ += 0.1f * (delta_pos_cpr_counts - delta_pos_cpr_counts_); // for debug
    // pll feedback
    pos_estimate_counts_ += current_meas_period * pll_kp_ * delta_pos_counts;
    pos_cpr_counts_ += current_meas_period * pll_kp_ * delta_pos_cpr_counts;
    pos_cpr_counts_ = fmodf_pos(pos_cpr_counts_, (float)(config_.cpr));
    vel_estimate_counts_ += current_meas_period * pll_ki_ * delta_pos_cpr_counts;
    bool snap_to_zero_vel = false;
    if (std::abs(vel_estimate_counts_) < 0.5f * current_meas_period * pll_ki_) {
        vel_estimate_counts_ = 0.0f;  //align delta-sigma on zero to prevent jitter
        snap_to_zero_vel = true;
    }

    // Outputs from Encoder for Controller
    pos_estimate_ = pos_estimate_counts_ / (float)config_.cpr;
    vel_estimate_ = vel_estimate_counts_ / (float)config_.cpr;
    
    // TODO: we should strictly require that this value is from the previous iteration
    // to avoid spinout scenarios. However that requires a proper way to reset
    // the encoder from error states.
    float pos_circular = pos_circular_.any().value_or(0.0f);
    pos_circular +=  wrap_pm((pos_cpr_counts_ - pos_cpr_counts_last) / (float)config_.cpr, 1.0f);
    pos_circular = fmodf_pos(pos_circular, axis_->controller_.config_.circular_setpoint_range);
    pos_circular_ = pos_circular;

    //// run encoder count interpolation
    int32_t corrected_enc = count_in_cpr_ - config_.phase_offset;
    // if we are stopped, make sure we don't randomly drift
    if (snap_to_zero_vel || !config_.enable_phase_interpolation) {
        interpolation_ = 0.5f;
    // reset interpolation if encoder edge comes
    // TODO: This isn't correct. At high velocities the first phase in this count may very well not be at the edge.
    } else if (delta_enc > 0) {
        interpolation_ = 0.0f;
    } else if (delta_enc < 0) {
        interpolation_ = 1.0f;
    } else {
        // Interpolate (predict) between encoder counts using vel_estimate,
        interpolation_ += current_meas_period * vel_estimate_counts_;
        // don't allow interpolation indicated position outside of [enc, enc+1)
        if (interpolation_ > 1.0f) interpolation_ = 1.0f;
        if (interpolation_ < 0.0f) interpolation_ = 0.0f;
    }
    float interpolated_enc = corrected_enc + interpolation_;

    //// compute electrical phase
    //TODO avoid recomputing elec_rad_per_enc every time
    float elec_rad_per_enc = axis_->motor_.config_.pole_pairs * 2 * M_PI * (1.0f / (float)(config_.cpr));
    float ph = elec_rad_per_enc * (interpolated_enc - config_.phase_offset_float);
    
    if (mode_ == MODE_HALL_AB) {
        // Keep consuming hardware counts/PLL updates while faulted. Otherwise
        // coasting for >32768 counts would alias at the next clear_errors().
        // No electrical reference or controller feedback is published on fault.
        if (error_ != ERROR_NONE) {
            is_ready_ = false;
            pos_estimate_.reset();
            vel_estimate_.reset();
            pos_circular_.reset();
            return false;
        }
        if (sample_hall_states_) states_seen_count_[hall_state_]++;
        int hall = hall_ab::decode(hall_state_ ^ config_.hall_polarity);
        float raw_phase = hall_ab::wrap(elec_rad_per_enc * config_.direction *
            (static_cast<float>(count_in_cpr_ - config_.phase_offset) + 0.5f - config_.phase_offset_float));
        if (hall_ab_collecting_) {
            float scan_vel = axis_->open_loop_controller_.phase_vel_.any().value_or(0.0f);
            hall_ab_collector_.sample(hall, raw_phase, delta_enc, hall_ab_calibration_direction_,
                std::abs(scan_vel) * current_meas_period / elec_rad_per_enc);
            if (hall_ab_collector_.failed) {
                set_error(ERROR_HALL_AB_CALIBRATION_FAILED);
                return false;
            }
        }
        if (config_.hall_ab_calibration.calibrated && !hall_ab_calibrating_) {
            const auto& cal = config_.hall_ab_calibration;
            if ((config_.pre_calibrated || hall_ab_offset_valid_) &&
                (!config_.hall_polarity_calibrated ||
                 !cal.metadata_matches(config_.cpr, axis_->motor_.config_.pole_pairs,
                             config_.direction, config_.hall_polarity))) {
                set_error(ERROR_HALL_AB_CALIBRATION_FAILED);
                return false;
            }
            if (config_.pre_calibrated || hall_ab_offset_valid_) {
                if (!hall_ab_tracker_.update(cal, hall, elec_rad_per_enc * config_.direction * delta_enc,
                        current_meas_period, config_.hall_ab_max_error, config_.hall_ab_correction_rate,
                        hall_ab_offset_valid_ ? raw_phase : NAN)) {
                    set_error(ERROR_HALL_AB_PHASE_MISMATCH);
                    return false;
                }
                is_ready_ = hall_ab_tracker_.ready;
                if (is_ready_) {
                    phase_ = hall_ab::wrap(hall_ab_tracker_.phase +
                        elec_rad_per_enc * config_.direction * (interpolation_ - 0.5f));
                    phase_vel_ = (2*M_PI) * *vel_estimate_.present() * axis_->motor_.config_.pole_pairs *
                        config_.direction + hall_ab_tracker_.correction_velocity;
                }
                return true;
            }
        }
        // Bench offset calibration establishes an accurate session-only phase.
        // A reboot can only become ready via the calibrated Hall reference above.
        is_ready_ = hall_ab_offset_valid_;
        if (!is_ready_) {
            // pre_calibrated may be disabled while the shaft is moved by hand.
            // Re-enabling it must bootstrap at the current Hall sector, never
            // resume an old phase that stopped integrating AB displacement.
            hall_ab_tracker_.reset();
        }
    }
    if (is_ready_) {
        phase_ = wrap_pm_pi(ph) * config_.direction;
        phase_vel_ = (2*M_PI) * *vel_estimate_.present() * axis_->motor_.config_.pole_pairs * config_.direction;
    }

    return true;
}
