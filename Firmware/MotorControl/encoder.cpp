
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

void Encoder::setup() {
#if HALL_AB_M0_TEST
    mode_ = config_.mode;
    if ((axis_->axis_num_ == 0 && mode_ != MODE_INCREMENTAL && mode_ != MODE_HALL_AB) ||
        (axis_->axis_num_ != 0 && mode_ != MODE_INCREMENTAL)) {
        set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        return;
    }
    if (mode_ == MODE_HALL_AB) {
        config_.use_index = false;
        is_ready_ = false; // wait for a valid, stable Hall sample
        hall_ab_offset_valid_ = false;
        hall_ab_tracker_ = {};
        hall_ab_geometry_.build(config_.hall_ab_calibration);
    }
#endif
    HAL_TIM_Encoder_Start(timer_, TIM_CHANNEL_ALL);
    set_idx_subscribe();

    mode_ = config_.mode;

    spi_task_.config = {
        .Mode = SPI_MODE_MASTER,
        .Direction = SPI_DIRECTION_2LINES,
        .DataSize = SPI_DATASIZE_16BIT,
        .CLKPolarity = (mode_ == MODE_SPI_ABS_AEAT || mode_ == MODE_SPI_ABS_MA732) ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW,
        .CLKPhase = SPI_PHASE_2EDGE,
        .NSS = SPI_NSS_SOFT,
        .BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16,
        .FirstBit = SPI_FIRSTBIT_MSB,
        .TIMode = SPI_TIMODE_DISABLE,
        .CRCCalculation = SPI_CRCCALCULATION_DISABLE,
        .CRCPolynomial = 10,
    };

    if (mode_ == MODE_SPI_ABS_MA732) {
        abs_spi_dma_tx_[0] = 0x0000;
    }

    if(mode_ & MODE_FLAG_ABS){
        abs_spi_cs_pin_init();

        if (axis_->controller_.config_.anticogging.pre_calibrated) {
            axis_->controller_.anticogging_valid_ = true;
        }
    }
}

void Encoder::set_error(Error error) {
#if HALL_AB_M0_TEST
    if (mode_ == MODE_HALL_AB) {
        is_ready_ = false;
        hall_ab_offset_valid_ = false;
        hall_ab_compensation_active_ = false;
        hall_ab_tracker_.ready = false;
        hall_ab_tracker_.locked = false;
        hall_ab_tracker_.failed = true;
        phase_.reset();
        phase_vel_.reset();
        axis_->motor_.disarm();
    }
#endif
    vel_estimate_valid_ = false;
    pos_estimate_valid_ = false;
    error_ |= error;
    axis_->error_ |= Axis::ERROR_ENCODER_FAILED;
}

bool Encoder::do_checks(){
    return error_ == ERROR_NONE;
}

//--------------------
// Hardware Dependent
//--------------------

// Triggered when an encoder passes over the "Index" pin
// TODO: only arm index edge interrupt when we know encoder has powered up
// (maybe by attaching the interrupt on start search, synergistic with following)
void Encoder::enc_index_cb() {
    if (config_.use_index) {
        set_circular_count(0, false);
        if (config_.use_index_offset)
            set_linear_count((int32_t)(config_.index_offset * config_.cpr));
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

    // Disable interrupt
    index_gpio_.unsubscribe();
}

void Encoder::set_idx_subscribe(bool override_enable) {
#if HALL_AB_M0_TEST
    if (axis_->axis_num_ != 0) return; // M1 Z belongs to axis0 in this prototype
    if (config_.mode == MODE_HALL_AB) {
        index_gpio_.unsubscribe();
        return;
    }
#endif
    if (config_.use_index && (override_enable || !config_.find_idx_on_lockin_only)) {
        if (!index_gpio_.subscribe(true, false, enc_index_cb_wrapper, this)) {
            odrv.misconfigured_ = true;
        }
    } else if (!config_.use_index || config_.find_idx_on_lockin_only) {
        index_gpio_.unsubscribe();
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
#if HALL_AB_M0_TEST
    if (config_.mode == MODE_HALL_AB) {
        config_.pre_calibrated = config_.pre_calibrated && config_.hall_polarity_calibrated &&
            config_.hall_ab_calibration.matches(config_.cpr, axis_->motor_.config_.pole_pairs,
                                                config_.direction, config_.hall_polarity);
        return;
    }
#endif
    // TODO: restoring config from python backup is fragile here (ACIM motor type must be set first)
    if (axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_ACIM) {
        if (!is_ready_)
            config_.pre_calibrated = false;
        if (mode_ == MODE_INCREMENTAL && !index_found_)
            config_.pre_calibrated = false;
    }
}

// Function that sets the current encoder count to a desired 32-bit value.
void Encoder::set_linear_count(int32_t count) {
    // Disable interrupts to make a critical section to avoid race condition
    uint32_t prim = cpu_enter_critical();

    // Update states
    shadow_count_ = count;
    pos_estimate_counts_ = (float)count;
    tim_cnt_sample_ = count;

#if HALL_AB_M0_TEST
    if (mode_ == MODE_HALL_AB) {
        hall_ab_z_ = {};
        hall_ab_reference_ = {};
        hall_ab_feedback_ = {};
        hall_ab_startup_ = {};
        hall_ab_tracker_ = {};
        hall_ab_offset_valid_ = false;
        is_ready_ = false;
    }
#endif
    //Write hardware last
    timer_->Instance->CNT = count;

    cpu_exit_critical(prim);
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
    config_.use_index = true;
    index_found_ = false;
    set_idx_subscribe();

    bool success = axis_->run_lockin_spin(axis_->config_.calibration_lockin, false);
    return success;
}

bool Encoder::run_direction_find() {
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
#if HALL_AB_M0_TEST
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
#endif
    Axis::LockinConfig_t lockin_config = axis_->config_.calibration_lockin;
#if HALL_AB_M0_TEST
    if (mode_ == MODE_HALL_AB) {
        lockin_config.current = axis_->motor_.config_.calibration_current;
        lockin_config.vel = std::abs(config_.calib_scan_omega);
        lockin_config.accel = std::abs(lockin_config.accel);
    }
#endif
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
#if HALL_AB_M0_TEST
    if (mode_ == MODE_HALL_AB) {
        success = success && axis_->check_for_errors() && odrv.error_ == ODrive::ERROR_NONE;
    }
#endif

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
#if HALL_AB_M0_TEST
    if (mode_ == MODE_HALL_AB) return run_hall_ab_calibration();
#endif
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

#if HALL_AB_M0_TEST
bool Encoder::uses_m1_encoder_port() const {
    return timer_ == &htim4;
}

float Encoder::get_hall_ab_edge(uint8_t edge, bool reverse) {
    if (edge >= 6 || !config_.hall_ab_calibration.calibrated) return NAN;
    return reverse ? config_.hall_ab_calibration.reverse[edge] : config_.hall_ab_calibration.forward[edge];
}

void Encoder::setup_hall_ab_z() {
    if (axis_->axis_num_ != 0 || mode_ != MODE_HALL_AB) return;
    if (!config_.hall_ab_compensation.valid()) {
        set_error(ERROR_HALL_AB_CALIBRATION_FAILED);
        return;
    }
    hall_ab_lut_.build(config_.hall_ab_compensation);
    Stm32Gpio z_gpio{M1_ENC_Z_GPIO_Port, M1_ENC_Z_Pin};
    CRITICAL_SECTION() {
        z_gpio.unsubscribe();
        if (config_.hall_ab_compensation.enabled || hall_ab_z_monitor_enabled_) {
            if (!z_gpio.subscribe(true, false,
                    [](void* ctx) { static_cast<Encoder*>(ctx)->hall_ab_z_cb(); }, this)) {
                set_error(ERROR_HALL_AB_CALIBRATION_FAILED);
            }
        }
    }
}

bool Encoder::set_hall_ab_compensation(float a, float b, float c, float d, bool enable) {
    hall_ab::Compensation model{enable,a,b,c,d};
    if (axis_->axis_num_ != 0 || mode_ != MODE_HALL_AB || axis_->motor_.is_armed_ ||
        axis_->current_state_ != Axis::AXIS_STATE_IDLE || !model.valid()) return false;
    CRITICAL_SECTION() {
        config_.pre_calibrated = false;
        config_.hall_ab_calibration.calibrated = false;
        hall_ab_offset_valid_ = is_ready_ = false;
        hall_ab_compensation_active_ = false;
        hall_ab_reference_ = {};
        hall_ab_z_ = {};
        hall_ab_startup_ = {};
        hall_ab_tracker_ = {};
        config_.hall_ab_compensation = model;
    }
    setup_hall_ab_z();
    return error_ == ERROR_NONE;
}

bool Encoder::set_hall_ab_z_monitor(bool enable) {
    if (axis_->axis_num_ != 0 || mode_ != MODE_HALL_AB || axis_->motor_.is_armed_) return false;
    CRITICAL_SECTION() {
        hall_ab_z_monitor_enabled_ = enable;
        if (enable) {
            hall_ab_trace_.size = 0;
            hall_ab_trace_.last_hall = -1;
        }
    }
    setup_hall_ab_z();
    return error_ == ERROR_NONE;
}

uint32_t Encoder::get_hall_ab_diag_sample(uint32_t index) {
    return index < hall_ab_trace_.size ? hall_ab_trace_.samples[index] : UINT32_MAX;
}

void Encoder::hall_ab_z_cb() {
    uint16_t count = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(timer_));
    uint8_t hall = (hallA_gpio_.read() ? 1 : 0) |
                  (hallB_gpio_.read() ? 2 : 0) | (hallC_gpio_.read() ? 4 : 0);
    hall_ab_z_.sample(count, hall, HAL_GetTick());
}

bool Encoder::run_hall_ab_calibration() {
    if (axis_->axis_num_ != 0 || !hall_ab_offset_valid_ || !config_.hall_polarity_calibrated ||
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
    if (config_.hall_ab_compensation.enabled && !hall_ab_reference_.valid) {
        set_error(ERROR_HALL_AB_CALIBRATION_FAILED);
        return false;
    }
    result.compensation = config_.hall_ab_compensation;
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
        lockin.ramp_distance = direction * M_PI;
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
    success = success && result.valid();
    hall_ab::Geometry geometry;
    if (success) geometry.build(result);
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
        hall_ab_tracker_ = {};
        is_ready_ = false;
        if (success) {
            hall_ab_geometry_ = geometry;
            config_.hall_ab_calibration = result;
        }
    }
    if (!success) {
        hall_ab_offset_valid_ = false;
        set_error(ERROR_HALL_AB_CALIBRATION_FAILED);
    }
    return success;
}

#endif

// @brief Turns the motor in one direction for a bit and then in the other
// direction in order to find the offset between the electrical phase 0
// and the encoder state 0.
bool Encoder::run_offset_calibration() {
    const float start_lock_duration = 1.0f;
#if HALL_AB_M0_TEST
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
#endif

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
#if HALL_AB_M0_TEST
    if (mode_ == MODE_HALL_AB) set_linear_count(count_in_cpr_);
    else
#endif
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

#if HALL_AB_M0_TEST
    if (mode_ == MODE_HALL_AB) {
        // Do not let an IRQ disarm between the success check and publishing a
        // session-valid reference. No interrupted/empty scan may commit.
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
                hall_ab_offset_valid_ = true;
                is_ready_ = true;
            }
        }
        return success;
    }
#endif

    // Motor disarmed because of an error
    if (!axis_->motor_.is_armed_) {
        return false;
    }

    axis_->motor_.disarm();

    config_.phase_offset = encvaluesum / num_steps;
    int32_t residual = encvaluesum - ((int64_t)config_.phase_offset * (int64_t)num_steps);
    config_.phase_offset_float = (float)residual / (float)num_steps + 0.5f;  // add 0.5 to center-align state to phase

    is_ready_ = true;
    return true;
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
    switch (mode_) {
#if HALL_AB_M0_TEST
        case MODE_HALL_AB:
#endif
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
#if HALL_AB_M0_TEST
    return false; // This bench profile keeps SPI encoder transactions disabled.
#endif
    if (mode_ & MODE_FLAG_ABS){
        if (Stm32SpiArbiter::acquire_task(&spi_task_)) {
            spi_task_.ncs_gpio = abs_spi_cs_gpio_;
            spi_task_.tx_buf = (uint8_t*)abs_spi_dma_tx_;
            spi_task_.rx_buf = (uint8_t*)abs_spi_dma_rx_;
            spi_task_.length = 1;
            spi_task_.on_complete = [](void* ctx, bool success) { ((Encoder*)ctx)->abs_spi_cb(success); };
            spi_task_.on_complete_ctx = this;
            spi_task_.next = nullptr;
            
            spi_arbiter_->transfer_async(&spi_task_);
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

    if (!success) {
        goto done;
    }

    switch (mode_) {
        case MODE_SPI_ABS_AMS: {
            uint16_t rawVal = abs_spi_dma_rx_[0];
            // check if parity is correct (even) and error flag clear
            // if (ams_parity(rawVal) || ((rawVal >> 14) & 1)) {
            //     goto done;
            // }
            pos = rawVal & 0x3fff;
        } break;

        case MODE_SPI_ABS_CUI: {
            uint16_t rawVal = abs_spi_dma_rx_[0];
            // check if parity is correct
            if (cui_parity(rawVal)) {
                goto done;
            }
            pos = rawVal & 0x3fff;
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
#if HALL_AB_M0_TEST
    return; // SPI is disabled for this single-motor bench profile.
#endif
    // Decode and init cs pin
#if HW_VERSION_MAJOR == 4
    if (mode_ == MODE_SPI_ABS_MA732)
        abs_spi_cs_gpio_ = {GPIOA, GPIO_PIN_15};
    else
#else
    abs_spi_cs_gpio_ = get_gpio(config_.abs_spi_cs_gpio_pin);
#endif
    abs_spi_cs_gpio_.config(GPIO_MODE_OUTPUT_PP, GPIO_PULLUP);

    // Write pin high
    abs_spi_cs_gpio_.write(true);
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
#if HALL_AB_M0_TEST
    int16_t count_sample = tim_cnt_sample_;
    bool hall_ab_config_valid = true;
    if (mode_ == MODE_HALL_AB) {
        // Freeze one coherent software snapshot before a higher-priority
        // sampling IRQ can replace it. GPIO capture and the encoder CNT have a small
        // fixed hardware read skew, but cannot now come from different cycles.
        CRITICAL_SECTION() {
            count_sample = tim_cnt_sample_;
            decode_hall_samples();
            if (hall_ab_z_monitor_enabled_) {
                hall_ab_trace_.sample(static_cast<uint16_t>(count_sample), hall_state_);
            }
        }
        hall_ab_config_valid = config_.mode == mode_ && !config_.use_index &&
            config_.cpr > 0 && axis_->motor_.config_.pole_pairs > 0;
        if (!hall_ab_config_valid) {
            set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        }
        if (hall_ab_tracker_.failed && !axis_->motor_.is_armed_) {
            if (error_ == ERROR_NONE) {
                hall_ab_startup_ = {};
                hall_ab_reference_ = {};
                hall_ab_z_ = {};
                hall_ab_tracker_ = {}; // explicit clear_errors permits a fresh reference
                hall_ab_offset_valid_ = false;
            }
        }
    }
#endif
    // update internal encoder state.
    int32_t delta_enc = 0;
    int32_t pos_abs_latched = pos_abs_; //LATCH

    switch (mode_) {
#if HALL_AB_M0_TEST
        case MODE_HALL_AB: {
            delta_enc = hall_ab::delta16(static_cast<uint16_t>(count_sample),
                                        static_cast<uint16_t>(shadow_count_));
        } break;
#endif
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
#if HALL_AB_M0_TEST
    if (mode_ == MODE_HALL_AB && !hall_ab_config_valid) return false;
#endif
    count_in_cpr_ += delta_enc;
    count_in_cpr_ = mod(count_in_cpr_, config_.cpr);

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
    
#if HALL_AB_M0_TEST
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
        float correction = 0.0f, slope = 1.0f;
        float displacement = elec_rad_per_enc * config_.direction * delta_enc;
        hall_ab_compensation_active_ = false;
        if (config_.hall_ab_compensation.enabled) {
            uint32_t sequence; uint16_t z_count;
            CRITICAL_SECTION() {
                sequence = hall_ab_z_.edges;
                z_count = static_cast<uint16_t>(hall_ab_z_.count);
            }
            if (!hall_ab_reference_.update(static_cast<uint16_t>(count_sample), delta_enc,
                                           sequence, z_count, config_.cpr)) {
                set_error(ERROR_HALL_AB_PHASE_MISMATCH);
                return false;
            }
            if (hall_ab_reference_.valid) {
                correction = hall_ab_lut_.correction(hall_ab_reference_.relative, config_.cpr, &slope);
                float previous = hall_ab_lut_.correction(hall_ab_reference_.relative-delta_enc, config_.cpr);
                displacement += axis_->motor_.config_.pole_pairs * config_.direction * (correction-previous);
            }
        }
        // Use the same mechanical correction for servo feedback and FOC.
        // Raw hardware counts/PLL remain available for calibration and count
        // interpolation; neither the first Z nor later Z pulses reset position.
        float raw_position_delta = wrap_pm(pos_cpr_counts_ - pos_cpr_counts_last,
                                           static_cast<float>(config_.cpr));
        bool corrected_feedback = hall_ab_feedback_.update(shadow_count_, delta_enc,
            pos_estimate_counts_, vel_estimate_counts_, raw_position_delta, correction, config_.cpr,
            config_.hall_ab_compensation.enabled && hall_ab_reference_.valid,
            current_meas_period, pll_kp_, pll_ki_);
        if (corrected_feedback) {
            pos_estimate_ = hall_ab_feedback_.position_counts / config_.cpr;
            vel_estimate_ = hall_ab_feedback_.velocity_counts / config_.cpr;
            pos_circular_ = fmodf_pos(pos_circular +
                (hall_ab_feedback_.position_delta - raw_position_delta) / config_.cpr,
                axis_->controller_.config_.circular_setpoint_range);
        }
        float raw_phase = hall_ab::wrap(elec_rad_per_enc * config_.direction *
            (static_cast<float>(count_in_cpr_ - config_.phase_offset) + 0.5f - config_.phase_offset_float)
            + axis_->motor_.config_.pole_pairs * config_.direction * correction);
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
                 !(cal.compensation == config_.hall_ab_compensation) ||
                 !cal.metadata_matches(config_.cpr, axis_->motor_.config_.pole_pairs,
                             config_.direction, config_.hall_polarity))) {
                set_error(ERROR_HALL_AB_CALIBRATION_FAILED);
                return false;
            }
            if (config_.pre_calibrated || hall_ab_offset_valid_) {
                float interpolation = elec_rad_per_enc * config_.direction * (interpolation_ - 0.5f) * slope;
                float seed = hall_ab_offset_valid_ ? raw_phase : NAN;
                if (config_.hall_ab_compensation.enabled && !hall_ab_tracker_.ready) {
                    if (!hall_ab_startup_.update(cal, hall, elec_rad_per_enc * config_.direction * delta_enc,
                                               current_meas_period, &hall_ab_geometry_)) {
                        set_error(ERROR_HALL_AB_PHASE_MISMATCH);
                        return false;
                    }
                    if (hall_ab_startup_.ready) seed = hall_ab_startup_.phase - interpolation;
                    if (!hall_ab_reference_.valid || !hall_ab_startup_.ready) {
                        is_ready_ = hall_ab_startup_.ready;
                        if (is_ready_) {
                            phase_ = hall_ab_startup_.phase;
                            phase_vel_ = hall_ab_startup_.velocity;
                        }
                        return true;
                    }
                }
                if (!hall_ab_tracker_.update(cal, hall, displacement,
                        current_meas_period, config_.hall_ab_max_error, config_.hall_ab_correction_rate, seed, &hall_ab_geometry_)) {
                    set_error(ERROR_HALL_AB_PHASE_MISMATCH);
                    return false;
                }
                is_ready_ = hall_ab_tracker_.ready;
                if (is_ready_) {
                    hall_ab_compensation_active_ = config_.hall_ab_compensation.enabled;
                    phase_ = hall_ab::wrap(hall_ab_tracker_.phase + interpolation);
                    phase_vel_ = (2*M_PI) * *vel_estimate_.present() * axis_->motor_.config_.pole_pairs *
                        config_.direction * (corrected_feedback ? 1.0f : slope) + hall_ab_tracker_.correction_velocity;
                } else if (config_.hall_ab_compensation.enabled && hall_ab_startup_.ready) {
                    is_ready_ = true;
                    phase_ = hall_ab_startup_.phase;
                    phase_vel_ = hall_ab_startup_.velocity;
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
            hall_ab_tracker_ = {};
            hall_ab_startup_ = {};
        }
    }
#endif
    if (is_ready_) {
        phase_ = wrap_pm_pi(ph) * config_.direction;
        phase_vel_ = (2*M_PI) * *vel_estimate_.present() * axis_->motor_.config_.pole_pairs * config_.direction;
    }

    return true;
}
