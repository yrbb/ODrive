#ifndef __ENCODER_HPP
#define __ENCODER_HPP

class Encoder;

#include <board.h> // needed for arm_math.h
#include <Drivers/STM32/stm32_spi_arbiter.hpp>
#include "utils.hpp"
#include <autogen/interfaces.hpp>
#include "component.hpp"
#include "hall_ab.hpp"
#include "pwm_phase.hpp"


class Encoder : public ODriveIntf::EncoderIntf {
public:
    static constexpr uint32_t MODE_FLAG_ABS = 0x100;
    static constexpr std::array<float, 6> hall_edge_defaults = 
        {0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f};

    struct Config_t {
        Mode mode = MODE_INCREMENTAL;
        float calib_range = 0.02f; // Accuracy required to pass encoder cpr check
        float calib_scan_distance = 16.0f * M_PI; // rad electrical
        float calib_scan_omega = 4.0f * M_PI; // rad/s electrical
        float bandwidth = 1000.0f;
        int32_t phase_offset = 0;        // Offset between encoder count and rotor electrical phase
        float phase_offset_float = 0.0f; // Sub-count phase alignment offset
        int32_t cpr = (2048 * 4);   // Default resolution of CUI-AMT102 encoder,
        float index_offset = 0.0f;
        bool use_index = false;
        bool pre_calibrated = false; // If true, this means the offset stored in
                                    // configuration is valid and does not need
                                    // be determined by run_offset_calibration.
                                    // In this case the encoder will enter ready
                                    // state as soon as the index is found.
        int32_t direction = 0; // direction with respect to motor
        bool use_index_offset = true;
        bool enable_phase_interpolation = true; // Use velocity to interpolate inside the count state
        bool find_idx_on_lockin_only = false; // Only be sensitive during lockin scan constant vel state
        bool ignore_illegal_hall_state = false; // dont error on bad states like 000 or 111
        uint8_t hall_polarity = 0;
        bool hall_polarity_calibrated = false;
        std::array<float, 6> hall_edge_phcnt = hall_edge_defaults;
        uint16_t abs_spi_cs_gpio_pin = 1;
        uint16_t sincos_gpio_pin_sin = 3;
        uint16_t sincos_gpio_pin_cos = 4;

        hall_ab::Calibration hall_ab_calibration;
        float hall_ab_calib_max_error = 0.2f; // maximum repeatability error [rad electrical]
        float hall_ab_max_error = 0.9f; // runtime phase plausibility [rad electrical]
        float hall_ab_correction_rate = 1.0f; // bounded reference slew [rad/s electrical]


        bool pwm_phase_calibrated = false;
        uint16_t pwm_gpio_pin = 1;
        int32_t pwm_counts_per_period = 1024;
        float pwm_duty_min = 0.02f;
        float pwm_duty_max = 0.98f;
        int32_t pwm_direction = -1;
        float pwm_count_offset = 0.0f;

        // custom setters
        Encoder* parent = nullptr;
        void set_mode(Mode value);
        bool prepare_pwm_config_change();
        void set_pwm_phase_calibrated(bool value);
        void set_pwm_gpio_pin(uint16_t value);
        void set_pwm_counts_per_period(int32_t value);
        void set_pwm_duty_min(float value);
        void set_pwm_duty_max(float value);
        void set_pwm_direction(int32_t value);
        void set_pwm_count_offset(float value);
        void set_use_index(bool value);
        void set_find_idx_on_lockin_only(bool value) { find_idx_on_lockin_only = value; parent->set_idx_subscribe(); }
        void set_abs_spi_cs_gpio_pin(uint16_t value);
        void set_pre_calibrated(bool value) { pre_calibrated = value; parent->check_pre_calibrated(); }
        void set_bandwidth(float value) { bandwidth = value; parent->update_pll_gains(); }
    };

    Encoder(TIM_HandleTypeDef* timer, Stm32Gpio index_gpio,
            Stm32Gpio hallA_gpio, Stm32Gpio hallB_gpio, Stm32Gpio hallC_gpio,
            Stm32SpiArbiter* spi_arbiter);
    
    bool apply_config(ODriveIntf::MotorIntf::MotorType motor_type);
    void setup();
    bool config_matches_mode();
    bool validate_config();
    bool validate_pwm_config();
    void set_error(Error error);
    bool do_checks();

    void enc_index_cb();
    void apply_index_event();
    void set_idx_subscribe(bool override_enable = false);
    void stop_idx_capture();
#if BOARD_V11
    void on_index_capture();
#endif
    void update_pll_gains();
    void check_pre_calibrated();

    void set_linear_count(int32_t count);
    void reset_count_state(int32_t count); // caller masks interrupts
    void set_circular_count(int32_t count, bool update_offset);
    bool calib_enc_offset(float voltage_magnitude);

    bool run_index_search();
    bool run_direction_find();
    bool run_hall_polarity_calibration();
    bool run_hall_phase_calibration();
    bool uses_m1_encoder_port() const;
#if BOARD_V11
    static constexpr bool uses_dedicated_hall = true;
#else
    static constexpr bool uses_dedicated_hall = false;
#endif
    bool run_hall_ab_calibration();
    float get_hall_ab_edge(uint8_t edge, bool reverse);
    bool run_offset_calibration();
    void sample_now();
    bool read_sampled_gpio(Stm32Gpio gpio);
    void decode_hall_samples();
    int32_t hall_model(float internal_pos);
    bool update();
    void pwm_setup();
    void pwm_edge();
    void pwm_stop();
    bool update_pwm_phase();
    std::tuple<uint32_t, float, int32_t, bool> get_pwm_sample() override;
    std::tuple<uint32_t, uint32_t, uint32_t, int32_t, bool> get_pwm_measurement() override;

    TIM_HandleTypeDef* timer_;
    Stm32Gpio index_gpio_;
    Stm32Gpio hallA_gpio_;
    Stm32Gpio hallB_gpio_;
    Stm32Gpio hallC_gpio_;
    Stm32SpiArbiter* spi_arbiter_;
    Axis* axis_ = nullptr; // set by Axis constructor

    Config_t config_;

    Error error_ = ERROR_NONE;
    bool index_found_ = false;
    bool index_pending_ = false;
    uint16_t index_count_ = 0;
    int32_t index_capture_ab_ = 0;
    uint32_t index_pulse_width_cycles_ = 0;
    uint32_t index_rejected_pulses_ = 0;
#if BOARD_V11
    bool index_have_rise_ = false;
    uint16_t index_rise_count_ = 0;
    int32_t index_rise_ab_ = 0;
    uint32_t index_rise_cycles_ = 0;
#endif
    bool is_ready_ = false;
    int32_t shadow_count_ = 0;
    int32_t count_in_cpr_ = 0;
    float interpolation_ = 0.0f;
    OutputPort<float> phase_ = 0.0f;     // [rad]
    OutputPort<float> phase_vel_ = 0.0f; // [rad/s]
    float pos_estimate_counts_ = 0.0f;  // [count]
    float pos_cpr_counts_ = 0.0f;  // [count]
    float delta_pos_cpr_counts_ = 0.0f;  // [count] phase detector result for debug
    float vel_estimate_counts_ = 0.0f;  // [count/s]
    float pll_kp_ = 0.0f;   // [count/s / count]
    float pll_ki_ = 0.0f;   // [(count/s^2) / count]
    float calib_scan_response_ = 0.0f; // debug report from offset calib
    int32_t pos_abs_ = 0;
    float spi_error_rate_ = 0.0f;

    bool pwm_valid_ = false;
    bool pwm_phase_initialized_ = false;
    float pwm_period_ = 0.0f;
    float pwm_duty_ = 0.0f;
    float pwm_duty_min_seen_ = 1.0f;
    float pwm_duty_max_seen_ = 0.0f;
    int32_t pwm_capture_count_ = 0;
    uint32_t pwm_frame_count_ = 0;
    uint32_t pwm_invalid_frames_ = 0;
    Stm32Gpio pwm_gpio_;
    pwm_phase::Capture pwm_capture_;
    pwm_phase::Startup pwm_startup_;
    uint32_t pwm_last_valid_timestamp_ = 0;
    bool pwm_have_valid_frame_ = false;
    int8_t pwm_capture_channel_ = -1;
    bool pwm_discard_pending_ = false;
    bool pwm_capture_active_ = false;

    OutputPort<float> pos_estimate_ = 0.0f; // [turn]
    OutputPort<float> vel_estimate_ = 0.0f; // [turn/s]
    OutputPort<float> pos_circular_ = 0.0f; // [turn]

    bool pos_estimate_valid_ = false;
    bool vel_estimate_valid_ = false;

    int16_t tim_cnt_sample_ = 0; // 
    static const constexpr GPIO_TypeDef* ports_to_sample[] = { GPIOA, GPIOB, GPIOC };
    uint16_t port_samples_[sizeof(ports_to_sample) / sizeof(ports_to_sample[0])];
    // Updated by low_level pwm_adc_cb
    uint8_t hall_state_ = 0x0; // bit[0] = HallA, .., bit[2] = HallC
    std::optional<uint8_t> last_hall_cnt_ = std::nullopt; // Used to find hall edges for calibration
    bool calibrate_hall_phase_ = false;
    bool sample_hall_states_ = false;
    bool sample_hall_phase_ = false;
    std::array<int, 8> states_seen_count_; // for hall polarity calibration
    std::array<int, 6> hall_phase_calib_seen_count_;

    hall_ab::Tracker hall_ab_tracker_;
    hall_ab::Collector hall_ab_collector_;
    bool hall_ab_offset_valid_ = false; // only valid in this power/counting session
    bool hall_ab_calibrating_ = false;
    bool hall_ab_collecting_ = false;
    int hall_ab_calibration_direction_ = 1;

    float sincos_sample_s_ = 0.0f;
    float sincos_sample_c_ = 0.0f;

    bool abs_spi_start_transaction();
    void abs_spi_cb(bool success);
    void abs_spi_cs_pin_init();
    bool abs_spi_pos_updated_ = false;
    Mode mode_ = MODE_INCREMENTAL;
    bool mode_changed_ = false; // A mode/CS change takes effect only after reboot.
    Stm32Gpio abs_spi_cs_gpio_;
    uint32_t abs_spi_cr1;
    uint32_t abs_spi_cr2;
    uint16_t abs_spi_dma_tx_[1] = {0xFFFF};
    uint16_t abs_spi_dma_rx_[1];
    Stm32SpiArbiter::SpiTask spi_task_;

    constexpr float getCoggingRatio(){
        return 1.0f / 3600.0f;
    }

};

#endif // __ENCODER_HPP
