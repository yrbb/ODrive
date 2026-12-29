"""Compile the production mode/configuration and SPI decode methods with host stubs."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


def method(source, signature):
    start = source.index(signature)
    opening = source.index('{', start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


class EncoderModeTests(unittest.TestCase):
    def test_modes_switching_resources_and_spi_frames(self):
        source = (ROOT / 'Firmware/MotorControl/encoder.cpp').read_text()
        methods = '\n'.join(method(source, signature) for signature in (
            'void Encoder::Config_t::set_mode', 'void Encoder::Config_t::set_use_index',
            'void Encoder::Config_t::set_abs_spi_cs_gpio_pin',
            'bool Encoder::config_matches_mode', 'bool Encoder::validate_config',
            'void Encoder::set_error', 'void Encoder::set_idx_subscribe', 'void Encoder::stop_idx_capture',
            'bool Encoder::validate_pwm_config', 'bool Encoder::Config_t::prepare_pwm_config_change',
            'void Encoder::Config_t::set_pwm_phase_calibrated', 'void Encoder::Config_t::set_pwm_gpio_pin',
            'bool Encoder::update_pwm_phase', 'std::tuple<uint32_t, float, int32_t, bool> Encoder::get_pwm_sample',
            'std::tuple<uint32_t, uint32_t, uint32_t, int32_t, bool> Encoder::get_pwm_measurement',
            'uint8_t ams_parity', 'uint8_t cui_parity', 'void Encoder::abs_spi_cb',
        ))
        shim = r'''
#include <array>
#include <cassert>
#include <cstdint>
#include <tuple>
#include <new>
#include "pwm_phase.hpp"
struct { uint32_t CNT=0; } tim5;
auto* TIM5=&tim5;
struct { uint32_t DIER=0, CCER=0, SR=0; } tim3;
auto* TIM3=&tim3;
constexpr uint32_t TIM_DIER_CC3IE=8, TIM_DIER_CC4IE=16, TIM_CCER_CC3E=256, TIM_CCER_CC4E=4096;
constexpr uint32_t TIM_SR_CC3IF=8, TIM_SR_CC4IF=16, TIM_SR_CC3OF=2048, TIM_SR_CC4OF=4096;
constexpr uint32_t TIM_APB1_CLOCK_HZ=84000000;
namespace fibre { bool is_endpoint_ref_valid(int value) {return value!=0;} }
void enc_index_cb_wrapper(void*) {}
void enc_pwm_cb_wrapper(void*) {}
#define BOARD_V11 1
#define HW_VERSION_MAJOR 3
#define HW_VERSION_MINOR 6
#define CRITICAL_SECTION() if (true)
constexpr int GPIO_COUNT = 17;
struct Gpio { bool valid; unsigned pin_mask_=0; bool subscribed=false; operator bool() const { return valid; }
    unsigned get_pin_number() { unsigned n=0, mask=pin_mask_; while(mask>1){++n;mask>>=1;}return n; }
    bool subscribe(bool,bool,void(*)(void*),void*) {subscribed=true; return true;}
    void unsubscribe(void(*)(void*),void*) {subscribed=false;} };
Gpio get_gpio(unsigned i) {
    unsigned line=i==1?0:i==2?1:i==7?15:i==8?3:i==11?9:i==14?15:i%16;
    return {i > 0 && i < GPIO_COUNT && i != 3 && i != 4 && i != 5,1u<<line};
}
uint16_t channel_from_gpio(Gpio g) { return g ? 0 : UINT16_MAX; }
struct ODrive { bool misconfigured_=false; enum { GPIO_MODE_DIGITAL, GPIO_MODE_ANALOG_IN, GPIO_MODE_DIGITAL_PULL_UP, GPIO_MODE_DIGITAL_PULL_DOWN }; struct {
    struct {int endpoint=0;} pwm_mappings[4]; int gpio_modes[GPIO_COUNT] = {}; bool enable_uart_a = false; unsigned error_gpio_pin=0;
} config_; } odrv;
struct Motor { enum { MOTOR_TYPE_HIGH_CURRENT }; struct { int pole_pairs = 20; int motor_type = 0; } config_;
    bool is_armed_ = false; void disarm() { is_armed_=false; } };
struct Axis;
struct Encoder {
    enum Mode { MODE_INCREMENTAL, MODE_HALL, MODE_SINCOS, MODE_HALL_AB, MODE_ABZP,
        MODE_SPI_ABS_CUI=0x100, MODE_SPI_ABS_AMS, MODE_SPI_ABS_AEAT, MODE_SPI_ABS_RLS, MODE_SPI_ABS_MA732 };
    enum { MODE_FLAG_ABS=0x100, ERROR_NONE=0, ERROR_UNSUPPORTED_ENCODER_MODE=1, ERROR_PWM_CONFIG=4096, ERROR_PWM_SIGNAL_LOST=8192 };
    static constexpr bool uses_dedicated_hall = true;
    static constexpr std::array<float,6> hall_edge_defaults = {0,1,2,3,4,5};
    using Error=int;
    struct Cal { bool calibrated=false,ready=false,locked=false,failed=false; };
    struct Config_t {
        Mode mode = MODE_INCREMENTAL;
        bool pwm_phase_calibrated=false; unsigned pwm_gpio_pin=1; int pwm_counts_per_period=1024, pwm_direction=1;
        float pwm_duty_min=.02f,pwm_duty_max=.98f,pwm_count_offset=0;
        bool find_idx_on_lockin_only=false,pre_calibrated=false, hall_polarity_calibrated=false, use_index=false,use_index_offset=true;
        Cal hall_ab_calibration;
        int direction=1, phase_offset=0, cpr=16384;
        float phase_offset_float=0;
        std::array<float,6> hall_edge_phcnt = hall_edge_defaults;
        uint16_t abs_spi_cs_gpio_pin=7, sincos_gpio_pin_sin=1, sincos_gpio_pin_cos=2;
        Encoder* parent = nullptr;
        bool prepare_pwm_config_change(); void set_pwm_phase_calibrated(bool); void set_pwm_gpio_pin(uint16_t);
        void set_mode(Mode); void set_use_index(bool); void set_abs_spi_cs_gpio_pin(uint16_t);
    } config_;
    Axis* axis_;
    Mode mode_=MODE_INCREMENTAL;
    bool mode_changed_=false, is_ready_=false, index_found_=false, index_pending_=false, hall_ab_offset_valid_=false;
    bool index_have_rise_=false;
    Cal hall_ab_tracker_;
    Gpio index_gpio_{true},pwm_gpio_{false};
    bool pwm_phase_initialized_=false,pwm_capture_active_=false,pwm_have_valid_frame_=false,pwm_valid_=false;
    uint32_t pwm_frame_count_=0,pwm_last_valid_timestamp_=0,pwm_invalid_frames_=0;
    float pwm_period_=0,pwm_duty_=0,pwm_duty_min_seen_=1,pwm_duty_max_seen_=0;
    int32_t shadow_count_=0,pwm_capture_count_=0,tim_cnt_sample_=0,count_in_cpr_=0;
    pwm_phase::Capture pwm_capture_; pwm_phase::Startup pwm_startup_;
    bool update_pwm_phase(); std::tuple<uint32_t,float,int32_t,bool> get_pwm_sample();
    std::tuple<uint32_t,uint32_t,uint32_t,int32_t,bool> get_pwm_measurement();
    void set_circular_count(int32_t v,bool) {count_in_cpr_=v;}

    int error_=0, pos_abs_=0, subscriptions=0;
    bool abs_spi_pos_updated_=false;
    uint16_t abs_spi_dma_rx_[1] = {};
    struct Task { bool is_in_use=true; } spi_task_;
    bool vel_estimate_valid_=false,pos_estimate_valid_=false;
    struct Port { void reset() {} } phase_,phase_vel_;
    void pwm_stop() {pwm_capture_active_=false;}
    void set_error(Error);
    void set_idx_subscribe(bool override_enable=false);
    void stop_idx_capture();
    bool config_matches_mode(); bool validate_config(); bool validate_pwm_config(); void abs_spi_cb(bool);
};
struct Axis { enum { AXIS_STATE_IDLE=1,ERROR_ENCODER_FAILED=8 }; int current_state_=1, axis_num_=0,error_=0;
    Motor motor_; Encoder encoder_;
    struct { bool enable_step_dir=false,step_dir_always_on=false; unsigned step_gpio_pin=0,dir_gpio_pin=0; } config_;
    struct Endstop { struct { bool enabled=false; unsigned gpio_num=0; } config_; } min_endstop_,max_endstop_;
    struct { struct { unsigned gpio_num=0; } config_; } mechanical_brake_;
    struct { struct { int load_encoder_axis=0; } config_; } controller_;
};
std::array<Axis,2> axes;
struct Stm32SpiArbiter { static void release_task(Encoder::Task* t) { t->is_in_use=false; } };
'''
        assertions = r'''
void reset() {
    for (auto& axis:axes) { axis.~Axis(); new (&axis) Axis{}; }
    odrv = {};
    for (int i=0; i<2; ++i) {
        axes[i].axis_num_=i;
        axes[i].controller_.config_.load_encoder_axis=i;
        auto& e=axes[i].encoder_;
        e.axis_=&axes[i]; e.config_.parent=&e; e.config_.abs_spi_cs_gpio_pin=7+i; e.config_.pwm_gpio_pin=7+i; e.index_gpio_=get_gpio(i==0?11:14);
    }
}
int main() {
    using E=Encoder;
    const E::Mode modes[] = {E::MODE_INCREMENTAL,E::MODE_HALL,E::MODE_SINCOS,E::MODE_HALL_AB,E::MODE_ABZP,
        E::MODE_SPI_ABS_CUI,E::MODE_SPI_ABS_AMS,E::MODE_SPI_ABS_AEAT,E::MODE_SPI_ABS_RLS,E::MODE_SPI_ABS_MA732};
    for (int axis=0; axis<2; ++axis) for (auto mode:modes) {
        reset(); auto& e=axes[axis].encoder_;
        e.config_.mode=e.mode_=mode;
        e.config_.cpr= mode==E::MODE_ABZP ? 20480 : mode==E::MODE_HALL ? 120 : mode==E::MODE_SINCOS ? 6283 : mode==E::MODE_SPI_ABS_AEAT ? 4096 : 16384;
        if(mode==E::MODE_SINCOS) odrv.config_.gpio_modes[1]=odrv.config_.gpio_modes[2]=ODrive::GPIO_MODE_ANALOG_IN;
        assert(e.validate_config());
        e.config_.cpr=0; assert(!e.validate_config());
    }
    for (auto from:modes) for (auto to:modes) if (from!=to) {
        reset(); auto& e=axes[1].encoder_;
        e.mode_=e.config_.mode=from;
        e.is_ready_=e.config_.pre_calibrated=e.config_.hall_ab_calibration.calibrated=true; e.config_.pwm_phase_calibrated=true;
        e.config_.set_mode(to);
        assert(e.config_.mode==to && e.mode_==from && !e.config_matches_mode());
        assert(!e.is_ready_ && !e.config_.pre_calibrated && !e.config_.hall_ab_calibration.calibrated && !e.config_.pwm_phase_calibrated);
        assert(!axes[0].encoder_.mode_changed_ && e.error_==0);
        e.config_.set_mode(from); assert(!e.config_matches_mode()); // no reuse of old calibration
    }
    reset(); auto& e=axes[0].encoder_;
    e.config_.pre_calibrated=e.config_.use_index=true;
    e.config_.phase_offset=-1240;e.config_.phase_offset_float=-0.25f;
    e.config_.set_mode(E::MODE_ABZP);
    assert(e.config_.pre_calibrated && e.config_.use_index && e.config_.direction==1);
    assert(e.config_.phase_offset==-1240 && e.config_.phase_offset_float==-0.25f && !e.config_.pwm_phase_calibrated);
    reset();
    axes[0].motor_.is_armed_=true;
    e.config_.set_pwm_phase_calibrated(false);assert(e.error_==0 && axes[0].motor_.is_armed_);
    e.config_.set_mode(E::MODE_HALL_AB); assert(e.config_.mode==E::MODE_INCREMENTAL);
    e.config_.set_abs_spi_cs_gpio_pin(8); assert(e.config_.abs_spi_cs_gpio_pin==7 && !e.mode_changed_);
    axes[0].motor_.is_armed_=false; axes[0].current_state_=4;
    e.config_.set_mode(E::MODE_HALL_AB); assert(e.config_.mode==E::MODE_INCREMENTAL);
    e.config_.set_abs_spi_cs_gpio_pin(8); assert(e.config_.abs_spi_cs_gpio_pin==7 && !e.mode_changed_);
    axes[0].current_state_=1;
    e.config_.set_abs_spi_cs_gpio_pin(8); assert(e.mode_changed_ && !e.config_matches_mode());
    reset(); auto& s=axes[0].encoder_;
    s.mode_=s.config_.mode=E::MODE_SPI_ABS_AMS;
    for (int pin:{0,1,3,4,5,9,11,15,16,17}) { s.config_.abs_spi_cs_gpio_pin=pin; assert(!s.validate_config()); }
    s.config_.abs_spi_cs_gpio_pin=7;
    axes[1].encoder_.config_.mode=E::MODE_SPI_ABS_AMS;
    axes[1].encoder_.config_.abs_spi_cs_gpio_pin=7; assert(!s.validate_config());
    axes[1].encoder_.config_.abs_spi_cs_gpio_pin=8; assert(s.validate_config());
    odrv.config_.error_gpio_pin=7; assert(!s.validate_config());
    odrv.config_.error_gpio_pin=0; assert(s.validate_config());
    s.config_.set_use_index(true); assert(!s.config_.use_index);
    s.mode_=s.config_.mode=E::MODE_SINCOS; s.config_.cpr=6283;
    odrv.config_.gpio_modes[1]=odrv.config_.gpio_modes[2]=ODrive::GPIO_MODE_ANALOG_IN;
    assert(s.validate_config()); odrv.config_.enable_uart_a=true; assert(!s.validate_config());
    odrv.config_.enable_uart_a=false; s.config_.sincos_gpio_pin_sin=3; assert(!s.validate_config());
    reset();
    for (auto& a:axes) { a.encoder_.mode_=a.encoder_.config_.mode=E::MODE_ABZP; a.encoder_.config_.cpr=20480; }
    auto& p0=axes[0].encoder_; auto& p1=axes[1].encoder_;
    assert(p0.validate_config() && p1.validate_config());
    p0.config_.use_index=true;p0.set_idx_subscribe();
    assert((TIM3->DIER & TIM_DIER_CC4IE) && !p0.index_gpio_.subscribed);
    p0.config_.set_use_index(false);assert(!(TIM3->DIER & TIM_DIER_CC4IE));
    p1.config_.use_index=true;p1.set_idx_subscribe();assert(p1.index_gpio_.subscribed);
    p1.config_.pwm_phase_calibrated=true;p1.set_idx_subscribe();assert(!p1.index_gpio_.subscribed);
    p1.config_.use_index=p1.config_.pwm_phase_calibrated=false;
    p1.config_.pwm_gpio_pin=7; assert(!p0.validate_config() && !p1.validate_config()); p1.config_.pwm_gpio_pin=8;
    p1.config_.use_index=true; assert(p0.validate_config()); // TIM2 does not consume EXTI15
    p1.config_.use_index=false;
    p1.mode_=p1.config_.mode=E::MODE_SPI_ABS_AMS;p1.config_.abs_spi_cs_gpio_pin=7;p1.config_.cpr=16384;
    assert(!p0.validate_config() && !p1.validate_config());
    p1.config_.abs_spi_cs_gpio_pin=8; assert(p0.validate_config() && p1.validate_config());
    odrv.config_.enable_uart_a=true;assert(p0.validate_config());odrv.config_.enable_uart_a=false;
    for(int pin:{0,1,2,3,8}) {p0.config_.pwm_gpio_pin=pin;assert(!p0.validate_config());}
    p0.config_.pwm_gpio_pin=7;
    odrv.config_.pwm_mappings[0].endpoint=1;assert(p0.validate_config());odrv.config_.pwm_mappings[0].endpoint=0;
    p0.config_.cpr=16384;assert(!p0.validate_config());p0.config_.cpr=20480;
    // Mechanical-period PWM (counts == cpr) is accepted even when cpr % pole_pairs != 0.
    p0.config_.cpr=65536;p0.config_.pwm_counts_per_period=65536;p0.config_.pwm_direction=-1;
    p0.config_.pwm_duty_min=16.0f/4119.0f;p0.config_.pwm_duty_max=4112.0f/4119.0f;p0.config_.pwm_count_offset=65528.0f;
    assert(p0.validate_config());
    p0.config_.pwm_phase_calibrated=p0.config_.pre_calibrated=true;p0.pwm_capture_active_=true;
    assert(p0.validate_config());
    // 1-LSB (16 counts) dither across the 0/360 deg wrap converges in 16 frames.
    uint32_t mclk=84000;
    for (int i=0;i<16;++i) {
        int hi = (i & 1) ? 83837 : 326; // ~0.99806 and ~0.00388 duty around wrap
        p0.pwm_capture_.edge(true,mclk,0);
        p0.pwm_capture_.edge(false,mclk+hi,0);
        p0.pwm_capture_.edge(true,mclk+84000,0);
        mclk+=84000; tim5.CNT=mclk;
        assert(p0.update_pwm_phase());
    }
    assert(p0.is_ready_ && p0.pwm_phase_initialized_);
    // Reset p0 back to 20480 electrical-period setup for existing assertions below.
    p0.pwm_startup_.reset();p0.is_ready_=p0.pwm_phase_initialized_=false;p0.pwm_have_valid_frame_=p0.pwm_valid_=false;
    p0.pwm_frame_count_=0;p0.pwm_capture_.reset();
    p0.config_.cpr=20480;p0.config_.pwm_counts_per_period=1024;p0.config_.pwm_direction=1;
    p0.config_.pwm_duty_min=0.02f;p0.config_.pwm_duty_max=0.98f;p0.config_.pwm_count_offset=0.0f;
    p0.config_.pwm_phase_calibrated=p0.config_.pre_calibrated=true;p0.pwm_capture_active_=true;
    p1.mode_=p1.config_.mode=E::MODE_ABZP;p1.config_.cpr=20480;p1.pwm_capture_active_=true;
    p1.config_.pwm_phase_calibrated=p1.config_.pre_calibrated=true;
    // 16 coherent frames initialise each axis independently, preserving AB position.
    uint32_t clock=84000;
    auto frame=[&](Encoder& enc, int high, uint16_t count) {
        enc.pwm_capture_.edge(true,clock,count);
        enc.pwm_capture_.edge(false,clock+high,count);
        enc.pwm_capture_.edge(true,clock+84000,count);
        clock+=84000; tim5.CNT=clock;
        assert(enc.update_pwm_phase());
    };
    for (int i=0;i<15;++i) frame(p0,42000,0);
    assert(!p0.is_ready_ && !p1.is_ready_);
    frame(p0,42000,0);assert(p0.is_ready_ && p0.pwm_phase_initialized_ && p0.shadow_count_==0);
    for (int i=0;i<16;++i) frame(p1,21000,0);
    assert(p1.is_ready_ && p1.count_in_cpr_!=p0.count_in_cpr_);
    p0.shadow_count_=123;p0.tim_cnt_sample_=127; frame(p0,42000,123);
    assert(std::get<2>(p0.get_pwm_sample())==123); // ISR sample may be ahead of processed shadow count
    axes[0].motor_.is_armed_=true; tim5.CNT=clock+TIM_APB1_CLOCK_HZ/50+1;
    assert(!p0.update_pwm_phase() && p0.error_==E::ERROR_PWM_SIGNAL_LOST && !p0.is_ready_);
    assert(p1.is_ready_ && p1.error_==0);
    axes[0].motor_.is_armed_=false;p0.error_=0;
    for(int i=0;i<16;++i) frame(p0,42000,123);
    assert(p0.is_ready_);
    p0.set_error(E::ERROR_PWM_CONFIG);assert(!p0.is_ready_ && !p0.pwm_phase_initialized_);
    p0.error_=0;
    for(int i=0;i<16;++i) frame(p0,42000,123);
    assert(p0.is_ready_);
    for(bool armed:{false,true}) {
        axes[0].motor_.is_armed_=armed;
        p0.config_.set_pwm_phase_calibrated(true);
        assert(p0.is_ready_ && p0.pwm_phase_initialized_ && p0.error_==0);
    }
    axes[0].motor_.is_armed_=false;
    p0.config_.set_pwm_gpio_pin(2); assert(p0.mode_changed_ && !p0.pwm_capture_active_ && !p0.config_.pwm_phase_calibrated && p0.error_==0);
    axes[1].motor_.is_armed_=true;
    p1.config_.set_pwm_phase_calibrated(false); assert(p1.config_.pwm_phase_calibrated);
    reset();
    for(auto mode:{E::MODE_SPI_ABS_CUI,E::MODE_SPI_ABS_AMS,E::MODE_SPI_ABS_AEAT,E::MODE_SPI_ABS_RLS,E::MODE_SPI_ABS_MA732})
      for(int cpr:{-1,0,1,4096,8192,16384,65536}) {
        s.mode_=s.config_.mode=mode; s.config_.cpr=cpr;
        bool supported= mode==E::MODE_SPI_ABS_CUI ? (cpr==4096 || cpr==16384) :
                        cpr==(mode==E::MODE_SPI_ABS_AEAT?4096:16384);
        assert(s.validate_config()==supported);
      }
    s.config_.cpr=16384;
    // Exercise production SPI callback, including release on every bad frame.
    auto decode=[&](E::Mode mode, uint16_t word, bool success=true) {
        s.mode_=s.config_.mode=mode; s.mode_changed_=false;
        s.abs_spi_dma_rx_[0]=word; s.abs_spi_pos_updated_=false; s.spi_task_.is_in_use=true;
        s.abs_spi_cb(success); assert(!s.spi_task_.is_in_use); return s.abs_spi_pos_updated_;
    };
    assert(decode(E::MODE_SPI_ABS_AMS,0x8001) && s.pos_abs_==1);
    assert(!decode(E::MODE_SPI_ABS_AMS,0xffff));
    assert(!decode(E::MODE_SPI_ABS_AMS,0x0001));
    assert(decode(E::MODE_SPI_ABS_CUI,0xc000) && s.pos_abs_==0);
    assert(!decode(E::MODE_SPI_ABS_CUI,0xffff));
    for(int cpr:{4096,16384}) for(unsigned pos=0;pos<(unsigned)cpr;++pos) {
        s.config_.cpr=cpr;
        uint16_t word=pos<<(cpr==4096?2:0);
        word |= static_cast<uint16_t>(cui_parity(word))<<14;
        assert(decode(E::MODE_SPI_ABS_CUI,word) && s.pos_abs_==(int)pos);
        assert(!decode(E::MODE_SPI_ABS_CUI,word^0x4000));
    }

    assert(decode(E::MODE_SPI_ABS_RLS,0x1234<<2) && s.pos_abs_==0x1234);
    assert(decode(E::MODE_SPI_ABS_MA732,0x2345<<2) && s.pos_abs_==0x2345);
    for (unsigned pos=0; pos<4096; ++pos) {
        uint16_t frame=(pos<<4)|8; frame|=ams_parity(frame);
        assert(decode(E::MODE_SPI_ABS_AEAT,frame) && s.pos_abs_==(int)pos);
        assert(!decode(E::MODE_SPI_ABS_AEAT,frame^1));
    }
    assert(!decode(E::MODE_SPI_ABS_AEAT,0x0000));
    assert(!decode(E::MODE_SPI_ABS_AEAT,0x000c));
    assert(!decode(E::MODE_SPI_ABS_AEAT,0x000a));
    assert(!decode(E::MODE_SPI_ABS_AMS,0x8001,false));
}
'''
        with tempfile.TemporaryDirectory(prefix='odrive-encoder-modes-') as tmp:
            cpp = Path(tmp) / 'test.cpp'
            cpp.write_text(shim + methods + assertions)
            binary = Path(tmp) / 'test'
            subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', str(ROOT / 'Firmware/MotorControl'), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
