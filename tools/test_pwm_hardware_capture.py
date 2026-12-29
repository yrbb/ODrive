"""Run the production DMA capture handler with STM32 register side effects."""
import unittest
from test_encoder_modes import method, ROOT
from test_encoder_review_regressions import compile_run


class PwmHardwareCaptureTests(unittest.TestCase):
    def test_v11_migrates_p_pin_and_invalidates_saved_pwm_reference(self):
        source = (ROOT / 'Firmware/MotorControl/main.cpp').read_text()
        start = source.index('    // Migrate the saved P pin')
        migration = source[start:source.index('#else', start)]
        compile_run(r'''
#include <cassert>
#include <cstddef>
using std::size_t;
constexpr size_t AXIS_COUNT=2;
struct Encoder {
    enum {MODE_ABZP=4};
    struct {
        unsigned pwm_gpio_pin=1;
        int mode=MODE_ABZP;
        bool pwm_phase_calibrated=true,use_index=false,pre_calibrated=true;
        int phase_offset=512;
    } config_;
} encoders[AXIS_COUNT];
void migrate(){
'''+migration+r'''
}
int main(){
    auto& a=encoders[0].config_;
    auto& b=encoders[1].config_;
    b.pwm_gpio_pin=2;
    b.mode=3;
    migrate();
    assert(a.pwm_gpio_pin==7 && !a.pwm_phase_calibrated && a.use_index);
    assert(a.pre_calibrated && a.phase_offset==512);
    assert(b.pwm_gpio_pin==8 && b.mode==3 && !b.use_index && b.pre_calibrated);
    a.pwm_phase_calibrated=true;
    a.use_index=false;
    migrate();
    assert(a.pwm_phase_calibrated && !a.use_index);
}
''')

    def test_timestamps_overcapture_and_pairing_races(self):
        source = (ROOT / 'Firmware/MotorControl/encoder.cpp').read_text()
        operation = (method(source, 'static uint32_t pwm_take_dma_flags(unsigned channel)') +
                     '\n' + method(source, 'void Encoder::pwm_edge()'))
        for board_v11 in (0, 1):
            with self.subTest(board_v11=board_v11):
                self.check_capture(operation, board_v11)

    def check_capture(self, operation, board_v11):
        compile_run(f'#define BOARD_V11 {board_v11}\n' + r'''
#include <cassert>
#include <cstdint>
#include <functional>
#include "pwm_phase.hpp"
constexpr uint32_t TIM_SR_CC1IF=2,TIM_SR_CC1OF=512;
uint32_t status=0;
std::function<void()> on_ccr,on_gpio,on_cnt;
void fire(std::function<void()>& hook) {auto copy=hook;hook=nullptr;if(copy)copy();}
struct Ccr {unsigned channel;uint32_t value=0;operator uint32_t() {
    fire(on_ccr); status &= ~(TIM_SR_CC1IF<<channel);return value;
}};
struct Status {operator uint32_t(){return status;} void operator=(uint32_t mask){status &= mask;}};
struct Counter {operator uint32_t(){fire(on_cnt);return 0;}};
struct {Status SR;Ccr CCR1{0},CCR2{1};Counter CNT;} tim;
struct {decltype(tim)* Instance=&tim;} pwm_capture_timer;
struct {uint32_t HISR=0,LISR=0,HIFCR=0,LIFCR=0;} dma;
auto* DMA1=&dma;
#if BOARD_V11
volatile uint32_t pwm_timestamps[2]={};
struct AbTimer {unsigned CNT=0;};
struct AbHandle {AbTimer* Instance;};
#else
volatile uint32_t pwm_counts[2]={};
#endif
struct Gpio {bool level=false;bool read(){fire(on_gpio);return level;}};
struct Encoder {
    enum {ERROR_PWM_CONFIG=4096};
    int pwm_capture_channel_=0, mode_=4,error_=0;struct {int mode=4;}config_;
    bool pwm_capture_active_=true,mode_changed_=false,pwm_discard_pending_=false;
    Gpio pwm_gpio_;pwm_phase::Capture pwm_capture_;
#if BOARD_V11
    AbTimer ab_timer;AbHandle ab_handle{&ab_timer};AbHandle* timer_=&ab_handle;
#endif
    void pwm_edge();void pwm_stop(){pwm_capture_active_=false;}
    void set_error(int e){error_=e;}
};
'''+operation+r'''
int main() {
    Encoder e[2];e[1].pwm_capture_channel_=1;
    auto dma_flags=[](int ch,uint32_t flags) {
#if BOARD_V11
        dma.HISR=flags<<(ch?16:6);
#else
        if(ch)dma.HISR=flags;else dma.LISR=flags<<16;
#endif
    };
    auto edge=[&](int ch,bool high,uint32_t stamp,uint16_t count,bool lost=false){
        status |= TIM_SR_CC1IF<<ch;
        if(lost)status|=TIM_SR_CC1OF<<ch;
#if BOARD_V11
        (ch?tim.CCR2:tim.CCR1).value=17; // Brake counter is not the timestamp.
        pwm_timestamps[ch]=stamp;e[ch].ab_timer.CNT=count;
#else
        (ch?tim.CCR2:tim.CCR1).value=stamp;
        pwm_counts[ch]=count;
#endif
        e[ch].pwm_gpio_.level=high;
        dma_flags(ch,0x20);
        e[ch].pwm_edge();
    };
    // 2 kHz, 2% and 98%; ISR service time never enters the timestamp calculation.
    for(int ch=0;ch<2;++ch){
        edge(ch,true,0xffff0000u,65000);
        edge(ch,false,0xffff0000u+(ch?41160:840),65001);
        edge(ch,true,0xffff0000u+42000,65002);
        auto f=e[ch].pwm_capture_.snapshot();
        assert(f.period==42000 && f.high==(ch?41160u:840u) && f.count==65000);
        assert(pwm_phase::valid_frame(f,84000000));
    }
    // Response later than both edges: current level is low but CCxOF prevents false classification.
    edge(0,false,100000,12,true);
    assert(!pwm_phase::valid_frame(e[0].pwm_capture_.snapshot(),84000000));
    edge(0,true,142000,13);edge(0,false,142840,14);edge(0,true,184000,15);
    assert(pwm_phase::valid_frame(e[0].pwm_capture_.snapshot(),84000000));
    // A new edge while reading CCR or GPIO invalidates the timestamp/count/level tuple.
    on_ccr=[] {status|=TIM_SR_CC1OF;};edge(0,false,184840,16);
    assert(!pwm_phase::valid_frame(e[0].pwm_capture_.snapshot(),84000000));
    on_gpio=[] {status|=TIM_SR_CC1IF;};edge(0,true,226000,17);
    assert(!pwm_phase::valid_frame(e[0].pwm_capture_.snapshot(),84000000));
    on_cnt=[] {status|=TIM_SR_CC1IF;};edge(0,false,226840,18);
    assert(!pwm_phase::valid_frame(e[0].pwm_capture_.snapshot(),84000000));
    // Explicit AB rebasing discards a DMA capture queued in the previous count reference.
    e[0].pwm_discard_pending_=true;edge(0,true,268000,19);
    assert(!e[0].pwm_discard_pending_ && !pwm_phase::valid_frame(e[0].pwm_capture_.snapshot(),84000000));
    edge(0,false,268840,20);edge(0,true,310000,21);
    assert(!pwm_phase::valid_frame(e[0].pwm_capture_.snapshot(),84000000));
    edge(0,false,310840,22);edge(0,true,352000,23);
    assert(pwm_phase::valid_frame(e[0].pwm_capture_.snapshot(),84000000));
    for(unsigned error:{1u,4u,8u}){
        e[0].pwm_capture_active_=true;e[0].error_=0;dma_flags(0,error);e[0].pwm_edge();
        assert(!e[0].pwm_capture_active_ && e[0].error_==4096);
    }
    assert(e[1].pwm_capture_active_ && e[1].error_==0);
#if BOARD_V11
    assert(dma.HIFCR==(0x3d<<6));
    dma_flags(1,4);e[1].pwm_edge();
    assert(!e[1].pwm_capture_active_ && e[1].error_==4096 && dma.HIFCR==(0x3d<<16));
#endif
}
''')

    def test_pending_reboot_does_not_run_idle_control_consumers(self):
        source = (ROOT / 'Firmware/MotorControl/main.cpp').read_text()
        start = source.index('        auto load_axis =')
        end = source.index('        MEASURE_TIME(axis.task_times_.sensorless', start)
        guard = source[start:end]
        compile_run(r'''
#include <cassert>
constexpr unsigned AXIS_COUNT=2;
struct Axis {enum{AXIS_STATE_IDLE=1};int current_state_=1;
 struct{bool is_armed_=false;}motor_;
 struct{bool pending=false;bool config_matches_mode(){return !pending;}}encoder_;
 struct{struct{unsigned load_encoder_axis=0;}config_;}controller_;
}axes[AXIS_COUNT];
unsigned run(){unsigned consumers=0;for(auto& axis:axes){
'''+guard+r'''
 ++consumers;}return consumers;}
int main(){
 axes[1].controller_.config_.load_encoder_axis=1;assert(run()==2);
 axes[0].encoder_.pending=true;assert(run()==1);
 axes[1].controller_.config_.load_encoder_axis=0;assert(run()==0);
 axes[1].motor_.is_armed_=true;assert(run()==1);
 axes[1].motor_.is_armed_=false;axes[1].current_state_=8;assert(run()==1);
 axes[0].encoder_.pending=false;assert(run()==2);
}
''')

    def test_servo_pwm_irq_does_not_consume_dma_capture(self):
        source = (ROOT / 'Firmware/MotorControl/pwm_input.cpp').read_text()
        operation = method(source, 'void PwmInput::on_capture()')
        compile_run(r'''
#include <cassert>
constexpr unsigned TIM_IT_CC1=2,TIM_IT_CC2=4,TIM_IT_CC3=8,TIM_IT_CC4=16;
constexpr unsigned TIM_FLAG_CC1=2,TIM_FLAG_CC2=4,TIM_FLAG_CC3=8,TIM_FLAG_CC4=16;
struct Timer {unsigned DIER=0,SR=0,CCR1=1,CCR2=2,CCR3=3,CCR4=4;};
struct Handle {Timer* Instance;};
#define __HAL_TIM_GET_FLAG(h,f) ((h)->Instance->SR & (f))
#define __HAL_TIM_CLEAR_IT(h,f) ((h)->Instance->SR &= ~(f))
struct PwmInput {Handle* htim_;unsigned seen=0;
 void on_capture(int channel,unsigned){seen|=1u<<channel;}void on_capture();};
'''+operation+r'''
int main(){Timer timer;Handle h{&timer};PwmInput p{&h};
 timer.DIER=TIM_IT_CC3;timer.SR=TIM_FLAG_CC1|TIM_FLAG_CC2|TIM_FLAG_CC3;
 p.on_capture();assert(p.seen==4 && timer.SR==(TIM_FLAG_CC1|TIM_FLAG_CC2));
 timer.DIER=TIM_IT_CC1|TIM_IT_CC2;p.on_capture();assert(p.seen==7 && timer.SR==0);}
''')

    def test_abzp_not_ready_is_rejected_before_arm(self):
        source = (ROOT / 'Firmware/MotorControl/axis.cpp').read_text()
        body = method(source, 'bool Axis::start_closed_loop_control()')
        guard = body[body.index('    if ('):body.index('    bool sensorless_mode')]
        compile_run(r'''
#include <cassert>
struct Encoder {enum{MODE_ABZP=4,MODE_HALL_AB=3,ERROR_NONE=0};int mode_=4,error_=0;
 bool is_ready_=false,pending=false,pwm_phase_initialized_=false;bool config_matches_mode(){return !pending;}
 struct{int direction=1;bool pwm_phase_calibrated=false;}config_;};
struct Motor {enum{MOTOR_TYPE_HIGH_CURRENT=0};struct{int motor_type=0;}config_;};
struct Axis {enum{ERROR_INVALID_STATE=1};int error_=0,axis_num_=0;
 Encoder encoder_;Motor motor_;struct{bool enable_sensorless_mode=false;}config_;
 struct{struct{int load_encoder_axis=0;}config_;}controller_;
 bool allowed();};
bool Axis::allowed(){
'''+guard+r'''
 return true;}
int main(){Axis a;assert(!a.allowed());a.encoder_.is_ready_=true;assert(a.allowed());
 a.encoder_.config_.pwm_phase_calibrated=true;assert(!a.allowed());
 a.encoder_.pwm_phase_initialized_=true;assert(a.allowed());
 a.encoder_.error_=4096;assert(!a.allowed());a.encoder_.error_=0;
 a.encoder_.pending=true;assert(!a.allowed());
 a.encoder_.pending=false;a.encoder_.mode_=0;a.encoder_.is_ready_=false;assert(a.allowed());}
''')


if __name__ == '__main__':
    unittest.main()
