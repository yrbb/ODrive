"""Regression checks for the four reproduced review findings; no board access."""
from pathlib import Path
import subprocess
import tempfile
import unittest
from test_encoder_modes import method

ROOT = Path(__file__).resolve().parents[1]
ENCODER = (ROOT / 'Firmware/MotorControl/encoder.cpp').read_text()


def compile_run(source, headers=None):
    with tempfile.TemporaryDirectory(prefix='odrive-review-regression-') as directory:
        directory = Path(directory)
        for name, content in (headers or {}).items():
            (directory / name).write_text(content)
        cpp = directory / 'test.cpp'
        cpp.write_text(source)
        binary = directory / 'test'
        subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                        '-I', str(directory), '-I', str(ROOT / 'Firmware/MotorControl'),
                        str(cpp), '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


class ReviewRegressions(unittest.TestCase):
    def test_index_event_does_not_interrupt_counter_publication(self):
        operations = '\n'.join(method(ENCODER, name) for name in (
            'void Encoder::enc_index_cb()', 'void Encoder::apply_index_event()',
            'void Encoder::set_linear_count(', 'void Encoder::reset_count_state(', 'void Encoder::set_circular_count('))
        # Use the actual update() publication sequence and interrupt between its writes.
        update = method(ENCODER, 'bool Encoder::update()')
        self.assertLess(update.index('apply_index_event();'), update.index('int32_t delta_enc ='))
        begin = update.index('    shadow_count_ += delta_enc;')
        end = update.index('\n    if (mode_ == MODE_ABZP && !update_pwm_phase())', begin)
        publication = update[begin:end].replace('    shadow_count_ += delta_enc;',
            '    shadow_count_ += delta_enc;\n    timer_->Instance->CNT = 115; enc_index_cb();')
        shim = r'''
#include <cassert>
#include <cstdint>
#include "hall_ab.hpp"
#include "pwm_phase.hpp"
#define CRITICAL_SECTION() if (true)
uint32_t cpu_enter_critical(){return 0;}
void cpu_exit_critical(uint32_t){}
void enc_index_cb_wrapper(void*){}
int mod(int x,int p){return (x%p+p)%p;}
struct Axis {struct {struct {struct {bool pre_calibrated=false;} anticogging;}config_;
 bool anticogging_valid_=false;}controller_;};
struct Registers {uint16_t CNT=0;};
struct Timer {Registers* Instance;};
struct Gpio {void unsubscribe(void(*)(void*),void*){}};
struct Encoder {
 enum {MODE_INCREMENTAL=0,MODE_HALL_AB=3,MODE_ABZP=4};
 int mode_=0; bool index_pending_=false,index_found_=false,is_ready_=false;
 uint16_t index_count_=0; int32_t index_capture_ab_=0; Timer* timer_; Axis* axis_; Gpio index_gpio_;
 int32_t shadow_count_=0,count_in_cpr_=0; int16_t tim_cnt_sample_=0;
 float pos_estimate_counts_=0,pos_cpr_counts_=0;
 struct {bool use_index=true,use_index_offset=true,pre_calibrated=true;
 float index_offset=0;int cpr=10000,phase_offset=0;}config_;
 pwm_phase::Capture pwm_capture_;pwm_phase::Startup pwm_startup_;
 uint32_t pwm_frame_count_=0;
 bool pwm_have_valid_frame_=false,pwm_valid_=false,pwm_phase_initialized_=false,pwm_discard_pending_=false;
 bool config_matches_mode(){return true;}
 void enc_index_cb();void apply_index_event();void set_linear_count(int32_t);void reset_count_state(int32_t);
 void stop_idx_capture(){index_gpio_.unsubscribe(enc_index_cb_wrapper,this);}
 void set_circular_count(int32_t,bool); bool interrupted_update();
};
'''
        check = r'''
int main(){
 for(int mode:{Encoder::MODE_INCREMENTAL,Encoder::MODE_ABZP}){
  Registers regs;Timer tim{&regs};Axis axis;Encoder e;e.timer_=&tim;e.axis_=&axis;e.mode_=mode;
  e.shadow_count_=e.count_in_cpr_=100;e.tim_cnt_sample_=110;
  assert(e.interrupted_update());
  assert(e.shadow_count_==110 && e.count_in_cpr_==110 && e.index_pending_ && !e.index_found_);
  regs.CNT=120;e.tim_cnt_sample_=120;e.apply_index_event();
  assert(e.index_found_ && e.is_ready_ && !e.index_pending_);
  assert(e.shadow_count_==5 && e.count_in_cpr_==5 && regs.CNT==5 && e.tim_cnt_sample_==5);
  // Z arrived after this frame's sample: preserve the sample's past timestamp.
  e.tim_cnt_sample_=100;regs.CNT=105;e.enc_index_cb();regs.CNT=108;e.apply_index_event();
  assert(e.shadow_count_==-5 && e.count_in_cpr_==9995 && regs.CNT==3);
  assert(hall_ab::delta16(regs.CNT,static_cast<uint16_t>(e.shadow_count_))==8);
  // Signed motion and hardware counter rollover, with a nonzero linear origin.
  e.config_.index_offset=.1f;regs.CNT=65534;e.enc_index_cb();
  e.tim_cnt_sample_=3;regs.CNT=6;e.apply_index_event();
  assert(e.shadow_count_==1005 && e.count_in_cpr_==5 && regs.CNT==1008);
  regs.CNT=4;e.enc_index_cb();e.tim_cnt_sample_=-2;regs.CNT=65532;e.apply_index_event();
  assert(e.shadow_count_==994 && e.count_in_cpr_==9994 && regs.CNT==992);
  // Without linear rebasing only the circular reference changes.
  e.config_.use_index_offset=false;e.shadow_count_=100;e.pos_estimate_counts_=100;
  regs.CNT=104;e.enc_index_cb();regs.CNT=110;e.tim_cnt_sample_=108;e.apply_index_event();
  int delta=hall_ab::delta16(static_cast<uint16_t>(e.tim_cnt_sample_),static_cast<uint16_t>(e.shadow_count_));
  e.shadow_count_+=delta;e.count_in_cpr_=mod(e.count_in_cpr_+delta,e.config_.cpr);
  assert(e.shadow_count_==108 && e.pos_estimate_counts_==100 && regs.CNT==110 && e.count_in_cpr_==4);
  e.config_.pre_calibrated=false;regs.CNT=110;e.enc_index_cb();e.apply_index_event();assert(!e.is_ready_);
  // An explicit count reset invalidates a pending edge in the old counting session.
  e.enc_index_cb();e.set_linear_count(123);assert(!e.index_pending_);
  e.enc_index_cb();e.config_.use_index=false;e.apply_index_event();assert(e.shadow_count_==123);
 }
}
'''
        compile_run(shim + operations + '\nbool Encoder::interrupted_update(){int delta_enc=10;bool hall_ab_config_valid=true;\n' + publication + '\nreturn true;}\n' + check)

    def test_cancelled_or_faulted_offset_scan_cannot_publish(self):
        # Compile the whole production calibration method, with deterministic scan motion.
        operation = method(ENCODER, 'bool Encoder::run_offset_calibration()')
        shim = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <optional>
#include <limits>
#include <initializer_list>
#define CRITICAL_SECTION() if(true)
struct Scalar {float value=0;Scalar& operator=(float v){value=v;return *this;}
 std::optional<float> any(){return value;}};
struct Vector {Vector& operator=(std::initializer_list<float>){return *this;}};
struct Source {template<class T>void connect_to(T*){}};
struct Motor {
 enum {MOTOR_TYPE_HIGH_CURRENT=0,MOTOR_TYPE_GIMBAL=1};
 struct {float calibration_current=1;int motor_type=0,pole_pairs=1;}config_;
 struct {bool enable_current_control_src_=false;Source Idq_setpoint_src_,Vdq_setpoint_src_,phase_src_,phase_vel_src_;}current_control_;
 Source phase_vel_src_;bool is_armed_=false;
 bool arm(void*){is_armed_=true;return true;}void disarm(){is_armed_=false;}
};
struct Axis {
 enum{AXIS_STATE_UNDEFINED=0,AXIS_STATE_IDLE=1};int requested_state_=0;
 Motor motor_;bool healthy=true;bool check_for_errors(){return healthy;}void wait_for_control_iteration(){}
 struct{Vector Idq_setpoint_,Vdq_setpoint_;Scalar phase_,phase_vel_,total_distance_;
 float max_current_ramp_=0,max_voltage_ramp_=0,max_phase_vel_ramp_=0,target_current_=0,target_voltage_=0,target_vel_=0,initial_phase_=0;}open_loop_controller_;
 struct{Source rotor_phase_src_,rotor_phase_vel_src_;}acim_estimator_;
};
struct ODrive {enum{ERROR_NONE=0};int error_=0;}odrv;
struct Encoder {
 enum{MODE_INCREMENTAL=0,MODE_HALL=1,MODE_HALL_AB=3,MODE_ABZP=4,ERROR_NONE=0,
 ERROR_UNSUPPORTED_ENCODER_MODE=1,ERROR_CPR_POLEPAIRS_MISMATCH=2,ERROR_INDEX_NOT_FOUND_YET=3,
 ERROR_HALL_NOT_CALIBRATED_YET=4,ERROR_NO_RESPONSE=5};
 struct {int mode=0,cpr=100,direction=0,phase_offset=777;
 float phase_offset_float=.25f,calib_scan_distance=4*M_PI,calib_scan_omega=4*M_PI,calib_range=.02f;
 bool pre_calibrated=true,pwm_phase_calibrated=true,hall_polarity_calibrated=true,use_index=false;
 struct{bool calibrated=true;}hall_ab_calibration;}config_;
 int mode_=0,error_=0,shadow_count_=0,count_in_cpr_=0;float calib_scan_response_=0;
 bool is_ready_=true,index_found_=false,hall_ab_offset_valid_=false;
 struct{}hall_ab_tracker_;Axis* axis_;
 bool config_matches_mode(){return true;}bool validate_config(){return true;}
 void set_error(int v){error_=v;is_ready_=false;}
 void set_linear_count(int v){shadow_count_=v;}
 bool run_offset_calibration();
};
float wrap_pm_pi(float v){return v;}
Encoder* active=nullptr;
int failure=0;
void osDelay(int){
 auto& e=*active;auto& a=*e.axis_;auto& ol=a.open_loop_controller_;
 if(ol.target_vel_>0){e.shadow_count_=200;ol.total_distance_=e.config_.calib_scan_distance;}
 if(ol.target_vel_<0){
  if(failure==1)a.requested_state_=Axis::AXIS_STATE_IDLE;
  else if(failure==2)a.motor_.disarm();
  else if(failure==3){a.healthy=false;ol.total_distance_=0;}
  else if(failure==4){odrv.error_=1;ol.total_distance_=0;}
  else {e.shadow_count_=0;ol.total_distance_=0;}
 }
}
'''
        checks = r'''
int main(){
 for(int mode:{0,1,2,3,4,256,257,258,259,260}) for(int fault=0;fault<=4;++fault){
  Axis a;Encoder e;e.axis_=&a;e.mode_=e.config_.mode=mode;active=&e;failure=fault;odrv.error_=0;
  bool result=e.run_offset_calibration();
  assert(!a.motor_.is_armed_ && !e.config_.pre_calibrated);
  if(fault){assert(!result && !e.is_ready_ && e.config_.phase_offset==777 && e.config_.phase_offset_float==.25f);}
  else{assert(result && e.is_ready_ && e.config_.phase_offset!=777);}
  if(mode==4)assert(!e.config_.pwm_phase_calibrated);
 }
}
'''
        compile_run(shim + operation + checks)

    def test_error_gpio_does_not_write_encoder_pins(self):
        operation = method((ROOT/'Firmware/MotorControl/main.cpp').read_text(), 'void ODrive::update_error_gpio()')
        shim = r'''
#include <cassert>
#include <array>
constexpr unsigned GPIO_COUNT=17;
int port=0;int writes=0;bool level=false;
struct Gpio {int* port_=nullptr;unsigned pin_mask_=0;operator bool()const{return port_ && pin_mask_;}
 void write(bool v){++writes;level=v;}};
Gpio get_gpio(unsigned i){return i>0 && i<GPIO_COUNT?Gpio{&port,1u<<i}:Gpio{};}
struct Encoder {Gpio abs_spi_cs_gpio_,pwm_gpio_;};
struct Axis {Encoder encoder_;};std::array<Axis,2> axes;
struct ODrive {
 enum {GPIO_MODE_DIGITAL=0,GPIO_MODE_STATUS=1};
 struct{unsigned error_gpio_pin=0;int gpio_modes[GPIO_COUNT]={};}config_;
 bool misconfigured_=false,error=false;bool any_error(){return error;}
 void update_error_gpio();
};
'''
        checks = r'''
int main(){
 ODrive d;
 for(unsigned p:{0u,17u,100u}){d.config_.error_gpio_pin=p;d.update_error_gpio();assert(!writes);}
 d.config_.error_gpio_pin=7;d.config_.gpio_modes[7]=ODrive::GPIO_MODE_STATUS;
 axes[0].encoder_.abs_spi_cs_gpio_=get_gpio(7);
 d.update_error_gpio();assert(d.misconfigured_ && !writes);
 axes[0].encoder_.abs_spi_cs_gpio_={};axes[1].encoder_.pwm_gpio_=get_gpio(7);
 d.update_error_gpio();assert(!writes);
 axes[1].encoder_.pwm_gpio_={};d.config_.gpio_modes[7]=ODrive::GPIO_MODE_DIGITAL;
 d.update_error_gpio();assert(!writes);
 d.config_.gpio_modes[7]=ODrive::GPIO_MODE_STATUS;d.error=true;
 d.update_error_gpio();assert(writes==1 && level);
 d.error=false;d.update_error_gpio();assert(writes==2 && !level);
}
'''
        compile_run(shim + operation + checks)

    def test_duration_survives_frame_and_cycle_counter_wrap(self):
        board = '''#include <algorithm>
constexpr int TIM_1_8_CLOCK_HZ=168000000,TIM_APB1_CLOCK_HZ=84000000;
struct Timer {unsigned CNT=0;};extern Timer timer;
struct Cycles {unsigned CYCCNT=0;};extern Cycles cycles;
#define TIM13 (&timer)
#define DWT (&cycles)
'''
        compile_run(r'''
#include "task_timer.hpp"
#include <cassert>
Timer timer;Cycles cycles;bool TaskTimer::enabled=true;
int main(){
 TaskTimer t;timer.CNT=10475;cycles.CYCCNT=1000;
 {TaskTimerContext context(t);timer.CNT=25;cycles.CYCCNT+=100;}
 assert(t.start_time_==20950 && t.end_time_==50 && t.length_==100 && t.max_length_==100);
 cycles.CYCCNT=0xfffffff0u;
 {TaskTimerContext context(t);cycles.CYCCNT=48;}
 assert(t.length_==64 && t.max_length_==100);
 // A real overrun must not be reduced modulo the 21000-cycle control frame.
 {TaskTimerContext context(t);cycles.CYCCNT+=42017;}
 assert(t.length_==42017 && t.max_length_==42017);
 TaskTimer::enabled=false;
 {TaskTimerContext context(t);cycles.CYCCNT+=50000;}
 assert(t.length_==42017 && t.max_length_==50000);
}
''', {'board.h': board})


if __name__ == '__main__':
    unittest.main()
