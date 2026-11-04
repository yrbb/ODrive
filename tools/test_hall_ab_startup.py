"""Hall+AB startup regression: geometry work must stay outside the control IRQ."""
from pathlib import Path
import unittest
from test_encoder_modes import method
from test_encoder_review_regressions import compile_run

ROOT = Path(__file__).resolve().parents[1]
HEADER = (ROOT / 'Firmware/MotorControl/hall_ab.hpp').read_text()
ENCODER = (ROOT / 'Firmware/MotorControl/encoder.cpp').read_text()


class HallStartupTests(unittest.TestCase):
    def test_boot_publication_and_reacquisition_have_bounded_irq_work(self):
        header = HEADER.replace('inline float wrap(float x) {',
            'inline float wrap(float x) { if (in_control) ++wrap_calls;')
        for signature in ['float width(int state) const {', 'float center(int state) const {',
                          'bool valid() const {']:
            header = header.replace(signature, signature + ' assert(!in_control);')
        compile_run(r'''
#include <cassert>
bool in_control=false;
unsigned wrap_calls=0;
#include "hall_ab.hpp"
int main() {
 for (int hd : {-1, 1}) {
  hall_ab::Calibration c;
  c.calibrated=true;c.cpr=16384;c.pole_pairs=20;c.ab_direction=c.hall_direction=hd;
  for (int i=0;i<6;++i) c.forward[i]=c.reverse[i]=hall_ab::wrap(hd*i*hall_ab::tau/6);
  hall_ab::Tracker trackers[2];
  for(auto& t:trackers) assert(t.prepare(c));
  // Boot, clearing a failed tracker, and toggling pre_calibrated share reset/startup.
  for(int sector=0;sector<6;++sector) {
   in_control=true;
   for(auto& t:trackers) t.reset();
   in_control=false;
   for(int frame=0;frame<3;++frame) for(auto& t:trackers) {
    wrap_calls=0;in_control=true;
    bool ok=t.update(c,sector,0,.000125f,.9f,1);
    in_control=false;
    assert(ok && wrap_calls<=8);
    assert(t.ready==(frame==2));
   }
   for(auto& t:trackers) assert(t.phase==c.center(sector));
  }
  // Calibration thread prepares a replacement before publishing it to the IRQ.
  for(auto& x:c.forward)x=hall_ab::wrap(x+.2f);
  for(auto& x:c.reverse)x=hall_ab::wrap(x+.2f);
  hall_ab::Tracker replacement;assert(replacement.prepare(c));
  trackers[0]=replacement;
  for(int frame=0;frame<3;++frame) {
   wrap_calls=0;in_control=true;
   assert(trackers[0].update(c,0,0,.000125f,.9f,1,.4f));
   in_control=false;assert(wrap_calls<=8);
  }
  assert(trackers[0].ready && trackers[0].phase==hall_ab::wrap(.4f));
 }
}
''', {'hall_ab.hpp': header})

    def test_calibration_publishes_a_prepared_tracker_outside_critical_section(self):
        header = HEADER.replace('bool prepare(const Calibration& cal) {',
            'bool prepare(const Calibration& cal) { assert(!in_critical);')
        calibration = method(ENCODER, 'bool Encoder::run_hall_ab_calibration()')
        compile_run(r'''
#include <cassert>
#include <cmath>
bool in_critical=false;
#include "hall_ab.hpp"
#define CRITICAL_SECTION() for(bool once=(in_critical=true);once;once=false,in_critical=false)
struct Motor {enum {MOTOR_TYPE_HIGH_CURRENT=0};struct {int pole_pairs=20,motor_type=0;float calibration_current=3;}config_;};
struct Axis {
 enum {AXIS_STATE_UNDEFINED=0};int requested_state_=0;bool healthy=true;Motor motor_;
 struct LockinConfig_t {float current=0,ramp_distance=0,accel=20,vel=0,finish_distance=0,ramp_time=.4f;
 bool finish_on_distance=false,finish_on_vel=false,finish_on_enc_idx=false;};
 struct {LockinConfig_t calibration_lockin;}config_;
 bool check_for_errors(){return healthy;}
 template<class F> bool run_lockin_spin(LockinConfig_t, bool, F);
};
struct ODrive {enum {ERROR_NONE=0};int error_=0;}odrv;
struct Encoder {
 enum {MODE_HALL_AB=3,ERROR_NONE=0,ERROR_HALL_AB_CALIBRATION_FAILED=1};
 int mode_=3,error_=0,hall_ab_calibration_direction_=0;
 bool hall_ab_offset_valid_=true,hall_ab_calibrating_=false,hall_ab_collecting_=false,is_ready_=true;
 struct {int cpr=16384,direction=1;unsigned char hall_polarity=0;
 bool hall_polarity_calibrated=true,pre_calibrated=false;
 float hall_ab_calib_max_error=.2f,calib_range=.02f,calib_scan_omega=12.566f;
 hall_ab::Calibration hall_ab_calibration;}config_;
 Axis* axis_;hall_ab::Tracker hall_ab_tracker_;hall_ab::Collector hall_ab_collector_;
 bool config_matches_mode(){return true;}
 void set_error(int e){error_=e;is_ready_=false;}
 bool run_hall_ab_calibration();
};
Encoder* active;
template<class F>bool Axis::run_lockin_spin(LockinConfig_t l, bool, F cb){
 assert(!in_critical);cb(true);
 auto& e=*active;
 int sign=l.vel>0?1:-1;
 float k=hall_ab::tau*20/16384;
 int previous=0;
 for(int i=0;i<40000;++i){
  float p=sign*i*.01f;
  float positive=p-hall_ab::tau*std::floor(p/hall_ab::tau);
  int hall=std::min(5,int(positive*6/hall_ab::tau));
  int count=int(p/k);
  e.hall_ab_collector_.sample(hall,hall_ab::wrap(p),count-previous,sign,.01f/k);
  previous=count;
 }
 return true;
}
''' + calibration + r'''
int main(){
 for(bool healthy:{true,false}){
  Axis a;a.healthy=healthy;Encoder e;e.axis_=&a;active=&e;
  assert(e.run_hall_ab_calibration()==healthy);
  assert(!in_critical && !e.hall_ab_calibrating_ && !e.hall_ab_collecting_);
  assert(e.config_.hall_ab_calibration.calibrated==healthy);
  if(healthy){
   for(int i=0;i<3;++i)assert(e.hall_ab_tracker_.update(e.config_.hall_ab_calibration,0,0,.000125f,.9f,1));
   assert(e.hall_ab_tracker_.ready);
  }else assert(e.error_ && !e.is_ready_);
 }
}
''', {'hall_ab.hpp': header})


if __name__ == '__main__':
    unittest.main()
