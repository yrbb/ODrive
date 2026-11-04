import sys,time,json,datetime,traceback
from pathlib import Path
import odrive
sys.path.insert(0,'/Users/yrbb/Work/robot/odrivecontrol')
from hall_calibration import HallCalibration
out=Path('/Users/yrbb/Work/robot/ODrive/docs/hardware/2026-11-03-hall-timing/calibration-diagnostic-m1.json')
log=[]
def record(event,**data):
 row={'time':datetime.datetime.now().isoformat(),'event':event,**data}
 log.append(row);out.write_text(json.dumps(log,indent=2,ensure_ascii=False)+'\n');print(row,flush=True)
d=odrive.find_any(serial_number='324C346B3435',timeout=10)
assert d.serial_number==int('324C346B3435',16)
axes=[d.axis0,d.axis1]
def errors():
 return [d.error]+[v for a in axes for v in [a.error,a.motor.error,a.encoder.error,a.controller.error]]
def snapshot():
 return [{'state':a.current_state,'armed':a.motor.is_armed,'ready':a.encoder.is_ready,'hall_calibrated':a.encoder.hall_ab_calibrated,'hall_spread':a.encoder.hall_ab_calib_spread,'encoder_max_cycles':a.task_times.encoder_update.max_length,'current_limit':a.motor.config.current_lim,'calibration_current':a.motor.config.calibration_current,'pre_calibrated':a.encoder.config.pre_calibrated} for a in axes]
assert not any(errors()),errors()
assert all(a.current_state==1 and not a.motor.is_armed for a in axes)
limits=[a.motor.config.current_lim for a in axes]
assert all(a.motor.config.calibration_current<=3.01 and a.motor.config.calibration_current>0 for a in axes)
record('before',axes=snapshot(),errors=errors(),limits=limits)
cal=None
try:
 for i,a in enumerate(axes):
  if i != 1: continue
  a.motor.config.current_lim=min(limits[i],3.0)
  assert a.motor.config.current_lim<=3.01
  cal=HallCalibration(d,axis_name='axis'+str(i))
  cal.start();last=None;last_progress=0
  while cal.active:
   cal.update()
   now=time.monotonic()
   if cal.message!=last or now-last_progress>25:
    record('calibration',axis=i,message=cal.message,state=a.current_state,errors=errors())
    last=cal.message;last_progress=now
   if any(errors()) and cal.active:
    cal.cancel()
    raise RuntimeError('Device errors '+str(errors()))
   time.sleep(.05)
  record('outcome',axis=i,outcome=cal.outcome,message=cal.message,axes=snapshot(),errors=errors(),diagnostic_code=d.test_property,diagnostic=[d.oscilloscope.get_val(j) for j in list(range(12))+list(range(32,58))+list(range(64,90))])
  assert cal.outcome=='success' and not any(errors()),cal.message
  assert a.encoder.is_ready and a.encoder.hall_ab_calibrated and a.motor.is_calibrated
  a.encoder.config.pre_calibrated=True
  a.motor.config.pre_calibrated=True
  assert a.encoder.config.pre_calibrated and a.motor.config.pre_calibrated
finally:
 if cal and cal.active:
  cal.cancel()
  until=time.monotonic()+4
  while cal.active and time.monotonic()<until:cal.update();time.sleep(.05)
 for a in axes:a.requested_state=1
 time.sleep(.1)
 for i,a in enumerate(axes):
  if a.current_state==1 and not a.motor.is_armed:a.motor.config.current_lim=limits[i]
 record('final',axes=snapshot(),errors=errors())
