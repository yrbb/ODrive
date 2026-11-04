import os,termios,tty,select,time,json,datetime
from pathlib import Path
out=Path('/Users/yrbb/Work/robot/ODrive/docs/hardware/2026-11-03-hall-timing/reinit-probe.json')
f=os.open('/dev/cu.usbmodem324C346B34351',os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
attrs=termios.tcgetattr(f);tty.setraw(f,termios.TCSANOW)
log=[]
def save():out.write_text(json.dumps(log,indent=2)+'\n')
def r(p):
 os.write(f,('r '+p+'\n').encode());b=b'';deadline=time.monotonic()+2
 while b'\n' not in b:
  if time.monotonic()>deadline:raise TimeoutError(p)
  if select.select([f],[],[],0.1)[0]:b+=os.read(f,4096)
 s=b.decode().strip()
 try:return int(s)
 except ValueError:return float(s)
def w(p,v):
 assert p in ['task_timers_armed','axis0.encoder.config.pre_calibrated','axis1.encoder.config.pre_calibrated']
 assert v in [0,1]
 log.append({'write':p,'value':v,'time':datetime.datetime.now().isoformat()});save()
 os.write(f,('w '+p+' '+str(v)+'\n').encode())
 assert r(p)==v,(p,v)
def snapshot(label):
 d={'label':label,'time':datetime.datetime.now().isoformat()}
 for p in ['error','system_stats.uptime']+[a+'.'+k for a in ['axis0','axis1'] for k in ['error','current_state','motor.is_armed','motor.error','encoder.error','encoder.is_ready','encoder.config.pre_calibrated','encoder.hall_ab_calibrated','encoder.hall_ab_edges','encoder.vel_estimate']]:d[p]=r(p)
 log.append(d);save();print(d,flush=True);return d
def idle():
 for a in ['axis0','axis1']:
  assert r(a+'.current_state')==1 and r(a+'.motor.is_armed')==0
before=snapshot('before')
restore=False
try:
 idle()
 assert all(before[a+'.motor.error']==0 and before[a+'.encoder.error']==0 and before[a+'.encoder.config.pre_calibrated']==1 for a in ['axis0','axis1'])
 # One normal frame, unchanged encoder state, measured by existing firmware timer.
 os.write(f,b'w task_timers_armed 1\n');time.sleep(0.02)
 timing={}
 for prefix,names in [('task_times',['sampling','control_loop_misc','control_loop_checks','dc_calib_wait'])]+[(a+'.task_times',['thermistor_update','encoder_update','sensorless_estimator_update','endstop_update','controller_update','open_loop_controller_update','acim_estimator_update','motor_update','current_controller_update','dc_calib','current_sense','pwm_update']) for a in ['axis0','axis1']]:
  for name in names:
   for field in ['length','start_time','end_time']:timing[prefix+'.'+name+'.'+field]=r(prefix+'.'+name+'.'+field)
 log.append({'steady_frame':timing});save()
 idle();restore=True
 w('axis0.encoder.config.pre_calibrated',0);time.sleep(0.02)
 off=snapshot('M0 pre_calibrated off')
 assert off['axis0.encoder.is_ready']==0,'Tracker did not reset; no further probing'
 idle();w('axis0.encoder.config.pre_calibrated',1);restore=False;time.sleep(0.02)
 snapshot('M0 pre_calibrated restored; no clear_errors')
finally:
 if restore:w('axis0.encoder.config.pre_calibrated',1)
 termios.tcsetattr(f,termios.TCSANOW,attrs);os.close(f);save()
