import time,json,datetime,math
from pathlib import Path
import odrive
from fibre.libfibre import ObjectLostError
out=Path('/Users/yrbb/Work/robot/ODrive/docs/hardware/2026-11-03-hall-timing/motion-fixed-1turn.json')
log=[]
def record(event,**kw):
 row={'time':datetime.datetime.now().isoformat(),'event':event,**kw};log.append(row)
 out.write_text(json.dumps(log,indent=2,ensure_ascii=False)+'\n');print(row,flush=True)
d=odrive.find_any(serial_number='324C346B3435',timeout=10)
axes=[d.axis0,d.axis1]
def errors():return [d.error]+[v for a in axes for v in [a.error,a.motor.error,a.encoder.error,a.controller.error]]
def idle():assert all(a.current_state==1 and not a.motor.is_armed for a in axes)
idle();assert not any(errors()),errors()
assert all(a.encoder.is_ready and a.encoder.hall_ab_calibrated and a.encoder.config.pre_calibrated and a.motor.config.pre_calibrated for a in axes)
record('before_save',errors=errors(),current_limits=[a.motor.config.current_lim for a in axes],watchdogs=[a.config.enable_watchdog for a in axes])
try:d.save_configuration()
except ObjectLostError:pass
# Save intentionally reboots this firmware. Wait for replacement USB object.
time.sleep(2)
d=odrive.find_any(serial_number='324C346B3435',timeout=10);axes=[d.axis0,d.axis1]
boot_deadline=time.monotonic()+10
while not all(a.current_state==1 and not a.motor.is_armed for a in axes):
 assert time.monotonic()<boot_deadline,'Boot timeout'
 time.sleep(.1)
idle();assert not any(errors()),errors()
assert d.user_config_loaded>0 and all(a.encoder.is_ready for a in axes)
record('saved_reboot',errors=errors(),uptime=d.system_stats.uptime,ready=[a.encoder.is_ready for a in axes])
backup=[]
for a in axes:
 backup.append({'current_lim':a.motor.config.current_lim,'control_mode':a.controller.config.control_mode,'input_mode':a.controller.config.input_mode,'vel_limit':a.controller.config.vel_limit,'input_vel':a.controller.input_vel,'input_pos':a.controller.input_pos,'input_torque':a.controller.input_torque,'enable_watchdog':a.config.enable_watchdog,'watchdog_timeout':a.config.watchdog_timeout})
record('temporary_settings_backup',axes=backup)
try:
 for a,b in zip(axes,backup):
  a.motor.config.current_lim=min(b['current_lim'],3.)
  a.controller.config.control_mode=2
  a.controller.config.input_mode=1
  a.controller.config.vel_limit=min(b['vel_limit'],2.)
  assert a.controller.config.vel_limit>=1.2
  a.controller.input_vel=0.;a.controller.input_torque=0.
  a.config.watchdog_timeout=2.;a.watchdog_feed();a.config.enable_watchdog=True
 for group in [[0],[1],[0,1]]:
  idle();assert not any(errors())
  for i in group:axes[i].watchdog_feed();axes[i].requested_state=8
  started=time.monotonic()
  while time.monotonic()-started<.4:
   for a in axes:a.watchdog_feed()
   assert not any(errors()),errors()
   time.sleep(.05)
  assert all(axes[i].current_state==8 and axes[i].motor.is_armed for i in group)
  for speed in [1.,0.,-1.,0.]:
   for i in group:axes[i].controller.input_vel=speed
   duration=5. if speed else 1.0;start=time.monotonic();samples=[]
   while time.monotonic()-start<duration:
    for a in axes:a.watchdog_feed()
    e=errors();assert not any(e),e
    row=[{'axis':i,'vel':axes[i].encoder.vel_estimate,'pos':axes[i].encoder.pos_estimate,'iq':axes[i].motor.current_control.Iq_measured,'iq_setpoint':axes[i].motor.current_control.Iq_setpoint,'vel_setpoint':axes[i].controller.vel_setpoint,'ready':axes[i].encoder.is_ready,'locked':axes[i].encoder.hall_ab_phase_locked} for i in group]
    assert all(abs(s['vel'])<2.5 and s['ready'] for s in row),row
    samples.append({'elapsed':time.monotonic()-start,'axes':row})
    time.sleep(.05)
   record('motion',group=group,target_turns_per_second=speed,samples=samples,errors=errors())
   if speed:
    for j,i in enumerate(group):
     measured=sum(s['axes'][j]['vel'] for s in samples[-8:])/min(8,len(samples))
     assert measured*speed>0 and abs(measured-speed)<.25,(i,speed,measured)
  for i in group:axes[i].requested_state=1
  time.sleep(.1);idle()
 record('passed',errors=errors(),encoder_max_cycles=[a.task_times.encoder_update.max_length for a in axes])
finally:
 for a in axes:
  try:a.controller.input_vel=0.;a.requested_state=1
  except Exception as exc:record('stop_error',error=str(exc))
 time.sleep(.2)
 for a,b in zip(axes,backup):
  if a.current_state!=1 or a.motor.is_armed:raise RuntimeError('Could not confirm IDLE; watchdog left enabled')
  a.config.enable_watchdog=False
  a.motor.config.current_lim=b['current_lim']
  for p in ['control_mode','input_mode','vel_limit']:setattr(a.controller.config,p,b[p])
  for p in ['input_vel','input_pos','input_torque']:setattr(a.controller,p,b[p])
  a.config.watchdog_timeout=b['watchdog_timeout']
  if b['enable_watchdog']:a.watchdog_feed();a.config.enable_watchdog=True
 record('final',errors=errors(),states=[a.current_state for a in axes],armed=[a.motor.is_armed for a in axes],current_limits=[a.motor.config.current_lim for a in axes])
