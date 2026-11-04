exec(open(__file__.replace('ab_probe.py', 'reinit_probe.py')).read().split("before=snapshot('before')")[0].replace('reinit-probe.json','reinit-ab-tests.json'))
def errors():return [r(a+'.motor.error') for a in ['axis0','axis1']]
def clear():
 idle()
 es=errors();assert all(e in [0,33554448,16,33554432] for e in es),es
 for a in ['axis0','axis1']:
  assert r(a+'.encoder.error')==0 and r(a+'.controller.error')==0
 os.write(f,b'sc\n')
 assert errors()==[0,0]
def trial(axis,reset,arm_delay=None):
 idle();clear()
 p=axis+'.encoder.config.pre_calibrated'
 if reset:
  w(p,0);time.sleep(.003)
  assert r(axis+'.encoder.is_ready')==0
 else:assert r(axis+'.encoder.is_ready')==1
 if arm_delay is None:w(p,1)
 else:
  os.write(f,('w '+p+' 1\n').encode())
  if arm_delay>0:time.sleep(arm_delay)
  os.write(f,b'w task_timers_armed 1\n')
 time.sleep(.004)
 e=errors()
 row={'axis':axis,'reset':reset,'arm_delay':arm_delay,'motor_errors':e,'encoder_length':r(axis+'.task_times.encoder_update.length'),'encoder_max':r(axis+'.task_times.encoder_update.max_length'),'ready':r(axis+'.encoder.is_ready'),'time':datetime.datetime.now().isoformat()}
 log.append(row);save();print(row,flush=True)
 return row
try:
 snapshot('before')
 for a in ['axis0','axis1']:
  assert r(a+'.encoder.config.pre_calibrated')==1
 for a in ['axis0','axis1']:
  for i in range(8):trial(a,False)
  for i in range(8):trial(a,True)
 # Try to profile the initializing frame with existing single-frame trigger.
 # Alignment is not guaranteed; retain every sample and accept only a long captured frame.
 for delay in [0,.00002,.00004,.00006,.00008,.0001,.00012,.00015,.0002,.00025]:
  row=trial('axis0',True,delay)
  if row['encoder_length']>4000:
   timing={}
   for pref,names in [('task_times',['sampling','control_loop_misc','control_loop_checks','dc_calib_wait'])]+[(a+'.task_times',['encoder_update','current_sense','pwm_update','current_controller_update']) for a in ['axis0','axis1']]:
    for n in names:
     for fld in ['length','start_time','end_time']:timing[pref+'.'+n+'.'+fld]=r(pref+'.'+n+'.'+fld)
   log.append({'initializing_frame':timing});save();break
 snapshot('after; last fault retained')
finally:
 for a in ['axis0','axis1']:
  if r(a+'.encoder.config.pre_calibrated')!=1:w(a+'.encoder.config.pre_calibrated',1)
 termios.tcsetattr(f,termios.TCSANOW,attrs);os.close(f);save()
