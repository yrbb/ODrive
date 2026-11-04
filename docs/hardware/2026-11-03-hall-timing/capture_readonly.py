import os,termios,tty,select,time,json,datetime
from pathlib import Path
out=Path('/Users/yrbb/Work/robot/ODrive/docs/hardware/2026-11-03-hall-timing/scene.json')
data={'captured_at':datetime.datetime.now().isoformat(),'access':'read-only USB CDC ASCII r commands','values':{},'raw':{},'unavailable':{}}
f=os.open('/dev/cu.usbmodem324C346B34351',os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
attrs=termios.tcgetattr(f)
tty.setraw(f,termios.TCSANOW)
def save():out.write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n')
def read(path):
 os.write(f,('r '+path+'\n').encode())
 buf=b''
 deadline=time.monotonic()+2
 while b'\n' not in buf:
  if time.monotonic()>deadline:raise TimeoutError(path)
  if select.select([f],[],[],0.1)[0]:buf+=os.read(f,4096)
 raw=buf.decode().strip()
 data['raw'][path]=raw
 if raw in ['invalid property','not implemented']:data['unavailable'][path]=raw
 else:
  if raw.lower() in ['true','false']:v=raw.lower()=='true'
  else:
   try:v=int(raw)
   except ValueError:
    try:v=float(raw)
    except ValueError:v=raw
  data['values'][path]=v
 save()
for path in ['serial_number','hw_version_major','hw_version_minor','hw_version_variant','fw_version_major','fw_version_minor','fw_version_revision','fw_version_unreleased','error','vbus_voltage','ibus','user_config_loaded','system_stats.uptime','n_evt_sampling','n_evt_control_loop','task_timers_armed']:
 read(path)
for name in ['axis0','axis1']:
 for suffix in ['error','current_state','requested_state','motor.error','motor.is_armed','motor.is_calibrated','encoder.error','encoder.is_ready','encoder.reboot_required','encoder.config.mode','controller.error','sensorless_estimator.error']:
  read(name+'.'+suffix)
print('Errors', {p:hex(v) for p,v in data['values'].items() if p=='error' or p.endswith('.error')},flush=True)
for prefix,names in [('task_times',['sampling','control_loop_misc','control_loop_checks','dc_calib_wait'])]+[(a+'.task_times',['thermistor_update','encoder_update','sensorless_estimator_update','endstop_update','can_heartbeat','controller_update','open_loop_controller_update','acim_estimator_update','motor_update','current_controller_update','dc_calib','current_sense','pwm_update']) for a in ['axis0','axis1']]:
 for name in names:
  for field in ['max_length','length','start_time','end_time']:read(prefix+'.'+name+'.'+field)
for field in ['min_heap_space','max_stack_usage_axis','max_stack_usage_usb','max_stack_usage_uart','max_stack_usage_can','max_stack_usage_startup','max_stack_usage_analog','stack_size_axis','stack_size_usb','stack_size_uart','stack_size_startup','stack_size_can','stack_size_analog']:
 read('system_stats.'+field)
for field in ['enable_uart_a','enable_uart_b','enable_i2c_a','enable_can_a','enable_brake_resistor','brake_resistance','max_regen_current','dc_max_positive_current','dc_max_negative_current']:
 read('config.'+field)
for name in ['axis0','axis1']:
 for suffix in ['encoder.config.cpr','encoder.config.direction','encoder.config.phase_offset','encoder.config.phase_offset_float','encoder.config.pre_calibrated','encoder.config.hall_polarity_calibrated','encoder.config.hall_polarity','encoder.config.calib_scan_omega','encoder.config.calib_scan_distance','encoder.config.calib_range','encoder.config.hall_ab_calib_max_error','encoder.config.hall_ab_max_error','encoder.config.hall_ab_correction_rate','encoder.hall_ab_uses_dedicated_hall','encoder.hall_ab_calibrated','encoder.hall_ab_phase_locked','encoder.hall_ab_edges','encoder.hall_ab_phase_error','encoder.hall_ab_calib_spread','encoder.hall_state','encoder.shadow_count','encoder.pos_estimate','encoder.vel_estimate','encoder.config.pwm_gpio_pin','encoder.config.pwm_phase_calibrated','encoder.pwm_valid','encoder.pwm_invalid_frames','encoder.spi_error_rate','motor.config.pole_pairs','motor.config.motor_type','motor.config.current_lim','motor.config.calibration_current','motor.config.phase_resistance','motor.config.phase_inductance','motor.n_evt_current_measurement','motor.n_evt_pwm_update','config.enable_watchdog','config.watchdog_timeout','config.calibration_lockin.current','config.calibration_lockin.ramp_time','config.calibration_lockin.accel','config.calibration_lockin.vel','controller.config.load_encoder_axis']:
  read(name+'.'+suffix)

for p in ['n_evt_sampling','n_evt_control_loop','system_stats.uptime']:
 data.setdefault('begin',{})[p]=data['values'].get(p)
 read(p)
termios.tcsetattr(f,termios.TCSANOW,attrs);os.close(f)
data['finished_at']=datetime.datetime.now().isoformat()
save()
print('Saved',out,'fields',len(data['values']),'unavailable',len(data['unavailable']))
