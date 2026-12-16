from pathlib import Path
import json, shutil, xml.etree.ElementTree as E
p=Path(__file__).resolve().parent;root=Path('/home/allin/Projects/offroad_rl');v=json.loads((root/'configs/vehicle_utv_test.json').read_text());scale=v['test_torque_scale_vs_original']
w=p/'basic_workspace'
for f in ['src/vehicle_validation/test_vehicle.py','configs/vehicle.json','models/four_wheel/model.sdf','models/four_wheel/model.config','models/four_wheel/FourWheelSystem.cc','build/libFourWheelSystem.so','scenes/flat/flat.sdf','scenes/slope/slope.sdf']:
 dst=w/f;dst.parent.mkdir(parents=True,exist_ok=True)
 src=root/f
 if f=='configs/vehicle.json':src=root/'configs/vehicle_utv_test.json'
 if f=='models/four_wheel/model.sdf':src=root/'models/four_wheel_utv_test/model.sdf'
 shutil.copy2(src,dst)
t=E.parse(w/'models/four_wheel/model.sdf');t.find('model').set('name','four_wheel');t.write(w/'models/four_wheel/model.sdf')
f=w/'src/vehicle_validation/test_vehicle.py';s=f.read_text();s=s.replace('WHEELS = (',f'TEST_TORQUE = {scale!r}\nWHEELS = (')
s=s.replace('float(phase == 1), float(phase == 2)','TEST_TORQUE * float(phase == 1), TEST_TORQUE * float(phase == 2)')
s=s.replace('    subscriptions = (','    contact_trace = {}\n    subscriptions = (\n        (Float_V, "/four_wheel/wheel_contact", lambda m: contact_trace.__setitem__(stamp(m), tuple(m.data))),')
s=s.replace('    def pose(message):','''    trace = ROOT / "audit" / TEST / str(mass_factor)
    trace.mkdir(parents=True, exist_ok=True)
    with (trace/"contact.csv").open("w") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_ns","fl","fr","rl","rr"])
        for ns, values in sorted(contact_trace.items()): writer.writerow([ns, *values])
    (trace/"server.log").write_text("".join(logs))
    def pose(message):''')
s=s.replace('        torque_matches = True','        previous = {b[0]: a[1] for a, b in zip(raw, raw[1:])}\n        torque_matches = True')
s=s.replace('expected, tolerance = 0.0, 1e-6','expected, tolerance = 0.0, 1e-6 * TEST_TORQUE').replace('expected = 1.0','expected = TEST_TORQUE')
s=s.replace('expected = -math.tanh(state[i+4]/config["brake_regularization_rad_s"])','expected = -TEST_TORQUE * math.tanh(previous.get(ns, state)[i+4]/config["brake_regularization_rad_s"])').replace('tolerance = .02','tolerance = .02 * TEST_TORQUE')
s=s.replace('ideal = 4/(config[','ideal = 4*TEST_TORQUE/(config[').replace('abs(s[i])<=1.000001','abs(s[i])<=TEST_TORQUE*1.000001')
s=s.replace('制动扭矩幅值≤1 N·m','制动扭矩幅值≤70.00875 N·m').replace('drive/mass在2 s切换为每轮+1 N·m；brake在5 s切为每轮1 N·m制动幅值','drive/mass在2 s切换为每轮+70.00875 N·m；brake在5 s切为每轮70.00875 N·m制动幅值')
f.write_text(s)
# Both ramp worlds have identical road geometry. Only model URI changes; alias retained for measurements.
for name,uri in [('original','four_wheel'),('utv','four_wheel_utv_test')]:
 tree=E.parse(root/'scenes/slope/flat_slope5_flat_gradual_both.sdf');inc=tree.find('world/include');inc.find('uri').text=uri
 if inc.find('name') is None:E.SubElement(inc,'name').text='four_wheel'
 E.indent(tree);tree.write(p/(name+'.sdf'),encoding='utf-8',xml_declaration=True)
base=json.loads((root/'configs/longitudinal_control/slope5/pid_loop.json').read_text());base['duration_s']=20
cases={}
for name in ['original','utv']:
 for rep in range(1,4):
  cfg=dict(base);cfg['scene']=str(p/(name+'.sdf'))
  if name=='utv':cfg.update({k:v['test_pid'][k] for k in ['kp','ki','kd']})
  cases[f'{name}_r{rep}']={'experiment':cfg,'vehicle_config':str(root/('configs/vehicle_utv_test.json' if name=='utv' else 'configs/vehicle.json'))}
(p/'cases.json').write_text(json.dumps(cases,indent=2))
print('Prepared isolated basic workspace and 6 ramp cases')
