from pathlib import Path
import json,math,xml.etree.ElementTree as E
root=Path('/home/allin/Projects/offroad_rl');p=Path(__file__).resolve().parent
configfile=root/'configs/vehicle_utv_test.json';modeldir=root/'models/four_wheel_utv_test';assert not configfile.exists() and not modeldir.exists()
c=json.loads((root/'configs/vehicle.json').read_text());M=793.8;r=.3175;width=.2286;wheel_mass=12.;scale=M*r/(24*.15)
c.update(chassis_mass=M-4*wheel_mass,chassis_size=[2.743,.95,.6],chassis_z=.254+.6/2,wheel_mass=wheel_mass,wheel_radius=r,wheel_width=width,wheelbase=1.83,track=1.435-width,max_drive_nm=5*scale,max_brake_nm=5*scale)
c['reference']={'vehicle':'2020 Polaris RANGER EV','source':'https://publications.polaris.com/owner/owners-manuals/0000553528.xml/$/0000407388','published_dry_mass_kg':M,'published_overall_length_m':2.743,'published_overall_width_m':1.435,'published_overall_height_m':1.854,'published_wheelbase_m':1.83,'published_ground_clearance_m':.254,'published_tires':'25x9-12','unladen_no_driver':True}
c['assumptions']=['Simple rigid body plus four solid cylindrical collision wheels; no suspension or deformable tire.','Chassis box represents lower body only, omits cab/roof; model height 0.854m, not the published full height 1.854m.','Each complete wheel is estimated as 12kg; remaining mass is lumped into lower chassis.','Chassis width 0.95m is a simplifying assumption; track 1.2064m is derived from published overall width and nominal tire width.','CG at box center and uniform-box/cylinder inertias are estimates, not manufacturer measurements.','Original friction/contact settings unchanged and not validated as real tire/soil properties.','Independent wheel actuation and smooth brake law reuse original plugin, not the production drivetrain.','Torque limits and PID output scale are experimental settings, not published motor specifications.']
c['test_torque_scale_vs_original']=scale
c['test_pid']={'kp':1.3*scale,'ki':.3*scale,'kd':.1*scale,'target_speed_m_s':3,'refresh_s':.02,'method':'Multiply original PID torque output and limits by (new_total_mass*new_radius)/(24*0.15); unchanged PID formula.'}
configfile.write_text(json.dumps(c,ensure_ascii=False,indent=2)+'\n');modeldir.mkdir()
t=E.parse(root/'models/four_wheel/model.sdf');m=t.find('model');m.set('name','four_wheel_utv_test')
for link in m.findall('link'):
 name=link.get('name');mass=c['chassis_mass'] if name=='chassis' else wheel_mass;I=link.find('inertial');I.find('mass').text=str(mass)
 if name=='chassis':
  x,y,z=c['chassis_size'];diag=[mass*(y*y+z*z)/12,mass*(x*x+z*z)/12,mass*(x*x+y*y)/12];link.find('pose').text=f'0 0 {c["chassis_z"]} 0 0 0'
  for e in link.findall('*/geometry/box/size'):e.text=f'{x} {y} {z}'
 else:
  diag=[mass*(3*r*r+width*width)/12]*2+[mass*r*r/2];sx=1 if name.startswith('f') else -1;sy=1 if name.endswith('l') else -1;link.find('pose').text=f'{sx*c["wheelbase"]/2} {sy*c["track"]/2} {r} {-math.pi/2} 0 0'
  for cyl in link.findall('*/geometry/cylinder'):cyl.find('radius').text=str(r);cyl.find('length').text=str(width)
 for k,v in zip(['ixx','iyy','izz','ixy','ixz','iyz'],diag+[0,0,0]):I.find('inertia/'+k).text=str(v)
for j in m.findall('joint'):j.find('axis/limit/effort').text=str(c['max_drive_nm']+c['max_brake_nm'])
for key in ['max_drive_nm','max_brake_nm','brake_regularization_rad_s','command_timeout_sim_s']:m.find('plugin/'+key).text=str(c[key])
E.indent(t,space='  ');t.write(modeldir/'model.sdf',encoding='utf-8',xml_declaration=True)
meta=E.Element('model');E.SubElement(meta,'name').text='four_wheel_utv_test';E.SubElement(meta,'version').text='1.0';E.SubElement(meta,'sdf',version='1.10').text='model.sdf';E.SubElement(meta,'description').text='Independent test model: UTV-scale estimated rigid chassis and four cylindrical wheels, torque driven, no suspension. Not a validated digital twin.';E.indent(meta);E.ElementTree(meta).write(modeldir/'model.config',encoding='utf-8',xml_declaration=True)
(p/'model_parameters.json').write_text(json.dumps(c,ensure_ascii=False,indent=2));print('created',modeldir,configfile,'torque scale',scale,'mass',M,'estimated body inertia', [e.text for e in m.find("link[@name='chassis']/inertial/inertia")][:3])
