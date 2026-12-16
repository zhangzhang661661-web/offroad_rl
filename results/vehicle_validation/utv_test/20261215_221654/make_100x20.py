from pathlib import Path
import math,copy,json,xml.etree.ElementTree as E
p=Path(__file__).resolve().parent;root=Path('/home/allin/Projects/offroad_rl');dst=root/'scenes/slope/flat_slope5_flat_utv_100x20.sdf';assert not dst.exists()
t=E.parse(root/'scenes/slope/flat_slope5_flat_gradual_both.sdf');w=t.find('world');link=w.find("model[@name='ground']/link")
profile=[(0.,0.),(15.,0.)];names=['bottom_flat'];x,z=profile[-1]
for a in [1,2,3,4]:
 x+=3.75;z+=3.75*math.tan(math.radians(a));profile.append((x,z));names.append('entry_'+str(a))
x+=30;z+=30*math.tan(math.radians(5));profile.append((x,z));names.append('main_slope_5deg')
for a in [4,3,2,1]:
 x+=3.75;z+=3.75*math.tan(math.radians(a));profile.append((x,z));names.append('exit_'+str(a))
profile.append((100.,z));names.append('top_flat')
polygon=[(0.,-.5),(100.,-.5)]+list(reversed(profile))
surface=copy.deepcopy(link.find("collision[@name='bottom_flat']/surface"))
for e in list(link):
 if e.tag in ['collision','visual']:link.remove(e)
def poly(parent,height):
 g=E.SubElement(parent,'geometry');po=E.SubElement(g,'polyline');E.SubElement(po,'height').text=str(height)
 for x,z in polygon:E.SubElement(po,'point').text=f'{x:.15f} {z:.15f}'
# Preserve original X-Z profile frame for the existing PID reader.
# Native driving plates cover Y=-2.5..2.5. Shoulders fill to Y=-10..10.
for name,height,pose in [('ground_collision',.5,None),('left_shoulder',7.,'0 0 -7 0 0 0'),('right_shoulder',7.5,'0 0 5.5 0 0 0')]:
 c=E.SubElement(link,'collision',name=name)
 if pose:E.SubElement(c,'pose').text=pose
 poly(c,height);c.append(copy.deepcopy(surface))
for name,((x0,z0),(x1,z1)) in zip(names,zip(profile,profile[1:])):
 dx,dz=x1-x0,z1-z0;a=math.atan2(dz,dx);cx=(x0+x1)/2+.25*math.sin(a);cz=(z0+z1)/2-.25*math.cos(a)
 c=E.SubElement(link,'collision',name=name);E.SubElement(c,'pose').text=f'{cx:.15f} {cz:.15f} 3 0 0 {a:.15f}'
 g=E.SubElement(c,'geometry');box=E.SubElement(g,'box');E.SubElement(box,'size').text=f'{math.hypot(dx,dz):.15f} 0.5 5';c.append(copy.deepcopy(surface))
vis=E.SubElement(link,'visual',name='ground_visual');E.SubElement(vis,'pose').text='0 0 -7 0 0 0';poly(vis,20)
inc=w.find('include');inc.find('uri').text='four_wheel_utv_test';E.SubElement(inc,'name').text='four_wheel'
t.getroot().insert(0,E.Comment(' Independent UTV test road. Total horizontal length 100 m; width 20 m. Bottom flat 15 m; entry 15 m with 1/2/3/4 degree plates; main 5 degree slope 30 m; mirrored exit 15 m; top flat 25 m. Five angle changes per end; piecewise planar, NOT a smooth arc. Original vehicle and scenes are unchanged. '))
E.indent(t);t.write(dst,encoding='utf-8',xml_declaration=True);print(dst,'height',z,'profile',profile)
# New temporary control cases: same new-vehicle PID as the earlier five-section comparison, only road changes.
for name,uri in [('wide_original','four_wheel'),('wide_utv','four_wheel_utv_test')]:
 inc.find('uri').text=uri;t.write(p/(name+'.sdf'),encoding='utf-8',xml_declaration=True)
cs=json.loads((p/'cases.json').read_text())
for kind,name in [('original','wide_original'),('utv','wide_utv')]:
 for rep in range(1,4):
  cfg=copy.deepcopy(cs[kind+'_r1']);cfg['experiment']['scene']=str(p/(name+'.sdf'));cfg['experiment']['duration_s']=30;cs[f'{name}_r{rep}']=cfg
(p/'cases.json').write_text(json.dumps(cs,indent=2));(p/'road_100x20_parameters.json').write_text(json.dumps({'length_x_m':100,'width_y_m':20,'bottom_flat_m':15,'entry_horizontal_m':15,'main_horizontal_m':30,'exit_horizontal_m':15,'top_flat_m':25,'entry_angles_deg':[0,1,2,3,4,5],'exit_angles_deg':[5,4,3,2,1,0],'profile_x_z_m':profile},indent=2))
