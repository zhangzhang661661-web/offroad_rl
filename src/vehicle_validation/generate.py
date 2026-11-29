#!/usr/bin/env python3
"""Generate the vehicle and flat scene from the configured SI parameters."""
import json, math
from pathlib import Path
import xml.etree.ElementTree as E
P=Path(__file__).resolve().parents[2]
c=json.loads((P/'configs/vehicle.json').read_text())
def el(p,t,v=None,**a):
 e=E.SubElement(p,t,a)
 if v is not None: e.text=str(v)
 return e
def surface(col,mu,mu2):
 s=el(col,'surface'); f=el(el(s,'friction'),'ode')
 for k,v in dict(mu=mu,mu2=mu2,slip1=c['slip1'],slip2=c['slip2']).items(): el(f,k,v)
 el(el(s,'bounce'),'restitution_coefficient',c['restitution'])
def link(model,name,pose,mass,diag,shape,dims,color):
 l=el(model,'link',name=name); el(l,'pose',pose)
 i=el(l,'inertial'); el(i,'pose','0 0 0 0 0 0'); el(i,'mass',mass); tensor=el(i,'inertia')
 for k,v in zip(('ixx','iyy','izz','ixy','ixz','iyz'),[*diag,0,0,0]): el(tensor,k,v)
 for typ in ['collision','visual']:
  obj=el(l,typ,name=name+'_'+typ); geo=el(el(obj,'geometry'),shape)
  for k,v in dims.items(): el(geo,k,v)
  if typ=='visual':
   mat=el(obj,'material'); el(mat,'ambient',color); el(mat,'diffuse',color)
  else: surface(obj,c['wheel_mu'],c['wheel_mu2'])
 return l
s=E.Element('sdf',version='1.10'); m=el(s,'model',name='four_wheel'); el(m,'static','false'); el(m,'self_collide','false')
x,y,z=c['chassis_size']; mass=c['chassis_mass']
link(m,'chassis',f'0 0 {c["chassis_z"]} 0 0 0',mass,[mass*(y*y+z*z)/12,mass*(x*x+z*z)/12,mass*(x*x+y*y)/12],'box',{'size':f'{x} {y} {z}'},'0.1 0.35 0.8 1')
r,w,mw=c['wheel_radius'],c['wheel_width'],c['wheel_mass']
for name,sx,sy in [('fl',1,1),('fr',1,-1),('rl',-1,1),('rr',-1,-1)]:
 link(m,name,f'{sx*c["wheelbase"]/2} {sy*c["track"]/2} {r} {-math.pi/2} 0 0',mw,[mw*(3*r*r+w*w)/12]*2+[mw*r*r/2],'cylinder',{'radius':r,'length':w},'0.12 0.12 0.12 1')
 j=el(m,'joint',name=name+'_joint',type='revolute'); el(j,'pose','0 0 0 0 0 0',relative_to=name); el(j,'parent','chassis'); el(j,'child',name)
 a=el(j,'axis'); el(a,'xyz','0 1 0',expressed_in='__model__'); lim=el(a,'limit')
 for k,v in [('lower',-1e16),('upper',1e16),('effort',c['max_drive_nm']+c['max_brake_nm'])]: el(lim,k,v)
p=el(m,'plugin',filename='FourWheelSystem',name='offroad::FourWheelSystem')
for k in ['max_drive_nm','max_brake_nm','brake_regularization_rad_s','command_timeout_sim_s']: el(p,k,c[k])
E.indent(s); E.ElementTree(s).write(P/'models/four_wheel/model.sdf',encoding='unicode',xml_declaration=True)
world=E.Element('sdf',version='1.10'); worldnode=el(world,'world',name='stage2')
el(worldnode,'gravity','0 0 -9.81'); phy=el(worldnode,'physics',name='dart',type='ignored'); el(phy,'max_step_size',c['step_size_s']); el(phy,'real_time_factor',1)
for file,cls in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster')]:
 p=el(worldnode,'plugin',filename='gz-sim-'+file+'-system',name='gz::sim::systems::'+cls)
 if cls=='Physics': el(p,'engine','gz-physics-dartsim-plugin')
light=el(worldnode,'light',name='sun',type='directional'); el(light,'pose','0 0 10 0 0 0'); el(light,'diffuse','0.9 0.9 0.9 1'); el(light,'direction','-0.5 0.2 -1')
g=el(worldnode,'model',name='ground'); el(g,'static','true'); l=el(g,'link',name='ground_link')
for typ in ['collision','visual']:
 obj=el(l,typ,name='ground_'+typ); plane=el(el(obj,'geometry'),'plane'); el(plane,'normal','0 0 1'); el(plane,'size','30 20')
 if typ=='collision': surface(obj,c['ground_mu'],c['ground_mu2'])
i=el(worldnode,'include'); el(i,'uri','four_wheel'); el(i,'pose',f'0 0 {c["spawn_clearance"]} 0 0 0')
E.indent(world); E.ElementTree(world).write(P/'scenes/flat/flat.sdf',encoding='unicode',xml_declaration=True)
print('Generated model.sdf and flat.sdf from configs/vehicle.json')
