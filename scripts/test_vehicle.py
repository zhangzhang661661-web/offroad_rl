#!/usr/bin/python3
"""Sequential physical checks, isolated from any interactive Gazebo instance."""
import argparse, copy, hashlib, json, math, os, pathlib, shutil
import subprocess, sys, threading, time, xml.etree.ElementTree as ET
ROOT=pathlib.Path(__file__).resolve().parents[1]
BASE=ROOT/'experiments/stage2_vehicle_v1'
RECORDER=ROOT/'scripts/physics_recorder'
WHEELS=('fl','fr','rl','rr')
def write_json(path,obj): path.write_text(json.dumps(obj,indent=2,ensure_ascii=False)+'\n')
def mass_properties(mass,c):
    mw=c['wheel_mass']; total=mass+4*mw; z=(mass*c['chassis_z']+4*mw*c['wheel_radius'])/total
    x,y,h=c['chassis_size']; r=c['wheel_radius']; w=c['wheel_width']
    body=[mass*(y*y+h*h)/12,mass*(x*x+h*h)/12,mass*(x*x+y*y)/12]
    wheel=[mw*(3*r*r+w*w)/12,mw*r*r/2,mw*(3*r*r+w*w)/12]
    diag=[body[0]+mass*(c['chassis_z']-z)**2,body[1]+mass*(c['chassis_z']-z)**2,body[2]]
    for sx in (-1,1):
        for sy in (-1,1):
            pos=[sx*c['wheelbase']/2,sy*c['track']/2,r-z]
            for i in range(3): diag[i]+=wheel[i]+mw*sum(pos[j]**2 for j in range(3) if j!=i)
    return dict(chassis_mass_kg=mass,wheel_mass_kg=mw,total_mass_kg=total,
                chassis_com_model_m=[0,0,c['chassis_z']],total_com_model_m=[0,0,z],
                chassis_inertia_kg_m2=body,total_inertia_about_com_model_axes_kg_m2=diag,
                total_inertia_offdiagonal=[0,0,0],effective_rolling_mass_kg=total+4*mw/2,
                assumption='uniform chassis density change, fixed chassis COM and geometry; wheel mass unchanged')
def case(name,out,mass,angle,segments):
    out.mkdir(parents=True,exist_ok=False)
    c=json.loads((BASE/'config/vehicle.json').read_text()); tests=json.loads((out.parents[1]/'tests.json').read_text())
    assert c==json.loads((out.parents[1]/'baseline/config/vehicle.json').read_text()),'Baseline changed; start a new output directory'
    assert 0 < tests['batch_steps']*tests['step_s'] < c['command_timeout_sim_s']
    assert abs(tests['step_s']-c['step_size_s']) < 1e-12
    world=ET.parse(BASE/'worlds/flat.sdf'); wn=world.getroot().find('world'); wn.set('name','physics_test')
    wn.remove(wn.find('include'))
    vehicle=copy.deepcopy(ET.parse(BASE/'models/four_wheel/model.sdf').getroot().find('model'))
    a=math.radians(angle); d=c['spawn_clearance']
    ET.SubElement(vehicle,'pose').text=f'{-math.sin(a)*d} 0 {math.cos(a)*d} 0 {-a} 0'
    inertial=vehicle.find("link[@name='chassis']/inertial")
    old=float(inertial.findtext('mass')); inertial.find('mass').text=str(mass)
    for tag in ('ixx','iyy','izz','ixy','ixz','iyz'):
        e=inertial.find('inertia/'+tag); e.text=str(float(e.text)*mass/old)
    for n in wn.findall("model[@name='ground']/link/*/geometry/plane/normal"): n.text=f'{-math.sin(a)} 0 {math.cos(a)}'
    plugin=ET.SubElement(vehicle,'plugin',filename='PhysicsRecorder',name='offroad_test::PhysicsRecorder')
    for tag,val in dict(csv=str(out/'raw.csv'),slope_rad=a,radius=c['wheel_radius'],width=c['wheel_width']).items(): ET.SubElement(plugin,tag).text=str(val)
    wn.append(vehicle); ET.indent(world); world.write(out/'world.sdf',encoding='unicode',xml_declaration=True)
    partition=f'offroad_physics_{os.getpid()}_{name}'
    os.environ['GZ_PARTITION']=partition
    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH']=str(RECORDER/'build')+':'+str(BASE/'build')
    write_json(out/'parameters.json',dict(name=name,partition=partition,slope_deg=angle,seed=tests['seed'],
                 segments=segments,baseline=c,**mass_properties(mass,c)))
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.double_v_pb2 import Double_V
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    stats_rows=[]
    def stats(msg):
        with lock: stats_rows.append((time.monotonic(),msg.sim_time.sec+msg.sim_time.nsec*1e-9,msg.iterations,msg.paused))
    state={'t':-1.,'accepted':None}; lock=threading.Lock()
    node=Node()
    def clock(msg):
        with lock: state['t']=msg.data
    def accepted(msg):
        with lock: state['accepted']=list(msg.data)
    node.subscribe(WorldStatistics,'/world/physics_test/stats',stats)
    node.subscribe(Double,'/physics_test/time',clock)
    node.subscribe(Double_V,'/four_wheel/accepted_commands',accepted)
    pubs=[node.advertise('/four_wheel/'+w+'/'+kind,Double) for kind in ('drive_nm','brake_nm') for w in WHEELS]
    log=(out/'server.log').open('w')
    cmd=['/usr/bin/gz','sim','-s','--seed',str(tests['seed']),'-v','4',str(out/'world.sdf')]
    proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
    (out/'commands.csv').write_text('start_s,end_s,drive_nm_per_wheel,brake_nm_per_wheel\n')
    def wait_for(pred,timeout=15):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            if proc.poll() is not None: raise RuntimeError('Server exited; see server.log')
            with lock:
                if pred(state): return
            time.sleep(.005)
        raise TimeoutError('Timed out waiting for server state')
    try:
        wait_for(lambda s:s['t']>=0 and s['accepted'] is not None,30)
        t=0.; steps=tests['batch_steps']; dt=tests['step_s']
        for end,drive,brake in segments:
            values=[drive]*4+[brake]*4
            while t<end-1e-8:
                # Only advance after all eight original actuator subscriptions acknowledge.
                deadline=time.monotonic()+5
                while True:
                    for pub,value in zip(pubs,values): pub.publish(Double(data=value))
                    time.sleep(.01)
                    with lock: ok=state['accepted']==values
                    if ok: break
                    if time.monotonic()>deadline: raise TimeoutError('Actuator acknowledgement missing')
                n=min(steps,round((end-t)/dt)); target=round(t+n*dt,9)
                # Run synchronous requests outside the Python subscriber process:
                # this transport binding can block callbacks while holding the GIL.
                reply=subprocess.run(['/usr/bin/gz','service','--service','/world/physics_test/control',
                    '--reqtype','gz.msgs.WorldControl','--reptype','gz.msgs.Boolean',
                    '--timeout','5000','--req',f'pause: true multi_step: {n}'],capture_output=True,text=True,timeout=10)
                if reply.returncode or 'data: true' not in reply.stdout:
                    raise RuntimeError('World step request failed: '+reply.stdout+reply.stderr)
                wait_for(lambda s:s['t']>=target-1e-8)
                with (out/'commands.csv').open('a') as f: f.write(f'{t},{target},{drive},{brake}\n')
                t=target
        write_json(out/'execution.json',dict(status='complete',simulation_seconds=t,server_command=cmd))
    except Exception as e:
        write_json(out/'execution.json',dict(status='failed',error=str(e),server_command=cmd)); raise
    finally:
        if proc.poll() is None:
            try: subprocess.run(['/usr/bin/gz','service','--service','/server_control','--reqtype','gz.msgs.ServerControl','--reptype','gz.msgs.Boolean','--timeout','2000','--req','stop: true'],capture_output=True,timeout=5)
            except Exception: pass
            try: proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try: proc.wait(timeout=3)
                except subprocess.TimeoutExpired: proc.kill();proc.wait()
        log.close()
        write_json(out/'shutdown.json',{'returncode':proc.returncode})
        import csv
        with (out/'server_stats.csv').open('w') as f:
            writer=csv.writer(f);writer.writerow(['wall_monotonic_s','sim_time_s','iterations','paused']);writer.writerows(stats_rows)
        node.unsubscribe('/world/physics_test/stats')
        node.unsubscribe('/physics_test/time')
        node.unsubscribe('/four_wheel/accepted_commands')

def main():
    if len(sys.argv)>1 and sys.argv[1]=='_case':
        return case(sys.argv[2],pathlib.Path(sys.argv[3]),float(sys.argv[4]),float(sys.argv[5]),json.loads(sys.argv[6]))
    ap=argparse.ArgumentParser();ap.add_argument('test',choices=['rest','acceleration','braking','mass','slope'])
    ap.add_argument('--output',type=pathlib.Path,required=True);ap.add_argument('--plot-python',default='python3')
    args=ap.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    sequence=['rest','acceleration','braking','mass','slope'];idx=sequence.index(args.test)
    if idx:
        prev=out/sequence[idx-1]/'result.json'
        if not prev.exists() or json.loads(prev.read_text())['status']!='PASS':
            raise SystemExit('Previous test has not passed; diagnose it before advancing: '+str(prev))
    root=out/args.test
    if root.exists(): raise SystemExit('Refusing to overwrite existing test: '+str(root))
    subprocess.run([args.plot_python,'-c','import numpy, matplotlib'],check=True,env={**os.environ,'MPLCONFIGDIR':str(out/'.matplotlib')})
    for lib in [BASE/'build/libFourWheelSystem.so',RECORDER/'build/libPhysicsRecorder.so']:
        if not lib.exists(): raise SystemExit('Build required library: '+str(lib))
    root.mkdir()
    if not (out/'baseline').exists():
        snap=out/'baseline';snap.mkdir()
        for rel in ('src/FourWheelSystem.cc','models/four_wheel/model.sdf','worlds/flat.sdf','config/vehicle.json','CMakeLists.txt'):
            dst=snap/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(BASE/rel,dst)
        sources=[BASE/'src/FourWheelSystem.cc',BASE/'models/four_wheel/model.sdf',BASE/'worlds/flat.sdf',BASE/'config/vehicle.json',BASE/'build/libFourWheelSystem.so',RECORDER/'PhysicsRecorder.cc',RECORDER/'build/libPhysicsRecorder.so',*ROOT.glob('scripts/*.py'),ROOT/'configs/vehicle_tests.json']
        write_json(out/'sha256.json',{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
        shutil.copy2(ROOT/'configs/vehicle_tests.json',out/'tests.json')
        (out/'versions.txt').write_text(subprocess.check_output(['dpkg-query','-W','libgz-sim8','libgz-physics7','libgz-transport13','libsdformat14','libdart-core+collisions+odelcpsolver6.13'],text=True))
    tests=json.loads((out/'tests.json').read_text());c=json.loads((BASE/'config/vehicle.json').read_text())
    cases=[('baseline',c['chassis_mass'],0.)]
    if args.test=='mass': cases.append(('heavy',tests['heavy_chassis_mass_kg'],0.))
    if args.test=='slope': cases=[('uphill',c['chassis_mass'],tests['slope_deg'])]
    write_json(root/'run_command.json',{'argv':sys.argv})
    try:
        for name,mass,angle in cases:
            subprocess.run([sys.executable,__file__,'_case',name,str(root/name),str(mass),str(angle),json.dumps(tests['tests'][args.test])],check=True)
        subprocess.run([args.plot_python,str(ROOT/'scripts/analyze_vehicle.py'),args.test,str(root)],check=True,env={**os.environ,'MPLCONFIGDIR':str(out/'.matplotlib')})
    except Exception as error:
        write_json(root/'result.json',{'test':args.test,'status':'FAIL','error':str(error)})
        (root/'REPORT.md').write_text('FAIL: 数据采集或分析未完成。保留已有CSV和server.log，先检查错误再重试新目录。\n'+str(error)+'\n')
        raise
    result=json.loads((root/'result.json').read_text());print(json.dumps(result,ensure_ascii=False,indent=2))
    if result['status']!='PASS': raise SystemExit(2)
if __name__=='__main__': main()
