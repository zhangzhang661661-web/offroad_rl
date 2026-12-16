from pathlib import Path
import os,sys,json,subprocess,concurrent.futures
root=Path('/home/allin/Projects/offroad_rl');p=Path(__file__).resolve().parent
cases=json.loads((p/'cases.json').read_text())
def run(case):
 out=p/case;out.mkdir(exist_ok=False);settings=cases[case]
 (out/'experiment.json').write_text(json.dumps(settings['experiment'],indent=2))
 src=(root/'src/longitudinal_control/slope5/pid_loop.py').read_text()
 src=src.replace('ROOT = Path(__file__).resolve().parents[3]',f'ROOT = Path({str(root)!r})').replace('"configs/longitudinal_control/slope5/pid_loop.json"',repr(str(out/'experiment.json'))).replace('"configs/vehicle.json"',repr(settings['vehicle_config']))
 begin=src.index('    output = ROOT /');finish=src.index('    output.mkdir',begin);src=src[:begin]+'    output = Path('+repr(str(out/'raw'))+')\n'+src[finish:]
 src=src.replace('str(world_path.relative_to(ROOT))','str(world_path.resolve())')
 begin=src.index('            gui = subprocess.Popen(');finish=src.index('            reply = subprocess.check_output(',begin);src=src[:begin]+src[finish:]
 (out/'executed.py').write_text(src)
 env={**os.environ,'PATH':'/usr/bin:/bin','PYTHONDONTWRITEBYTECODE':'1','GZ_HOMEDIR':str(out)}
 with (out/'test.log').open('w') as log:
  result=subprocess.run(['/usr/bin/python3',str(out/'executed.py')],cwd=p,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=300)
 print(case,'exit',result.returncode,(out/'test.log').read_text()[-250:],flush=True)
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:list(pool.map(run,sys.argv[1:]))
