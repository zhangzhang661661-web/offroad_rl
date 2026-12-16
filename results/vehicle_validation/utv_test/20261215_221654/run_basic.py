from pathlib import Path
import subprocess,os
p=Path(__file__).resolve().parent
for name in ['drive','brake','mass','slope']:
 with (p/('basic_'+name+'.log')).open('w') as log:
  r=subprocess.run(['/usr/bin/python3',str(p/'basic_workspace/src/vehicle_validation/test_vehicle.py'),name],env={**os.environ,'PATH':'/usr/bin:/bin','PYTHONDONTWRITEBYTECODE':'1','GZ_HOMEDIR':str(p/'basic_workspace')},stdout=log,stderr=subprocess.STDOUT,timeout=240)
 print(name,r.returncode,(p/('basic_'+name+'.log')).read_text()[-120:],flush=True)
