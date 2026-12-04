"""Compile and run the Jetson packet/F407 coordinate contract on a host compiler."""
import argparse,os,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--cc',default='gcc');p.add_argument('--ubtrap',action='store_true');a=p.parse_args()
root=Path(__file__).resolve().parents[1]
out=root/'build/vision-contract';out.mkdir(parents=True,exist_ok=True)
flags=['-std=c11','-O2','-Wall','-Wextra','-Werror']
if a.ubtrap:flags+=['-fsanitize=undefined','-fsanitize-undefined-trap-on-error']
includes=['test/host_stub','Core/world','Core/Inc','Core/pose','Core/comm','Board','test']
sources=['Core/comm/comm_nano.c','Core/pose/pose.c','Core/world/world.c','Core/Src/field_config.c','test/vision_contract_check.c']
env=os.environ.copy();compiler=Path(a.cc)
if compiler.is_absolute():env['PATH']=str(compiler.parent)+os.pathsep+env.get('PATH','')
exe=out/'vision_contract_check.exe'
subprocess.run([a.cc,*flags,*['-I'+d for d in includes],*sources,'-lm','-o',str(exe)],cwd=root,env=env,check=True,timeout=60)
subprocess.run([str(exe)],cwd=root,env=env,check=True,timeout=60)
