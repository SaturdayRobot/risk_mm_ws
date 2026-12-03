from pathlib import Path
import subprocess
r=Path('/home/ubuntu/risk_mm_ws');parts=[]
for package in ('path_searching','traj_opt','traj_utils','plan_env'):
 directory=r/('src/perception' if package=='plan_env' else 'src/planning')/package
 for source in sorted(directory.rglob('*')):
  if source.suffix not in ('.cpp','.h','.hpp') and not (package=='traj_opt' and source.name in ('CMakeLists.txt','package.xml')):continue
  relative=Path(package)/source.relative_to(directory);original=r/'third_party/remani_original/remani_planner'/relative
  if original.exists() and original.read_bytes()==source.read_bytes():continue
  old='remani_planner/'+str(relative) if original.exists() else '/dev/null'
  result=subprocess.run(['diff','-u','--label',old,'--label',str(source.relative_to(r)),str(original) if original.exists() else '/dev/null',str(source)],capture_output=True,text=True)
  if result.returncode not in (0,1):raise RuntimeError(result.stderr)
  parts.append(result.stdout)
(r/'docs/remani_ros2.patch').write_text(''.join(parts))
