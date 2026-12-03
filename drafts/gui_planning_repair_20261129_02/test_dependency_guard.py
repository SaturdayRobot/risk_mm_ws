import sys,os,json,time
from pathlib import Path
r=Path('/home/ubuntu/risk_mm_ws');sys.path.insert(0,str(r/'scripts/validation'))
from start_gazebo import check_archive_compilation
root=r/('drafts/gui_planning_repair_20261129_02/dependency_fixture_'+str(time.time_ns()));d=root/'build/example/CMakeFiles/example.dir';d.mkdir(parents=True,exist_ok=True)
a=root/'install/example/lib/libexample.a';a.parent.mkdir(parents=True,exist_ok=True);a.write_text('fixture only, not an ELF archive\n')
built=root/'build/example/libexample.a';built.write_bytes(a.read_bytes())
h=root/'src/input header.hpp';h.parent.mkdir(parents=True,exist_ok=True);h.write_text('fixture\n');obj=d/'test.cpp.o';obj.write_text('fixture only, not a compiled object\n');dep=d/'test.cpp.o.d';dep.write_text('test.cpp.o: \\\n '+str(h).replace(' ','\\ ')+'\n');os.utime(h,ns=(1000,1000));os.utime(obj,ns=(2000,2000));rows=[]
def check(name,archive,reject):
 try:
  count=check_archive_compilation(root,archive);row={'case':name,'rejected':False,'objects_checked':count}
 except RuntimeError as e:row={'case':name,'rejected':True,'reason':str(e)}
 assert row['rejected']==reject,row;rows.append(row)
check('fresh object and escaped-space header',a,False)
os.utime(built,ns=(1500,1500));check('build archive older than its object',a,True);os.utime(built,ns=(4000,4000))
os.utime(a,ns=(1000,1000));check('installation timestamp truncation with identical archive',a,False)
a.write_text('different installed bytes');check('installed archive differs from built archive',a,True);a.write_bytes(built.read_bytes())
os.utime(h,ns=(3000,3000));check('header newer than object',a,True)
dep.write_text('test.cpp.o: '+str(root/'src/never_created.hpp')+'\n');check('missing input',a,True)
dep2=d/'never_compiled.cpp.o.d';dep2.write_text('never_compiled.cpp.o: '+str(h).replace(' ','\\ ')+'\n');os.utime(h,ns=(1000,1000));dep.write_text('test.cpp.o: '+str(h).replace(' ','\\ ')+'\n');check('missing object',a,True)
check('missing dependency evidence',root/'install/other/lib/libother.a',True)
out={'status':'passed','scope':'isolated dependency timestamp fixtures; not compilation/execution proof','checks':rows};(r/'reports/gui_planning_repair_20261129_02/dependency_guard_tests.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
