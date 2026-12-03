#!/usr/bin/env python3
"""Check C++ scalar progress extrema against independent power-basis roots."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import numpy as np
from numpy.polynomial import Polynomial

ROOT=Path(__file__).resolve().parents[2]

def minimum(length,initial,terminal,duration):
    a=initial*duration/length;b=terminal*duration/length
    q=Polynomial([a,0.,0.,4*(35-20*a-15*b),5*(-84+45*a+39*b),6*(70-36*a-34*b),7*(-20+10*a+10*b)])
    times=[0.,1.]+[float(z.real) for z in q.deriv().roots() if abs(z.imag)<1e-7 and 0.<z.real<1.]
    return min(initial,terminal,*[float(q(t))*length/duration for t in times[2:]])

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--report-dir',type=Path,required=True);a=p.parse_args()
    out=a.report_dir;out.mkdir(parents=True,exist_ok=False)
    scratch=ROOT/'drafts/factory_constraints_20261202';scratch.mkdir(parents=True,exist_ok=True);binary=scratch/'shared_progress_probe'
    source=Path(__file__).with_name('shared_progress_probe.cpp');header=ROOT/'src/planning/traj_opt/include/optimizer/shared_progress.hpp'
    subprocess.run(['c++','-std=c++17','-O2','-I',str(header.parents[1]),str(source),'-o',str(binary)],check=True)
    rng=np.random.default_rng(42);cases=[[1.,.35,.35,.02,1.5/.35],[1.,.35,.35,.02,2./.35]]
    for _ in range(2048):
        length=float(rng.uniform(.1,20));v0,v1=rng.uniform(.02,1.,2);floor=min(.02,float(v0),float(v1))
        duration=float(rng.uniform(.2,8.)*length/(v0+v1));cases.append([length,float(v0),float(v1),floor,duration])
    invalid=[[0.,.35,.35,.02,1.],[1.,-.1,.35,.02,1.],[1.,.35,.35,.4,1.],[1.,.35,.35,.02,0.]]
    lines=subprocess.check_output([str(binary)],input=''.join(' '.join(map(str,c))+'\n' for c in cases+invalid),text=True).splitlines()
    assert len(lines)==len(cases)+len(invalid)
    max_error=0.;expansion=[]
    for c,line in zip(cases,lines):
        measured,horizon=map(float,line.split());length,v0,v1,floor,duration=c
        expected=minimum(length,v0,v1,duration);error=abs(measured-expected);max_error=max(max_error,error)
        assert error<1e-9*max(1.,abs(expected)),(c,measured,expected)
        assert minimum(length,v0,v1,horizon*(1.-1e-6))>=floor-1e-9
        assert minimum(length,v0,v1,horizon*(1.+1e-5))<floor+1e-8
        old=7.*length/(3.*(v0+v1)+floor);assert horizon>=old*(1.-1e-12)
        expansion.append(horizon/old)
    assert all(x=='invalid' for x in lines[len(cases):])
    positive=float(lines[0].split()[0]);negative=float(lines[1].split()[0]);assert positive>.02 and negative<0.
    result={'status':'passed','scope':__doc__,'independent_root_cases':len(cases),'invalid_cases':len(invalid),
        'maximum_minimum_speed_error':max_error,'duration_expansion_min':min(expansion),'duration_expansion_max':max(expansion),
        'positive_with_negative_Bernstein_coefficient_speed':positive,'negative_progress_speed':negative,
        'header_sha256':hashlib.sha256(header.read_bytes()).hexdigest()}
    (out/'report.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result));return 0

if __name__=='__main__':raise SystemExit(main())
