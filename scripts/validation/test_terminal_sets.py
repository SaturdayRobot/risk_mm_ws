#!/usr/bin/env python3
"""Check conditional terminal-box mathematics and frozen response preconditions."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import yaml


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--response-model',type=Path,required=True)
    parser.add_argument('--report-dir',type=Path,required=True)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[2]
    exe=root/'install/risk_mm_runtime/lib/risk_mm_runtime/terminal_sets_check'
    args.report_dir.mkdir(parents=True,exist_ok=False)
    report={'status':'failed','scope':__doc__,'robot_certificate':False,
            'online_switching_integrated':False,'whole_method_acceptance':'incomplete'}
    try:
        report['executable_sha256']=hashlib.sha256(exe.read_bytes()).hexdigest()
        report['response_model_sha256']=hashlib.sha256(args.response_model.read_bytes()).hexdigest()
        test=subprocess.run([str(exe),'--self-test'],capture_output=True,text=True,timeout=20)
        (args.report_dir/'self_test.log').write_text(test.stdout+test.stderr)
        assert test.returncode==0,test.stderr
        report['mathematics']=json.loads(test.stdout)
        actual=subprocess.run([str(exe),str(args.response_model),str(args.report_dir/'actual.yaml')],capture_output=True,text=True,timeout=20)
        (args.report_dir/'actual.log').write_text(actual.stdout+actual.stderr)
        assert actual.returncode==2,actual.stderr
        evidence=yaml.safe_load((args.report_dir/'actual.yaml').read_text())
        assert evidence['status']=='unconfirmed'
        assert not evidence['whole_body_confirmed'] and not evidence['automatic_switch_permission']
        report['arm_projection_confirmed']=evidence['arm_projection_box_confirmed']
        report['missing_conditions']=evidence['reason']
        report['status']='passed'
    except Exception as error:
        report['reason']=str(error)
    (args.report_dir/'validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    return 0 if report['status']=='passed' else 1


if __name__=='__main__':
    raise SystemExit(main())
