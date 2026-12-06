#!/usr/bin/env python3
"""Certify fixed-parameter homogeneous Schur conditions over response strips."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import linprog
import yaml

from audit_memory_parameter_feasibility import interval_product, interval_sum


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def lower_certificate(X, target, epsilon, prior, objective, offset):
    dimension = len(prior)
    A = np.vstack((X, -X, np.eye(dimension), -np.eye(dimension)))
    positive = [interval_sum([(float(t),)*2,(epsilon,)*2,(1e-12,)*2])[1] for t in target]
    negative = [interval_sum([(-float(t),)*2,(epsilon,)*2,(1e-12,)*2])[1] for t in target]
    b = np.r_[positive,negative,[v[1] for v in prior],[-v[0] for v in prior]]
    result = linprog(objective,A_ub=A,b_ub=b,bounds=[(None,None)]*dimension,method='highs')
    report = {'solver_status':int(result.status),'strict_positive_verified':False}
    if not result.success:
        return report
    # For any lambda>=0, c.theta=(c+A^T.lambda).theta-lambda.(A.theta)
    # is bounded below using the prior and A.theta<=b. No solver equality
    # tolerance or claimed primal optimum is used as a certificate.
    weights = np.maximum(-result.ineqlin.marginals,0.)
    residual = [interval_sum([(float(c),)*2,*[
        interval_product((float(w),)*2,(float(a),)*2) for w,a in zip(weights,A[:,j])]])
        for j,c in enumerate(objective)]
    left = interval_sum(interval_product(r,tuple(bounds)) for r,bounds in zip(residual,prior))
    right = interval_sum(interval_product((float(w),)*2,(float(v),)*2) for w,v in zip(weights,b))
    lower = interval_sum([left,(-right[1],-right[0]),(offset,offset)])[0]
    report.update(verified_lower_bound=lower,strict_positive_verified=lower>0.,
        solver_proposed_minimum=float(result.fun+offset),residual_intervals=residual,
        multipliers=[{'constraint_index':i,'weight':float(w)} for i,w in enumerate(weights) if w>0.],
        constraint_order='positive strips, negative strips, prior upper faces, prior lower faces')
    return report


def analytic_checks():
    checked = []
    for alpha,gamma in ((.2,.6),(-.1,.6),(4.,.6),(.2,1.1)):
        values = []
        for c,offset in (([1.,0.,0.],0.),([-1.,2.,0.],2.),([0.,-1.,0.],1.)):
            certificate=lower_certificate(np.zeros((1,3)),np.zeros(1),1.,
                [(alpha,alpha),(gamma,gamma),(0.,0.)],c,offset)
            exact=float(np.dot(c,[alpha,gamma,0.])+offset)
            assert certificate['verified_lower_bound']<=exact+1e-12
            values.append(certificate['strict_positive_verified'])
        eigenvalues=np.linalg.eigvals([[1-alpha,gamma],[-alpha,gamma]])
        stable=bool(max(abs(eigenvalues))<1.)
        assert all(values)==stable, 'certificate/eigenvalue sign mismatch'
        checked.append({'alpha':alpha,'gamma':gamma,'independent_eigenvalue_stable':stable})
    return checked


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model',type=Path,required=True)
    parser.add_argument('--parameter-audit',type=Path,required=True)
    parser.add_argument('--report-dir',type=Path,required=True)
    args=parser.parse_args()
    args.report_dir.mkdir(parents=True,exist_ok=False)
    report={'status':'failed','whole_body_confirmed':False,'automatic_switch_permission':False,
            'scope':'fixed-parameter homogeneous response only; no forced invariant radius or instantaneous stop guarantee',
            'channels':[]}
    try:
        report['analytic_checks']=analytic_checks()
        report['model_sha256']=sha(args.model)
        report['audit_script_sha256']=sha(Path(__file__))
        report['interval_helper_sha256']=sha(Path(__file__).with_name('audit_memory_parameter_feasibility.py'))
        report['parameter_audit_sha256']=sha(args.parameter_audit)
        model=yaml.safe_load(args.model.read_text())
        feasibility=json.loads(args.parameter_audit.read_text())
        assert feasibility['status']=='audit_completed'
        assert feasibility['model_sha256']==report['model_sha256']
        for channel,known in zip(model['channels'],feasibility['channels']):
            assert channel['channel']==known['channel']
            data=channel['calibration_transitions'];target=np.array([s[2]-s[0] for s in data])
            entry={'channel':channel['channel'],'hypotheses':[]}
            for hypothesis in channel['calibrated_boxes']:
                delay=hypothesis['delay']
                features=[[s[3][delay]-s[0],s[0]-s[1],1.]+(
                    [s[3][delay]-s[3][delay+1]] if len(channel['prior'])==4 else []) for s in data]
                X=np.array(features);n=X.shape[1]
                c1=[1.,0.,0.]+([0.] if n==4 else [])
                c2=[-1.,2.,0.]+([0.] if n==4 else [])
                c3=[0.,-1.,0.]+([0.] if n==4 else [])
                conditions={name:lower_certificate(X,target,channel['epsilon_frozen'],channel['prior'],c,offset)
                    for name,c,offset in (('alpha_positive',c1,0.),('two_minus_alpha_plus_two_gamma_positive',c2,2.),('one_minus_gamma_positive',c3,1.))}
                entry['hypotheses'].append({'delay':delay,'conditions':conditions,
                    'homogeneous_schur_verified':all(c['strict_positive_verified'] for c in conditions.values())})
            entry['nonempty_parameter_witness_verified']=any(h['full']['direct_witness_verified'] for h in known['delay_hypotheses'])
            entry['fixed_parameter_homogeneous_schur_verified']=(entry['nonempty_parameter_witness_verified'] and
                all(h['homogeneous_schur_verified'] for h in entry['hypotheses']))
            report['channels'].append(entry)
        report['verified_schur_channels']=[c['channel'] for c in report['channels'] if c['fixed_parameter_homogeneous_schur_verified']]
        report['status']='audit_completed'
    except Exception as error:
        report['reason']=str(error)
    (args.report_dir/'validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='channels'},indent=2))
    return 0 if report['status']=='audit_completed' else 1


if __name__=='__main__':
    raise SystemExit(main())
