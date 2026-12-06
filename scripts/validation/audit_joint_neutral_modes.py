#!/usr/bin/env python3
"""Check specified position-shift neutral modes over joint response strips."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from scipy.optimize import linprog
import yaml

from audit_memory_parameter_feasibility import interval_product, interval_sum, zero_gain_separation


def feasible_zero_column(X, target, epsilon, prior):
    """The specified coefficient is first; every other coefficient stays free."""
    dimension = len(prior)
    bounds = [(0., 0.), *prior[1:]]
    A = np.vstack((X, -X))
    b = np.r_[target+epsilon, -target+epsilon]
    solution = linprog([*[0.]*dimension, -1.],
                       A_ub=np.column_stack((A, np.ones(len(b)))), b_ub=b,
                       bounds=[*bounds, (0., epsilon)], method='highs')
    result = {'solver_status': int(solution.status), 'direct_witness_verified': False}
    if not solution.success:
        return result
    theta = solution.x[:dimension]
    errors = []
    for features, observed in zip(X, target):
        image = interval_sum(interval_product((float(x),)*2, (float(p),)*2)
                             for x, p in zip(features, theta))
        residual = interval_sum([image, (-float(observed),)*2])
        errors.append(max(abs(residual[0]), abs(residual[1])))
    maximum = max(errors)
    result.update(parameters=theta.tolist(), maximum_residual_outward=maximum,
                  epsilon=epsilon, proposed_interior_slack=float(solution.x[dimension]),
                  direct_witness_verified=bool(all(lo <= v <= hi for v, (lo, hi) in zip(theta, bounds))
                                              and theta[0] == 0. and maximum <= epsilon))
    return result


def analytic_checks():
    state = np.array([[x,y,1.] for x in [-.7,-.2,.3,.8] for y in [-.6,-.1,.4]])
    prior = [(-1.,1.),(-1.,1.),(-.1,.1)]
    restored = -.2*state[:,0]
    excluded = zero_gain_separation(state, restored, 1e-5, prior)
    assert excluded['verified'], 'independent restoring row was not separated'
    neutral = .05*state[:,1]
    witness = feasible_zero_column(state, neutral, 1e-5, prior)
    assert witness['direct_witness_verified'], 'known neutral row was rejected'
    transition = np.eye(2)+np.array([[0.,.05],[0.,-.3]])
    assert np.array_equal(transition@np.array([1.,0.]), np.array([1.,0.]))
    assert max(abs(np.linalg.eigvals(transition))) == 1.
    return {'restoring_row_zero_column_excluded': True,
            'known_neutral_row_witness_verified': True,
            'independent_unit_eigenvalue_check': True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--report-dir', type=Path, required=True)
    args = parser.parse_args()
    args.report_dir.mkdir(parents=True, exist_ok=False)
    begin = time.monotonic()
    report = {'status':'failed', 'whole_body_confirmed':False, 'automatic_switch_permission':False,
              'scope':'specified Ae_j=e_j position directions in the declared constant-H affine parameter family; not a full stability or finite-wait certificate',
              'position_directions':[]}
    try:
        report['analytic_checks'] = analytic_checks()
        report['model_sha256'] = hashlib.sha256(args.model.read_bytes()).hexdigest()
        report['script_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        report['interval_helper_sha256'] = hashlib.sha256(Path(__file__).with_name('audit_memory_parameter_feasibility.py').read_bytes()).hexdigest()
        model = yaml.load(args.model.read_text(), Loader=yaml.CSafeLoader)
        assert model['status'] == 'calibrated_empirical_joint_state'
        assert model['scope'] == 'joint_qv_effort_constant_stow_2ms'
        n = model['dimensions']
        assert n == 18
        observations = model['calibration_transitions']
        current = np.array([row['current'] for row in observations])
        following = np.array([row['next'] for row in observations])
        target = following-current
        X = np.column_stack((current, np.ones(len(current))))
        prior = [tuple(model['coefficient_prior'])]*n+[tuple(model['bias_prior'])]
        epsilon = np.array(model['epsilon_normalized'])
        outer = model['calibrated_outer_boxes']
        for position in range(6):
            order = [position]+[i for i in range(n+1) if i != position]
            reordered = X[:,order]
            bounds = [prior[i] for i in order]
            result = {'joint':position+1, 'checked_rows':[], 'verified_neutral_mode_compatible':False,
                      'specified_neutral_mode_excluded':False}
            # An excluding row suffices. Try its own effort and position first.
            row_order = [position+12,position]+[j for j in range(n) if j not in (position+12,position)]
            witnesses = {}
            for j in row_order:
                check = feasible_zero_column(reordered, target[:,j], float(epsilon[j]), bounds)
                row = {'state_row':j, 'zero_column_witness':check}
                if check['direct_witness_verified']:
                    theta = np.zeros(n+1)
                    theta[order] = check['parameters']
                    assert all(lo <= value <= hi for value,(lo,hi) in zip(theta,outer[j])), 'feasible witness escaped C++ outer box'
                    witnesses[j] = theta.tolist()
                else:
                    row['separation'] = zero_gain_separation(reordered, target[:,j], float(epsilon[j]), bounds)
                    if row['separation']['verified']:
                        result['specified_neutral_mode_excluded'] = True
                        result['excluding_state_row'] = j
                result['checked_rows'].append(row)
                if result['specified_neutral_mode_excluded']:
                    break
            if len(witnesses) == n:
                matrix = np.array([witnesses[j] for j in range(n)])
                assert np.all(matrix[:,position] == 0.)
                result['verified_neutral_mode_compatible'] = True
                result['verified_delta_parameters'] = matrix.tolist()
                result['identity'] = 'D[:,j]=0 implies (I+D)e_j=e_j; bias does not enter this homogeneous identity'
            report['position_directions'].append(result)
        report['verified_compatible_position_directions'] = [r['joint'] for r in report['position_directions'] if r['verified_neutral_mode_compatible']]
        report['verified_excluded_position_directions'] = [r['joint'] for r in report['position_directions'] if r['specified_neutral_mode_excluded']]
        report['unconfirmed_position_directions'] = [r['joint'] for r in report['position_directions'] if not r['verified_neutral_mode_compatible'] and not r['specified_neutral_mode_excluded']]
        report['interpretation'] = 'Row witnesses and separating multipliers are checked independently. Excluding these six coordinate modes does not exclude other unstable eigenvectors; allowing a mode does not prove failure of a finite 0.2 s wait or of the physical plant.'
        report['status'] = 'audit_completed'
    except Exception as error:
        report['reason'] = str(error)
    report['wall_s'] = time.monotonic()-begin
    (args.report_dir/'validation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k != 'position_directions'}, indent=2))
    return 0 if report['status'] == 'audit_completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
