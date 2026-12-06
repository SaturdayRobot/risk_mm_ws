#!/usr/bin/env python3
"""Audit correlated response strips; numerical LP results grant no switch permission."""
import argparse
import json
from pathlib import Path
import time
import hashlib
import numpy as np
from scipy.optimize import linprog
import yaml
import math


def interval_sum(values):
    lo = hi = 0.
    for a, b in values:
        lo = math.nextafter(lo+a, -math.inf)
        hi = math.nextafter(hi+b, math.inf)
    return lo, hi


def interval_product(a, b):
    endpoints = [x*y for x in a for y in b]
    return math.nextafter(min(endpoints), -math.inf), math.nextafter(max(endpoints), math.inf)


def zero_gain_separation(X, target, epsilon, prior):
    """Any nonnegative multiplier can certify a bounded-domain contradiction."""
    # With alpha=0 the remaining coefficients are free. Include box faces so
    # the solver can propose a multiplier even for a bound-induced conflict.
    dimension=len(prior)-1
    A = np.vstack((X[:, 1:], -X[:, 1:], np.eye(dimension), -np.eye(dimension)))
    # Include the C++ strip's 1e-12 numerical protection and round each
    # constraint bound upwards. A certificate for these looser strips also
    # excludes zero gain for the original frozen model.
    positive = [interval_sum([(float(t),)*2, (epsilon,)*2, (1e-12,)*2])[1] for t in target]
    negative = [interval_sum([(-float(t),)*2, (epsilon,)*2, (1e-12,)*2])[1] for t in target]
    b = np.r_[positive, negative, [p[1] for p in prior[1:]], [-p[0] for p in prior[1:]]]
    candidate = linprog(b, A_eq=np.vstack((A.T, np.ones(len(b)))),
                        b_eq=[*[0.]*dimension, 1.], bounds=(0., None), method='highs')
    if not candidate.success:
        return {'verified': False, 'reason': 'no separating multiplier proposed'}
    weights = np.maximum(candidate.x, 0.)
    # Outward arithmetic verifies r.theta >= L > lambda.b >= r.theta.
    # A small nonzero r is handled using the prior instead of assuming the
    # solver equality constraints were solved exactly.
    residual = [interval_sum(interval_product((float(w),)*2, (float(a),)*2)
                             for w, a in zip(weights, A[:, j])) for j in range(dimension)]
    lhs_lower = interval_sum(interval_product(r, tuple(bounds))
                             for r, bounds in zip(residual, prior[1:]))[0]
    rhs_upper = interval_sum(interval_product((float(w),)*2, (float(v),)*2)
                             for w, v in zip(weights, b))[1]
    return {'verified': bool(lhs_lower > rhs_upper), 'lhs_lower': lhs_lower,
            'rhs_upper': rhs_upper, 'residual_intervals': residual,
            'multipliers': [{'constraint_index': i, 'weight': float(w)}
                            for i, w in enumerate(weights) if w > 0],
            'constraint_order': 'positive sample strips, negative sample strips, non-alpha prior upper, non-alpha prior lower'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--report-dir', type=Path, required=True)
    args = parser.parse_args()
    args.report_dir.mkdir(parents=True, exist_ok=False)
    model = yaml.safe_load(args.model.read_text())
    report = {'status': 'failed', 'model': str(args.model),
              'model_sha256': hashlib.sha256(args.model.read_bytes()).hexdigest(),
              'scope': 'offline correlated-strip audit; feasible witnesses checked directly against all calibration strips',
              'whole_body_confirmed': False, 'automatic_switch_permission': False,
              'channels': []}
    started = time.monotonic()
    try:
        for channel in model['channels']:
            data = channel['calibration_transitions']
            epsilon = channel['epsilon_frozen']
            target = np.array([s[2]-s[0] for s in data])
            entry = {'channel': channel['channel'], 'delay_hypotheses': []}
            for hypothesis in channel['calibrated_boxes']:
                delay = hypothesis['delay']
                def features(s):
                    out=[s[3][delay]-s[0], s[0]-s[1], 1.]
                    if model['schema']==2:out.append(s[3][delay]-s[3][delay+1])
                    return out
                X = np.array([features(s) for s in data])
                A = np.vstack((X, -X))
                b = np.r_[target+epsilon, -target+epsilon]
                result = {'delay': delay}
                for name, bounds in [('full', channel['prior']),
                                     ('zero_alpha', [(0., 0.), *channel['prior'][1:]])]:
                    # Maximize a common interior slack so a solver tolerance
                    # cannot turn a boundary violation into an accepted witness.
                    dimension=len(channel['prior'])
                    solution = linprog([*[0.]*dimension, -1.],
                                       A_ub=np.column_stack((A, np.ones(len(b)))),
                                       b_ub=b, bounds=[*bounds, (0., epsilon)], method='highs')
                    row = {'solver_status': int(solution.status), 'solver_message': solution.message,
                           'direct_witness_verified': False}
                    if solution.success:
                        theta = solution.x[:dimension]
                        error = []
                        for features, observed in zip(X, target):
                            image = interval_sum(interval_product((float(x),)*2, (float(p),)*2)
                                                 for x, p in zip(features, theta))
                            residual = interval_sum([image, (-float(observed),)*2])
                            error.append(max(abs(residual[0]), abs(residual[1])))
                        maximum_error = max(error)
                        prior_ok = all(lo <= value <= hi
                                       for value, (lo, hi) in zip(theta, bounds))
                        row['maximum_calibration_residual'] = float(maximum_error)
                        row['epsilon_frozen'] = epsilon
                        # Solver feasibility tolerances can exceed the model
                        # tolerance. Only an independently checked point counts.
                        row['direct_witness_verified'] = bool(prior_ok and maximum_error <= epsilon)
                        row['parameters'] = theta.tolist()
                        row['interior_slack'] = float(solution.x[dimension])
                        if row['direct_witness_verified'] and name == 'zero_alpha':
                            # With two input taps, alpha=0 still permits a
                            # transient response to Delta u. A constant input
                            # removes that term; do not call this trajectory
                            # independent of arbitrary future control.
                            alpha, gamma, bias = theta[:3]
                            noise = epsilon if bias >= 0 else -epsilon
                            y = 0.
                            increment = 0.
                            maximum = 0.
                            escaped = None
                            for k in range(10000):
                                increment = gamma*increment+bias+noise
                                y += increment
                                maximum = max(maximum, abs(y))
                                if abs(y) > .03:
                                    escaped = k+1
                                    break
                            row['constant_noise_witness'] = float(noise)
                            row['local_position_radius'] = .03
                            row['escape_step_from_zero'] = escaped
                            row['position_at_escape_or_end'] = float(y)
                            row['constant_input_escape'] = escaped is not None
                            row['input_independent_escape'] = bool(escaped is not None and (len(theta)==3 or theta[3]==0.))
                            row['bounded_input_invariance_obstruction'] = bool(bias+noise != 0.)
                            row['obstruction_identity'] = '(1-gamma)*(y_N-y_0) = kappa*(u_(N-1-d)-u_(-1-d)) + N*(bias+w) - gamma*(dy_N-dy_0); bounded y,dy,u cannot satisfy this for all N with constant nonzero bias+w'
                    result[name] = row
                if not result['zero_alpha']['direct_witness_verified']:
                    result['zero_alpha_separation'] = zero_gain_separation(X, target, epsilon, channel['prior'])
                entry['delay_hypotheses'].append(result)
            entry['verified_zero_gain_escape'] = any(
                h['zero_alpha'].get('constant_input_escape', False)
                for h in entry['delay_hypotheses'])
            entry['zero_gain_excluded_by_verified_separation'] = all(
                h.get('zero_alpha_separation', {}).get('verified', False)
                for h in entry['delay_hypotheses'])
            report['channels'].append(entry)
        report['verified_zero_gain_escape_channels'] = [
            c['channel'] for c in report['channels'] if c['verified_zero_gain_escape']]
        report['verified_zero_gain_exclusion_channels'] = [
            c['channel'] for c in report['channels'] if c['zero_gain_excluded_by_verified_separation']]
        report['status'] = 'audit_completed'
    except Exception as error:
        report['reason'] = str(error)
    report['wall_s'] = time.monotonic()-started
    (args.report_dir/'validation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'channels'}, indent=2))
    return 0 if report['status'] == 'audit_completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
