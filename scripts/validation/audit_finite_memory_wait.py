#!/usr/bin/env python3
"""Exactly check finite constant-reference counterexamples from calibrated strips."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--parameter-audit', type=Path, required=True)
    parser.add_argument('--report-dir', type=Path, required=True)
    parser.add_argument('--steps', type=int, default=10)
    args = parser.parse_args()
    args.report_dir.mkdir(parents=True, exist_ok=False)
    report = {'status': 'failed', 'whole_body_confirmed': False,
              'automatic_switch_permission': False, 'steps': args.steps,
              'position_radius_rad': .03, 'witnesses': [],
              'scope': 'exact rational checks of frozen IEEE regression coefficients and constant-input finite trajectories; empirical noise assumption retained'}
    try:
        assert 0 < args.steps <= 1000
        model = yaml.safe_load(args.model.read_text())
        audit = json.loads(args.parameter_audit.read_text())
        report['model_sha256'] = hashlib.sha256(args.model.read_bytes()).hexdigest()
        assert report['model_sha256'] == audit['model_sha256'], 'parameter audit model differs'
        assert audit['status'] == 'audit_completed'
        for channel, parameter_audit in zip(model['channels'][:6], audit['channels'][:6]):
            assert channel['channel'] == parameter_audit['channel']
            epsilon = F(channel['epsilon_frozen'])
            for hypothesis in parameter_audit['delay_hypotheses']:
                point = hypothesis['zero_alpha']
                if not point['direct_witness_verified']:
                    continue
                theta = list(map(F, point['parameters']))
                delay = hypothesis['delay']
                assert theta[0] == 0
                assert all(F(lo) <= value <= F(hi) for value, (lo, hi) in zip(theta, channel['prior']))
                maximum = F(0)
                for y, previous, following, inputs in channel['calibration_transitions']:
                    phi = [F(inputs[delay]-y), F(y-previous), F(1)]
                    if len(theta) == 4:
                        phi.append(F(inputs[delay]-inputs[delay+1]))
                    residual = abs(sum(p*t for p, t in zip(phi, theta))-F(following-y))
                    assert residual <= epsilon, 'proposed point violates exact strip'
                    maximum = max(maximum, residual)
                _, gamma, bias = theta[:3]
                noise = epsilon if bias >= 0 else -epsilon
                position = increment = F(0)
                trace = []
                first_escape = None
                for step in range(1, args.steps+1):
                    increment = gamma*increment+bias+noise
                    position += increment
                    trace.append({'step': step, 'position_error': float(position),
                                  'increment': float(increment)})
                    if first_escape is None and abs(position) > F(.03):
                        first_escape = step
                    # Check the summed identity with zero input history and
                    # initial state. This holds for either three/four parameters.
                    assert (1-gamma)*position == step*(bias+noise)-gamma*increment
                report['witnesses'].append({'channel': channel['channel'], 'delay': delay,
                    'parameters': point['parameters'], 'maximum_exact_strip_residual': float(maximum),
                    'epsilon': float(epsilon), 'constant_noise': float(noise),
                    'input_history_and_future': 'constant reference, centered input zero',
                    'initial_position_and_increment': [0., 0.],
                    'exact_strip_verified': True, 'summed_identity_verified': True,
                    'first_position_escape_step': first_escape, 'trace': trace})
        assert report['witnesses'], 'no feasible proposed counterexample points'
        report['constant_input_candidate_refuted_channels'] = sorted({w['channel'] for w in report['witnesses']
                                                                     if w['first_position_escape_step'] is not None})
        report['status'] = 'counterexample_audit_completed'
        report['interpretation'] = 'Refutes this constant-input candidate under the declared model; does not refute all finite feedback policies or physical robot holding.'
    except Exception as error:
        report['reason'] = str(error)
    (args.report_dir/'validation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'witnesses'}, indent=2))
    return 0 if report['status'] == 'counterexample_audit_completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
