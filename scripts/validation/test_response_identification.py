#!/usr/bin/env python3
"""Run the installed C++ response model against separately owned actual trials."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time
import yaml


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--train-session', type=Path, required=True)
    p.add_argument('--holdout-session', type=Path, required=True)
    p.add_argument('--train-owner', required=True)
    p.add_argument('--holdout-owner', required=True)
    p.add_argument('--report-dir', type=Path, required=True)
    p.add_argument('--scope', choices=('all', 'fixed_base'), default='all')
    args = p.parse_args()
    ws = Path(__file__).resolve().parents[2]
    exe = ws/'install/risk_mm_runtime/lib/risk_mm_runtime/response_identification'
    args.report_dir.mkdir(parents=True, exist_ok=False)
    report = {'status': 'failed', 'scope': __doc__, 'continuous_safety_claim': False}
    started = time.monotonic()
    def run(command, name):
        result = subprocess.run([str(v) for v in command], capture_output=True, text=True, timeout=120)
        (args.report_dir/(name+'.log')).write_text(result.stdout+result.stderr)
        report[name+'_exit_code'] = result.returncode
        return result
    try:
        report['executable_sha256'] = hashlib.sha256(exe.read_bytes()).hexdigest()
        check = run([exe, '--self-test'], 'synthetic')
        assert check.returncode == 0, check.stderr
        report['synthetic'] = json.loads(check.stdout)
        logs = []
        for name, session, owner in [('training', args.train_session, args.train_owner),
                                     ('holdout', args.holdout_session, args.holdout_owner)]:
            data = json.loads(session.read_text())
            assert data.get('record_response'), 'response recording was not enabled'
            folder = Path(data['report_dir'])
            log = folder/'actuator_response.jsonl'
            execution_sources = {}
            # Completed execution is essential; plan generation is not calibration.
            for token in owner.split(','):
                candidates = [folder/'arm_first'/token/'execution.yaml', folder/'coupled'/token/'execution.yaml']
                records = [yaml.safe_load(path.read_text()) for path in candidates if path.exists()]
                assert any(r.get('execution_completed') and r.get('success') for r in records), 'owner lacks completed execution: '+token
                for path in candidates:
                    if path.exists():
                        execution_sources[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
            report[name] = {'session': str(session), 'owner': owner, 'log': str(log),
                            'log_sha256': hashlib.sha256(log.read_bytes()).hexdigest(),
                            'execution_sources_sha256': execution_sources}
            logs.append(log)
        model_file = args.report_dir/'response_model.yaml'
        fitted = run([exe, *logs, args.train_owner, args.holdout_owner, model_file, args.scope], 'actual')
        assert fitted.returncode in (0, 2), fitted.stderr
        model = yaml.safe_load(model_file.read_text())
        report['model_report'] = str(model_file)
        report['status'] = model['status']
        report['holdout_covered_channels'] = model['holdout_covered_channels']
        report['feedback_consistent_channels'] = model['feedback_consistent_channels']
        report['excited_channels'] = model['excited_channels']
    except Exception as error:
        report['reason'] = str(error)
    report['wall_s'] = time.monotonic()-started
    (args.report_dir/'validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['status'] == 'passed_empirical_holdout' else 2 if report['status'] == 'model_mismatch_detected' else 1


if __name__ == '__main__':
    raise SystemExit(main())
