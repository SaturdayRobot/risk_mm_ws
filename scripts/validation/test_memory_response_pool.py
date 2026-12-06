#!/usr/bin/env python3
"""Audit pooled frozen-model holdouts with reversible owner namespacing."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time
import yaml


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', type=Path, required=True)
    parser.add_argument('--sessions', type=Path, nargs='+', required=True)
    parser.add_argument('--owners', required=True)
    parser.add_argument('--report-dir', type=Path, required=True)
    args = parser.parse_args()
    args.report_dir.mkdir(parents=True, exist_ok=False)
    ws = Path(__file__).resolve().parents[2]
    exe = ws/'install/risk_mm_runtime/lib/risk_mm_runtime/memory_identification'
    report = {'status': 'failed', 'scope': 'additional pooled empirical audit; individual insufficient-sample reports remain failed',
              'whole_body_confirmed': False, 'automatic_switch_permission': False, 'sources': []}
    begin = time.monotonic()
    try:
        calibration = json.loads((args.calibration/'validation.json').read_text())
        model = args.calibration/'response_model.yaml'
        assert calibration['status'] == 'calibrated_empirical'
        assert calibration['model_sha256'] == digest(model), 'frozen model changed'
        assert calibration['executable_sha256'] == digest(exe), 'frozen identifier changed'
        report['frozen_model_sha256'] = digest(model)
        report['frozen_identifier_sha256'] = digest(exe)
        source_folder = Path(calibration['session_report_dir'])
        train_identity = json.loads((source_folder/'inputs/code_identity.json').read_text())['installed_executables']
        report['runtime_executables_sha256'] = train_identity
        assert len(train_identity) >= 8
        expected = args.owners.split(',')
        owners = []
        seen = set()
        pool = args.report_dir/'derived';pool.mkdir()
        lines = 0
        with (pool/'actuator_response.jsonl').open('x') as derived, (pool/'source_lines.jsonl').open('x') as mapping:
            for index, path in enumerate(args.sessions, 1):
                session = json.loads(path.read_text())
                folder = Path(session['report_dir']).resolve()
                assert folder not in seen and folder != source_folder.resolve(), 'source session duplicated or overlaps training'
                seen.add(folder)
                assert session['acquisition_started_wall_s'] > calibration['frozen_wall_s'], 'holdout predates freeze'
                identity = json.loads((folder/'inputs/code_identity.json').read_text())['installed_executables']
                assert identity == train_identity, 'runtime control version differs'
                raw_path = folder/'actuator_response.jsonl'
                raw = raw_path.read_bytes();assert raw.endswith(b'\n'), 'partial source row'
                source = {'session': str(path.resolve()), 'log': str(raw_path),
                          'log_sha256': hashlib.sha256(raw).hexdigest(), 'owners': {}}
                aliases = {owner: f'pool{index:02d}__{owner}' for owner in expected}
                for owner, alias in aliases.items():
                    execution = folder/'arm_first'/owner/'execution.yaml'
                    planning = folder/'arm_first'/owner/'planning.yaml'
                    record = yaml.safe_load(execution.read_text())
                    assert record.get('execution_completed') and record.get('success'), 'incomplete source execution'
                    target = pool/'arm_first'/alias;target.mkdir(parents=True)
                    (target/'execution.yaml').symlink_to(execution)
                    (target/'planning.yaml').symlink_to(planning)
                    source['owners'][owner] = {'alias': alias, 'execution_sha256': digest(execution),
                                              'planning_sha256': digest(planning)}
                    owners.append(alias)
                for original_line, line in enumerate(raw.splitlines(), 1):
                    record = json.loads(line)
                    if record['owner_plan'] not in aliases:
                        continue
                    original_owner = record['owner_plan']
                    record['owner_plan'] = aliases[original_owner]
                    encoded = json.dumps(record, separators=(',', ':'))
                    replay = json.loads(encoded);replay['owner_plan'] = original_owner
                    assert replay == json.loads(line), 'derivation changed values'
                    derived.write(encoded+'\n');lines += 1
                    mapping.write(json.dumps({'derived_line': lines, 'source_file': str(raw_path),
                                              'source_line': original_line, 'owner': original_owner})+'\n')
                report['sources'].append(source)
        output = args.report_dir/'response_model.yaml'
        result = subprocess.run([str(exe), '--validate', str(model), str(pool/'actuator_response.jsonl'),
                                 ','.join(owners), str(output)], capture_output=True, text=True, timeout=120)
        (args.report_dir/'actual.log').write_text(result.stdout+result.stderr)
        report['exit_code'] = result.returncode
        assert result.returncode in (0, 2), result.stderr
        audit = yaml.safe_load(output.read_text())
        report['status'] = audit['status']
        report['pooled_pairs'] = audit['holdout']['accepted_pairs']
        for key in ('frozen_box_covered_channels', 'frozen_point_covered_channels', 'feedback_not_rejected_channels'):
            report[key] = audit[key]
        report['derived_rows'] = lines
        report['derived_log_sha256'] = digest(pool/'actuator_response.jsonl')
        report['source_line_mapping_sha256'] = digest(pool/'source_lines.jsonl')
        report['result_sha256'] = digest(output)
    except Exception as error:
        report['reason'] = str(error)
    report['wall_s'] = time.monotonic()-begin
    (args.report_dir/'validation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ('sources', 'runtime_executables_sha256')}, indent=2))
    return 0 if report['status'] == 'passed_empirical_outer_coverage' else 2 if report['status'] == 'model_mismatch_detected' else 1


if __name__ == '__main__':
    raise SystemExit(main())
