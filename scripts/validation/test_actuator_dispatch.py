#!/usr/bin/env python3
"""Compile the actuator interface fixture using this workspace's actual link inputs."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir', type=Path, required=True)
    parser.add_argument('--domain', type=int, default=90)
    args = parser.parse_args()
    args.report_dir = args.report_dir.resolve()
    args.report_dir.mkdir(parents=True, exist_ok=False)
    ws = Path(__file__).resolve().parents[2]
    draft = ws/'drafts/predictive_switching_20261205/actuator_dispatch'
    draft.mkdir(parents=True, exist_ok=True)
    source = Path(__file__).parent/'fixtures/actuator_dispatch.cpp'
    report = {'status': 'failed', 'scope': 'synthetic feedback; actuator interface only, no physical or geometric guarantee',
              'domain': args.domain, 'rmw': os.environ.get('RMW_IMPLEMENTATION'),
              'fixture_sha256': hashlib.sha256(source.read_bytes()).hexdigest()}
    started = time.monotonic()
    try:
        assert 0 <= args.domain < 232
        build = ws/'build/mm_bringup'
        flags = {}
        for line in (build/'CMakeFiles/simulation_runtime.dir/flags.make').read_text().splitlines():
            if ' = ' in line:
                key, value = line.split(' = ', 1)
                flags[key] = value
        obj = draft/'actuator_dispatch.o'
        exe = draft/'actuator_dispatch'
        compile_command = ['/usr/bin/c++'] + shlex.split(' '.join(flags[k] for k in ('CXX_DEFINES', 'CXX_INCLUDES', 'CXX_FLAGS')))
        compile_command += ['-c', str(source), '-o', str(obj)]
        link = shlex.split((build/'CMakeFiles/simulation_runtime.dir/link.txt').read_text())
        link[link.index('-o')+1] = str(exe)
        link = [str(obj) if token.endswith('simulation_runtime.cpp.o') else token for token in link]
        report['compile_command'] = compile_command
        report['link_command'] = link
        for label, command in [('compile', compile_command), ('link', link),
                               ('actual', [str(exe)])]:
            with (args.report_dir/(label+'.log')).open('x') as log:
                result = subprocess.run(command, cwd=build,
                                        env=dict(os.environ, ROS_DOMAIN_ID=str(args.domain)),
                                        stdout=log, stderr=subprocess.STDOUT, timeout=45)
            assert result.returncode == 0, label+' failed; see '+label+'.log'
        report['actual'] = json.loads((args.report_dir/'actual.log').read_text().splitlines()[-1])
        report['executable_sha256'] = hashlib.sha256(exe.read_bytes()).hexdigest()
        report['status'] = report['actual']['status']
    except Exception as error:
        report['reason'] = str(error)
    report['wall_s'] = time.monotonic()-started
    (args.report_dir/'validation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
