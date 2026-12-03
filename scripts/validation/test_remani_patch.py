#!/usr/bin/env python3
"""Reconstruct the REMANI port in memory; never patch third_party or source."""
import argparse
import hashlib
import json
from pathlib import Path
import re


def verify(root):
    upstream = root / 'third_party/remani_original'
    locked = json.loads((upstream / 'UPSTREAM.json').read_text())['files']
    content = (root / 'docs/remani_ros2.patch').read_text()
    headers = list(re.finditer(r'^--- ([^\n]+)\n\+\+\+ ([^\n]+)\n', content, re.M))
    if not headers:
        raise ValueError('patch contains no files')
    targets = set()
    checked = []
    for number, header in enumerate(headers):
        old, new = header.groups()
        if new in targets:
            raise ValueError('duplicate patch target: ' + new)
        targets.add(new)
        target = root / new
        if not any(target.is_relative_to(base) for base in (root/'src/planning',root/'src/perception/plan_env')):
            raise ValueError('unexpected patch target: ' + new)
        if old != '/dev/null':
            relative = old.removeprefix('third_party/remani_original/')
            original = (upstream / relative).read_bytes()
            if hashlib.sha256(original).hexdigest() != locked[relative]:
                raise ValueError('locked original differs: ' + relative)
            lines = original.decode().splitlines(keepends=True)
        else:
            lines = []
        end = headers[number + 1].start() if number + 1 < len(headers) else len(content)
        patch = content[header.end():end].splitlines(keepends=True)
        output, cursor, index = [], 0, 0
        while index < len(patch):
            line = patch[index]
            if not line.strip():
                index += 1
                continue
            hunk = re.match(r'^@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@', line)
            if not hunk:
                raise ValueError('invalid hunk in ' + new + ': ' + line.rstrip())
            old_start, old_count, _, new_count = hunk.groups()
            old_count = int(old_count) if old_count is not None else 1
            new_count = int(new_count) if new_count is not None else 1
            start = int(old_start) - (1 if old_count else 0)
            if start < cursor:
                raise ValueError('overlapping hunks: ' + new)
            output.extend(lines[cursor:start])
            cursor, consumed, produced = start, 0, 0
            index += 1
            while index < len(patch) and not patch[index].startswith('@@ '):
                entry = patch[index]
                if not entry or entry[0] not in ' +-':
                    if not entry.strip():
                        index += 1
                        continue
                    raise ValueError('invalid patch line: ' + repr(entry))
                kind, value = entry[0], entry[1:]
                if index + 1 < len(patch) and patch[index + 1].startswith('\\ No newline'):
                    value = value.removesuffix('\n')
                    index += 1
                if kind in ' -':
                    if cursor >= len(lines) or lines[cursor] != value:
                        raise ValueError('original hunk mismatch: ' + new + ':' + str(cursor + 1))
                    cursor += 1
                    consumed += 1
                if kind in ' +':
                    output.append(value)
                    produced += 1
                index += 1
            if consumed != old_count or produced != new_count:
                raise ValueError('hunk counts differ: ' + new)
        output.extend(lines[cursor:])
        rebuilt = ''.join(output).encode()
        if rebuilt != target.read_bytes():
            raise ValueError('patch does not reproduce current source: ' + new)
        checked.append({'source': new, 'sha256': hashlib.sha256(rebuilt).hexdigest()})
    for package in ('path_searching', 'traj_opt', 'traj_utils', 'plan_env'):
        directory = root / ('src/perception' if package=='plan_env' else 'src/planning') / package
        for source in directory.rglob('*'):
            if source.suffix not in ('.cpp', '.h', '.hpp'):
                continue
            relative = Path(package)/source.relative_to(directory)
            original = upstream / 'remani_planner' / relative
            changed = not original.exists() or original.read_bytes() != source.read_bytes()
            if changed and str(source.relative_to(root)) not in targets:
                raise ValueError('changed port source missing from patch: ' + str(relative))
    return checked


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-file', type=Path, required=True)
    args = parser.parse_args()
    report = {'status': 'failed', 'scope': 'read-only locked-source and in-memory patch reconstruction'}
    try:
        report['files'] = verify(Path(__file__).resolve().parents[2])
        report['status'] = 'passed'
    except (ValueError, KeyError, OSError) as error:
        report['reason'] = str(error)
    args.report_file.parent.mkdir(parents=True, exist_ok=True)
    args.report_file.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
