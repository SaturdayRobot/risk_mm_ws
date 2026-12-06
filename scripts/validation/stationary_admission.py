"""Bounded validation-only waiting before a planning request is accepted."""
import time


def await_stopped_admission(call, wait_stopped, report, kind, topic, request):
    begin = time.monotonic()
    deadline = begin+15.
    attempts = report.setdefault('planning_admission_attempts', [])
    while True:
        remaining = deadline-time.monotonic()
        if remaining <= 0:
            raise TimeoutError('planning admission did not observe a stopped plant within 15s')
        wait_stopped(remaining)
        remaining = deadline-time.monotonic()
        if remaining <= 0:
            raise TimeoutError('planning admission wait budget exhausted')
        result = call(kind, topic, request, timeout_s=remaining)
        attempts.append({'accepted': result.accepted, 'reason': result.reason,
                         'wall_s': time.monotonic()-begin})
        if result.accepted:
            return result
        if result.reason not in ('measured arm stop required','measured base stop required'):
            raise RuntimeError(result.reason)
