"""The ni-vm worker must hold the pinned GCC 10.3 toolchain folder open (its
custody descriptor) for this job, so the scratch reaper cannot remove it
mid-build. Runs as the first command of a dispatched job."""
import json
import os
from pathlib import Path

job = os.environ['NI_BUILD_REMOTE_JOB']
expected = '/data/smoothieware-microros-gcc10/.scratch-reaper'
found = []
for proc in Path('/proc').glob('[0-9]*'):
    try:
        args = (proc / 'cmdline').read_bytes().split(b'\0')
        if b'--server' not in args or job.encode() not in args or not any(a.endswith(b'arm_gcc10_worker.py') for a in args):
            continue
        for fd in (proc / 'fd').iterdir():
            if os.readlink(fd) == expected:
                found.append(int(proc.name))
    except (OSError, PermissionError):
        pass
if len(found) != 1:
    raise RuntimeError('worker does not hold exactly one toolchain custody descriptor: ' + repr(found))
print(json.dumps({'type': 'result', 'check': 'worker_toolchain_custody', 'worker_pid': found[0], 'status': 'passed'}))
