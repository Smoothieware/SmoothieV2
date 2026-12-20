"""Apply every locked middleware patch (microros/sources.lock.yaml) to the
unpacked source workspace. Runs inside library-gcc10.sh, from the workspace
root, with this file, check_sources.py, sources.lock.yaml and microros/patches
in the job root. Each base tree and each result is checked against the lock."""
import json
from pathlib import Path
import subprocess
import check_sources

root = Path(__file__).resolve().parent
workspace = Path.cwd()
lock = json.loads((root / 'sources.lock.yaml').read_text())
work = workspace / 'candidate-patch-work'
work.mkdir()
for dependency in lock['dependencies']:
    patches = dependency.get('patches') or []
    if not patches:
        continue
    name = dependency['name']
    base = workspace / dependency['path']
    if check_sources.digest_tree(base) != dependency['source_tree_sha256']:
        raise RuntimeError('unexpected patch base source: ' + name)
    if any(entry.get('qualification') != 'locked' for entry in patches):
        raise RuntimeError('unlocked patch in the lock: ' + name)
    result = check_sources.verify_patch_chain(base, root, patches, work)
    for entry in patches:
        subprocess.run(['git', 'apply', '--no-index', str(root / entry['path'])], cwd=base, check=True)
    if check_sources.digest_tree(base) != result:
        raise RuntimeError('applied tree differs from the verified patch chain: ' + name)
    print(json.dumps({'type': 'progress', 'dependency': name, 'patches': len(patches), 'result': result}), flush=True)
