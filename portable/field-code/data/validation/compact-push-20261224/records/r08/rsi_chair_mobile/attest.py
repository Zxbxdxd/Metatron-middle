"""Verify imported modules, including the source subset above the parent runtime."""
from pathlib import Path
import sys

from rsi_sim2real.gpu0_bridge import require
from rsi_sim2real.io import sha, save


def record(source, release, out):
    # Check *loaded* filenames as well as bytes. Unused task modules need
    # not be imported and must never be executed for attestation alone.
    from rsi_sim2real import direct_pose
    required = {"planted_host", "rsi_sim2real.native_plant", "rsi_sim2real.minimal",
                "rsi_sim2real.tracking", "rsi_sim2real.metatron_runtime",
                "rsi_sim2real.metatron_walk", "rsi_sim2real.direct_pose",
                "rsi_sim2real.compact_approach", "rsi_sim2real.free_arm_arrival",
                "rsi_cola.motion", "rsi_cola.walk"}
    if 'rsi_demo1222.worker' in sys.modules:
        required.update({'rsi_demo1222.worker', 'rsi_demo1222.dual'})
    else:
        required.add('rsi_chair_mobile.simulation')
    seen = {}
    for rel, digest in release['files'].items():
        if not rel.endswith('.py'):
            continue
        name = rel[:-3].replace('/', '.').removesuffix('.__init__')
        module = sys.modules.get(name)
        if module is None:
            continue
        file = Path(module.__file__).resolve()
        require(file == source/rel and sha(file) == digest, 'unsealed import: ' + name)
        seen[name] = dict(path=str(file), sha256=digest)
    require(required <= seen.keys(), 'missing sealed control module')
    require('rsi_sim2real.paired_drive' not in sys.modules, 'obsolete paired driver')
    save(out/'control-imports.json', seen)
