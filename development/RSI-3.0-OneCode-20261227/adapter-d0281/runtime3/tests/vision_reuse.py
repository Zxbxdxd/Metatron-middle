"""Operator-requested A4 health test. No cameras, images or inference."""
import sys
from pathlib import Path
import json
import os
import tempfile
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import aligned
import resident_vision as v

if __name__=="__main__":
    os.umask(0o077)
    from main import toolkit_identity,HERE
    from planning import check_assets
    aligned.site.verify_list(HERE/"runtime.sha256")
    toolkit_identity()
    check_assets()
    aligned.assets.resolve()
    root = Path(tempfile.mkdtemp(prefix="chair3-resident-vision-",dir=aligned.site.ROOT/"data/hardware"))
    print(root)
    start = v.control("start")
    observations = []
    for i in range(2):
        out = root/str(i)
        out.mkdir()
        resource = v.read()
        assert resource["available"] and resource["resident"]["workers"] == start["workers"]
        with v.Once(out) as session:
            assert session.boot["workers"]==start["workers"] and session.proc.poll() is None
            assert session.boot["reused"] and not session.used
        assert session.closed["exposures"]==0 and session.proc.returncode==0
        observations.append(dict(seconds=session.boot["launch_wall_s"],scope=session.scope))
    end = v.control("status")
    assert end["session_count"]==start["session_count"]+2 and start["frame_count"]==end["frame_count"]
    assert start["pid"]==end["pid"] and not end["busy"] and observations[0]["scope"]!=observations[1]["scope"]
    result = dict(pid=end["pid"],workers=end["workers"],version=end["version"],frames=0,leases=observations)
    aligned.site.save(root/"receipt.json",result)
    print(json.dumps(result))

