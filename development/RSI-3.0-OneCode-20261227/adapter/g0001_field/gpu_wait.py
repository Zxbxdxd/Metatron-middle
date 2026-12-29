"""A bounded, read-only resource wait. Never allocates GPU memory, changes a job or takes a robot lock."""
from pathlib import Path
import sys
import os
import time
sys.path.insert(0,str(Path(__file__).resolve().parent))
from preflight import site, ensure, meta
import a4_gpu3


def wait_gpu(seconds,rows):
    ensure(type(seconds) is int and 0<=seconds<=180,"resource_wait_range")
    end=time.monotonic()+seconds
    while True:
        gpu=a4_gpu3.read()
        rows.append(dict(checked=site.diagnose.taipei(time.time_ns()),**gpu))
        print("A4 GPU",gpu.get("index"),gpu["free_mib"],"MiB 可用，利用率",gpu["utilization"],"%，可见计算进程",
              gpu["active_compute_rows"],flush=True)
        if gpu["available"] or time.monotonic()+10>end:
            return gpu["available"]
        time.sleep(10)


def main():
    ensure(sys.argv[1:]==["--wait-only"],"read-only")
    os.umask(0o077)
    meta.checked()
    out=site.folder()
    print(out,flush=True)
    rows=[]
    try:
        return 0 if wait_gpu(120,rows) else 3
    finally:
        site.save(out/"resource.json",dict(readings=rows,task=meta.TASK,leases=0,jobs=0,robot_connections=0))

if __name__=="__main__":
    raise SystemExit(main())
