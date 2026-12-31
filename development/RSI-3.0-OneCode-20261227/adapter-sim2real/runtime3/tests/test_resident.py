"""Hermetic lifecycle and message checks. No SSH, G1, DDS, image or GPU calls."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import socket
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import resident_ipc as ipc
VERSION = "test"


class Worker:
    tainted = False
    def alive(self):
        return True

    def status(self):
        return dict(test_only=True)

    def accept(self,req):
        ipc.check(req.get("scope")=="unit","bad_scope")

    def use(self,conn,request):
        msg,data = ipc.receive(conn,32)
        ipc.send(conn,msg,data)


def serve_tmp():
    root = Path.cwd()
    if root.parent!=Path(tempfile.gettempdir()) or not root.name.startswith("rsi3-ipc-test-"):
        raise ValueError("private_test_scope")
    with ipc.daemon_lock(root):
        ipc.serve(root,VERSION,Worker())


class TestLifecycle(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="rsi3-ipc-test-")
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        # These sample services die inside the test runner's lifetime. Retain
        # their handles and reap after stop, unlike the detached production CLI.
        launch = ipc.sp.Popen
        def tracked(*args,**kwargs):
            child=launch(*args,**kwargs)
            self.children.append(child)
            return child
        self.children=[]
        patcher=patch.object(ipc.sp,"Popen",tracked)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.addCleanup(self.wait_children)
        self.addCleanup(ipc.stop,self.path,VERSION)

    def wait_children(self):
        for p in self.children:
            self.assertEqual(p.wait(timeout=5),0)

    def start(self):
        return ipc.spawn(self.path,VERSION,Path(__file__).resolve(),8)

    def test_concurrent_starts(self):
        with ThreadPoolExecutor(max_workers=3) as pool:
            results = list(pool.map(lambda n:self.start(),range(3)))
        self.assertEqual(len(set(x["pid"] for x in results)),1)
        self.assertEqual(sum(x["reused"] for x in results),2)
        self.assertEqual((self.path/"service.sock").stat().st_mode & 0o777,0o600)
        self.assertEqual(ipc.stop(self.path,VERSION)["stopped_pid"],results[0]["pid"])
        self.assertFalse(ipc.control(self.path,VERSION)["running"])

    def test_busy(self):
        self.start()
        chan,_=ipc.connect(self.path,VERSION,"lease",scope="unit")
        with chan:
            self.assertTrue(ipc.control(self.path,VERSION)["busy"])
            with self.assertRaisesRegex(RuntimeError,"in_use"):
                ipc.stop(self.path,VERSION)
            with self.assertRaisesRegex(RuntimeError,"in_use"):
                ipc.connect(self.path,VERSION,"lease",scope="unit")
            ipc.send(chan,dict(n=9),b"fresh")
            self.assertEqual(ipc.receive(chan,32),({"n":9},b"fresh"))
        for _ in range(100):
            if not ipc.control(self.path,VERSION)["busy"]:
                break
            time.sleep(.01)
        self.assertFalse(ipc.control(self.path,VERSION)["busy"])

    def test_version_and_scope(self):
        self.start()
        with self.assertRaisesRegex(RuntimeError,"version_or_op"):
            ipc.control(self.path,"other-release")
        with self.assertRaisesRegex(RuntimeError,"bad_scope"):
            ipc.connect(self.path,VERSION,"lease",scope="invalid")

    def test_stale_endpoint(self):
        with socket.socket(socket.AF_UNIX) as s:
            s.bind(str(self.path/"service.sock"))
        self.assertFalse(self.start()["reused"])
        self.assertTrue(self.start()["reused"])

    def test_size(self):
        a,b=socket.socketpair()
        with a,b:
            ipc.send(a,{"message":1},b"excess")
            with self.assertRaisesRegex(RuntimeError,"size"):
                ipc.receive(b,1)


if __name__=="__main__":
    if sys.argv[1:]==["_serve"]:
        serve_tmp()
    else:
        unittest.main()

