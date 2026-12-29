"""Local temporary files and returned historical receipts only. No field processes."""
import contextlib
import fcntl
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE))
import run_custody as custody
from station import audit


class Custody(unittest.TestCase):
    def setUp(self):
        dest=tempfile.TemporaryDirectory()
        self.addCleanup(dest.cleanup)
        self.base=root=Path(dest.name)
        self.gpu=root/"gpu.lock"
        self.gpu.touch()
        self.marker=root/"g0001-owner-unreconciled"
        self.run=root/"chair3-preflight-s0-temp"
        self.run.mkdir()
        self.record={"events":[],"gpu_lock_identity":[self.gpu.stat().st_dev,self.gpu.stat().st_ino]}

    @contextlib.contextmanager
    def active(self):
        with contextlib.ExitStack() as stack:
            with self.gpu.open("rb") as f:
                fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
                custody.start(stack,self.marker,self.gpu,self.run,self.record)
                self.assertTrue(self.marker.is_file())
                yield f

    def clean(self,reason="operator_exit"):
        self.record.update(write_audit_complete=True,audit=dict(verified=True),
             native=dict(unknown=False,reason=reason,key_X_ns=1,body_attempts=120,damping_attempts=20,damping_returned=20))

    def test_normal(self):
        with self.active():self.clean()
        self.assertFalse(self.marker.exists())
        self.assertTrue((self.run/"intent.closed").exists())
        self.assertFalse(self.record["handover_review_required"])

    def test_zero_outputs(self):
        with self.active():
            self.clean("operator_cancel")
            self.record["native"].update(body_attempts=0,damping_attempts=0,damping_returned=0)
        self.assertFalse(self.marker.exists())
        self.assertFalse(self.record["handover_review_required"])

    def test_failure_does_not_return_success(self):
        with self.assertRaisesRegex(RuntimeError,"fault"):
            with self.active():
                self.record["native"]=dict(reason="late",unknown=True)
                raise RuntimeError("fault")
        self.assertFalse(self.marker.exists())
        self.assertTrue(self.record["handover_review_required"])
        self.assertTrue((self.run/"intent.ended").exists())
        pending=self.run/"next-start-review.json"
        with patch.dict(os.environ,{},clear=True),patch("termios.tcflush"),patch("builtins.input",side_effect=["","C"]):
            with self.assertRaisesRegex(ValueError,"handover_not_confirmed"):
                custody.check_previous(self.base,self.record,lambda:True)
            self.assertTrue(pending.exists())
            custody.check_previous(self.base,self.record,lambda:True)
            self.assertFalse(pending.exists())
        self.assertTrue(json.loads((self.run/"run-end.json").read_text())["delivery_unknown"])

    def test_incomplete_damping(self):
        with self.active():
            self.clean("timeout")
            self.record['native'].update(damping_returned=0,damping_attempts=0)
        self.assertTrue(self.record["handover_review_required"])
        self.assertFalse(self.marker.exists())

    def test_child_still_holds_flock(self):
        with self.assertRaisesRegex(RuntimeError,"native_exit_not_confirmed"):
            with self.active() as f:
                copy=os.dup(f.fileno())
        self.assertTrue(self.marker.exists())
        os.close(copy)
        with self.assertRaisesRegex(RuntimeError,"marker_owner_alive"):
            custody.collect_abandoned(self.marker,self.gpu,self.record)
        self.assertTrue(self.marker.exists())
        with patch("os.kill",side_effect=ProcessLookupError):
            custody.collect_abandoned(self.marker,self.gpu,self.record)
        self.assertFalse(self.marker.exists())
        self.assertTrue((self.run/"next-start-review.json").exists())

    def test_foreign_owner(self):
        with self.assertRaisesRegex(ValueError,"owner_lock_changed"):
            with self.active():
                self.marker.rename(self.base/"old")
                self.marker.write_text("other\n")
        self.assertEqual(self.marker.read_text(),"other\n")

    def test_parent_dies_after_writing_audit(self):
        with self.assertRaises(OSError):
            with patch.object(Path,"rename",side_effect=OSError("interrupted")):
                with self.active():
                    self.record["native"]=dict(unknown=True,damping_returned=0)
        self.assertTrue(self.marker.exists())
        with patch("os.kill",side_effect=ProcessLookupError):
            custody.collect_abandoned(self.marker,self.gpu,self.record)
        self.assertFalse(self.marker.exists())
        self.assertTrue((self.run/"next-start-review.json").exists())
        self.assertTrue((self.run/"intent.ended").exists())

    def test_prior_records(self):
        for name in ("o1ywnvhj","kascb5c2"):
            path=HERE.parents[3]/"data/hardware"/("chair3-preflight-s0-"+name)
            original=json.loads((path/"native.json").read_bytes())
            row=audit(path,original,True)
            if name=="kascb5c2":
                self.assertFalse(row["verified"])
                self.assertEqual((row["verified_prefix"],row["unknown_tail"]["row"]),(251,252))
                self.assertIsNone(row["unknown_tail"]["proposal_matches"])
                self.assertEqual(row["accepted"],41)
            else:
                self.assertTrue(row["verified"])
                self.assertEqual((row["accepted"],row["holds"],row["damping"]),(549,3574,0))

if __name__=="__main__":
    unittest.main()

