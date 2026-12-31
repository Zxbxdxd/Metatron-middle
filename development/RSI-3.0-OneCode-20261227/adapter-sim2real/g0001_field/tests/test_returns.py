"""ABI-only traces with zero targets, zero gains and synthetic timing. No transport."""
import struct
import tempfile
import unittest
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"host"))
from returns import audit,SLOT,TRACE
import numpy as np


class Returns(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.out=Path(tmp.name)
        self.t=10**9
        self.m=dict(schema="g0001-dds-owner/1",operator_S_ns=self.t,body_attempts=16,body_returned=16,
              cycles_complete=2,submission_gap_max_ns=SLOT+20000,damping_returned=20,damping_attempts=20,
              finger_attempts=0,left_returned=0,right_returned=0,grip_authorized=False,unknown=False)
        self.trace=self.out/"submissions.bin"
        self.proposed=self.out/"proposals.bin"
        self.damping=self.out/"damping.bin"
        self.trace.write_bytes(b"".join(self.row(i) for i in range(16)))
        self.proposed.write_bytes(self.proposal(0)+self.proposal(1))
        self.damping.write_bytes(b"".join(self.row(i,True) for i in range(20)))

    def row(self,i,damp=False):
        cycle,sub=divmod(i,8)
        t=self.t+SLOT*(1+i+16*damp)
        cmd=[0.]*58+([8.] if damp else [0.])*29
        h=(2 if damp else 1,2 if damp else cycle,i if damp else sub,0,0,0 if damp else 300+cycle,
             i+355,i,t-4000,t-30000,t-1600000,t-2300000,t-8000000,t,t+5000,t+20000,1)
        return TRACE.pack(*h,*([0.]*87),*cmd,*([0.]*12))

    def proposal(self,k):
        t=self.t+SLOT*(1+8*k)
        basis=struct.pack("<12q",300+k,40,2,t-10000,1,t-20000,t-4000,t-1300000,t-500000,
             t-8000000,t-7200000,2)
        return basis+bytes(136*8)+struct.pack("<6q",300+k,0,0,0,0,0)+bytes((696+12)*8)

    def test_reconcile_all(self):
        a=audit(self.out,self.m)
        self.assertEqual((a["native_substeps_checked"],a["returned_by_dds"],a["damping_returns"]),(16,16,20))
        self.assertFalse(a["publisher_delivery_confirmed"])
        self.assertTrue(a["verified"])
        self.assertIsNone(a["physical_acceptance"])

    def test_wire_mismatch(self):
        data=bytearray(self.trace.read_bytes())
        data[832+6*4]=1
        self.trace.write_bytes(data)
        self.assertRaisesRegex(ValueError,"proposal_wire_mismatch",audit,self.out,self.m)

    def test_truncated_proposal(self):
        self.proposed.write_bytes(self.proposed.read_bytes()[:-3])
        self.assertRaisesRegex(ValueError,"incomplete_trace",audit,self.out,self.m)

    def test_wrong_joint_damping(self):
        data=bytearray(self.damping.read_bytes())
        data[832+4*(58+13)+3]=0
        self.damping.write_bytes(data)
        self.assertRaisesRegex(ValueError,"unexpected_damping",audit,self.out,self.m)

    def test_partial_after_latency(self):
        self.m.update(body_attempts=10,body_returned=10,cycles_complete=1)
        self.proposed.write_bytes(self.proposal(0))
        self.trace.write_bytes(self.trace.read_bytes()[:10*TRACE.size])
        a=audit(self.out,self.m)
        self.assertEqual(a["unconfirmed_proposal_prefix"],2)
        self.assertEqual(a["native_substeps_checked"],8)
        self.assertEqual(a["returned_by_dds"],10)

    def test_body_count_mismatch(self):
        self.assertRaisesRegex(ValueError,"body_receipt_disagreement",audit,self.out,dict(self.m,body_returned=15))

    def test_no_hidden_hand(self):
        self.assertRaisesRegex(ValueError,"unexpected_hand_output",audit,self.out,dict(self.m,finger_attempts=1))

    def test_invalid_delay(self):
        data=bytearray(self.trace.read_bytes())
        struct.pack_into("<q",data,15*8,self.t+2*SLOT)
        self.trace.write_bytes(data)
        self.assertRaisesRegex(ValueError,"invalid_successful_write_time",audit,self.out,self.m)

