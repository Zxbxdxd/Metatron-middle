"""Local proposal and acknowledgement layout shared by the rig and native lane."""
import struct
from policy import ensure, np

ACK = 32+8*87*4
REQUEST = 8*(6+8*87+12)


def proposal(s,rows,phase=0,index=0,n=0,nonce=0,expires=0,digits=None):
    raw = (struct.pack("<6q",s["seq"],phase,index,n,nonce,expires) + rows.astype("<f8",copy=False).tobytes()
        + (bytes(96) if digits is None else np.asarray(digits,"<f8").tobytes()))
    ensure(len(raw)==REQUEST,"bad_wire_layout")
    return raw
