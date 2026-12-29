"""Isolated pseudo-terminal checks. No hardware/ROS imports and no physical keyboard."""
import json,os,pty,select,sys,termios,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from result_screen import wait_for_x
import receipt_report as rr

def run(record,*,key=None):
    previous=json.dumps(record,sort_keys=True)
    pid,fd=pty.fork()
    if pid==0:
        try:
            original=termios.tcgetattr(0)
            wait_for_x(record)
            assert original==termios.tcgetattr(0) and previous==json.dumps(record,sort_keys=True)
            print("EXITED",flush=True)
            os._exit(0)
        except BaseException:
            os._exit(1)
    def read_until(marker):
        end=time.monotonic()+3
        data=b''
        while marker not in data:
            assert select.select([fd],[],[],max(0,end-time.monotonic()))[0],data
            data+=os.read(fd,4096)
        return data
    try:
        if key is not None:
            text=read_until("不确认交还。\r\n".encode())
            assert b"EXITED" not in text
            for invalid in (b"S",b"V",b"A",b"G",b"C\n",b"\n",b"\x1b"):
                os.write(fd,invalid)
                if select.select([fd],[],[],.03)[0]:raise AssertionError((invalid,os.read(fd,4096)))
            os.write(fd,key)
        end=read_until(b"EXITED")
        if key is None:assert end.strip()==b"EXITED"
        code=os.waitpid(pid,0)[1]
        pid=None
        assert code==0
    finally:
        os.close(fd)
        if pid is not None:os.waitpid(pid,0)

if __name__=="__main__":
    for key in ("c4p32rty","tvwepfim","201ih1ks","vr8mig9j","_h_9a3nc"):
        r=rr.load(rr.locate(key),"receipt.json",True)
        run(r,key=b"x" if key=="201ih1ks" else b"X")
    run(rr.load(rr.locate("kd4tmyf2"),"receipt.json",True))
    run(dict(scope="onecode",preparation_only=True))
    run(dict(scope="onecode-standby"))
    run(dict(scope="onecode",closed=False))
    print("PASS private PTY, 5 stopped or blocked records held until X/x, prior X not repeated, standby and prepare unchanged, no record changed")

