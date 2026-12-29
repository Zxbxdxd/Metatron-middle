"""Local result display, after the live owner and its resources have closed.

The screen never sends a key to an owner or acknowledges a handover.
"""
import os
import select
import sys
import termios


def foreground(fd):
    return os.isatty(fd) and os.tcgetpgrp(fd)==os.getpgrp()


def wait_for_x(record):
    if (record.get("scope")!="onecode" or record.get("preparation_only") or
            record.get("closed") is False or (record.get("native") or {}).get("key_X_ns")):
        return
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        return
    fd=sys.stdin.fileno()
    if not foreground(fd):
        return
    old=termios.tcgetattr(fd)
    state=termios.tcgetattr(fd)
    state[3]&=~(termios.ICANON|termios.ECHO)
    state[6][termios.VMIN]=1
    state[6][termios.VTIME]=0
    try:
        # Do not accept input from the preceding confirmation/stop dialog.
        termios.tcsetattr(fd,termios.TCSAFLUSH,state)
        if record.get("closed") is True:
            print("控制进程已结束。此屏幕不提供主动支撑，请按现场流程确认设备已安全承托。",flush=True)
        else:
            print("本轮未进入身体接管。",flush=True)
        if record.get("handover_review_required"):
            print("仍需现场交还确认。已保留原始中断和待确认记录。",flush=True)
        print("结果已保留。单按 X 关闭本程序，无需回车。此处 X 不发令、不确认交还。",flush=True)
        while foreground(fd):
            readable,_,_=select.select([fd],[],[],.5)
            if not readable:continue
            if not foreground(fd):break
            chunk=os.read(fd,256)
            if not chunk or chunk in (b"x",b"X"):break
    finally:
        if foreground(fd):
            termios.tcsetattr(fd,termios.TCSAFLUSH,old)

