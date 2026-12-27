"""Separate a running writer's exclusive marker from the ended run's handover evidence."""
from __future__ import annotations

import fcntl
import json
import os
from pathlib import Path
import stat
import termios
import time


def check(value, reason):
    if not value:
        raise ValueError(reason)


def save(path, value):
    with path.open("x") as f:
        os.fchmod(f.fileno(), 0o600)
        json.dump(value, f, ensure_ascii=False, allow_nan=False, indent=2)
        f.flush()
        os.fsync(f.fileno())


def sync_dir(folder):
    fd = os.open(folder, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def identity(info):
    return (info.st_dev, info.st_ino, info.st_uid, info.st_size, info.st_mtime_ns)


def verify_marker(marker, folder, expected):
    info = marker.lstat()
    check(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and info.st_uid == os.geteuid()
          and identity(info) == expected and marker.read_bytes() == (str(folder)+"\n").encode(),
          "owner_lock_changed")


def start(stack, marker, gpu, folder, record):
    # Called under both OS locks. There is no overwrite or unlink path.
    check(folder.parent == marker.parent and folder.resolve() == folder and
          folder.name.startswith("chair3-preflight-s0-"), "invalid_custody_folder")
    with marker.open("x") as f:
        os.fchmod(f.fileno(), 0o600)
        f.write(str(folder)+"\n")
        f.flush()
        os.fsync(f.fileno())
        token = identity(os.fstat(f.fileno()))
    # The outer ExitStack is still holding operator.lock when this executes.
    # The nested GPU context has exited. A live native child would retain its
    # inherited flock, so a second independent open must fail in that case.
    stack.callback(finish, marker, gpu, folder, token, record)
    save(folder/"owner-session.json", dict(schema="rsi3-live-marker/1",pid=os.getpid(),
         run=folder.name,token=token,gpu=record["gpu_lock_identity"]))
    sync_dir(marker.parent)
    record["closed"] = False


def finish(marker, gpu, folder, token, record):
    native = record.get("native") or {}
    audit = record.get("audit") or {}
    lockstat = record.get("gpu_lock_identity")
    with gpu.open("rb") as guard:
        info = os.fstat(guard.fileno())
        check(stat.S_ISREG(info.st_mode) and not gpu.is_symlink() and
              lockstat == [info.st_dev, info.st_ino], "gpu_lock_changed")
        try:
            fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("native_exit_not_confirmed") from exc
        verify_marker(marker, folder, token)
        verified = bool(record.get("write_audit_complete") and audit.get("verified")
                        and native.get("unknown") is False)
        no_output = verified and native.get("body_attempts") == native.get("damping_attempts") == 0
        normal = (verified and native.get("reason") == "operator_exit" and native.get("key_X_ns")
                  and native.get("damping_returned") == native.get("damping_attempts") == 20)
        review = not (no_output or normal)
        target = folder/("intent.ended" if review else "intent.closed")
        check(not os.path.lexists(target), "owner_archive_exists")
        evidence = dict(schema="rsi3-run-end/1", run=folder.name, ended_ns=time.monotonic_ns(),
                        marker_inode=token[1], marker_device=token[0], archive=target.name,
                        cause=native.get("reason"), audit_verified=verified,
                        delivery_unknown=native.get("unknown"), damping_returns=native.get("damping_returned"),
                        operator_confirmation_required=review, physical_acceptance=None,
                        automatic_action_retries=0)
        # A killed parent may already have persisted this record immediately
        # before the rename. Complete just that transition, never a new run.
        finish_file=folder/"run-end.json"
        pending_file=folder/"next-start-review.json"
        if os.path.lexists(finish_file):
            check(finish_file.resolve()==finish_file and finish_file.is_file(),"invalid_completion")
            prior=json.loads(finish_file.read_bytes())
            check(prior["schema"]==evidence["schema"] and prior["run"]==folder.name and
                  prior["marker_inode"]==token[1] and prior["marker_device"]==token[0] and
                  prior["archive"] in ("intent.closed","intent.ended") and
                  prior["operator_confirmation_required"] is (prior["archive"]=="intent.ended"),
                  "completion_owner_changed")
            evidence=prior
            review=prior["operator_confirmation_required"]
            target=folder/prior["archive"]
            check(not os.path.lexists(target),"owner_archive_exists")
        else:
            save(finish_file,evidence)
        if review:
            if os.path.lexists(pending_file):
                check(pending_file.resolve()==pending_file and pending_file.read_bytes()==finish_file.read_bytes(),
                      "invalid_review")
            else:
                save(pending_file,evidence)
        sync_dir(folder)
        verify_marker(marker, folder, token)
        marker.rename(target)
        sync_dir(folder)
        sync_dir(marker.parent)
        record.update(closed=True, owner_archive=target.name, handover_review_required=review)
        if review:
            print("本轮进程已结束，运行锁已自动归档。保留中断和未知结果。下次启动时在现场确认交还。", flush=True)


def check_previous(root, record, foreground):
    """No motion or service maintenance until the operator confirms a prior abnormal exit."""
    for path in sorted(root.glob("chair3-preflight-s0-*/next-start-review.json")):
        folder = path.parent
        check(path.resolve() == path and path.is_file() and
              (folder/"run-end.json").read_bytes() == path.read_bytes(), "invalid_ended_run")
        evidence = json.loads(path.read_bytes())
        archived = folder/"intent.ended"
        verify = archived.lstat()
        check(evidence["schema"]=="rsi3-run-end/1" and evidence["run"]==folder.name and
              evidence["operator_confirmation_required"] is True and stat.S_ISREG(verify.st_mode)
              and (verify.st_dev,verify.st_ino)==(evidence["marker_device"],evidence["marker_inode"])
              and archived.read_bytes()==(str(folder)+"\n").encode(), "interrupted_owner_mismatch")
        check(foreground() and not os.getenv("SSH_CLIENT") and not os.getenv("SSH_CONNECTION"),
              "local_review_required")
        print("上轮",folder.name,"停止原因",evidence["cause"],"阻尼返回",evidence["damping_returns"],
              "送达未知",evidence["delivery_unknown"],flush=True)
        print("确认上次控制已退出、设备静止、无其他控制器，吊架独立承托全重，"
              "双手空载、全范围净空、监护和独立急停就位。保留原有故障结果。",flush=True)
        termios.tcflush(0, termios.TCIFLUSH)
        then=time.monotonic()
        key=input("现场确认已交还请输入 C 并回车，其他输入取消本次启动  ")
        check(key.strip().upper()=="C" and foreground() and time.monotonic()-then<60,
              "handover_not_confirmed")
        approved=folder/"review-acknowledged.json"
        check(not os.path.lexists(approved) and path.resolve()==path and
              json.loads(path.read_bytes())==evidence,"review_record_changed")
        save(folder/("operator-confirmation-"+str(time.monotonic_ns())+".json"),
             dict(run=folder.name, key="C", operator_confirmed=True, confirmed_ns=time.monotonic_ns(),
                  physical_acceptance=None, original_outcome_preserved=True))
        path.rename(approved)
        sync_dir(folder)
        record.setdefault("operator_handover_confirmations",[]).append(folder.name)


def collect_abandoned(marker,gpu,record):
    """Parent killed without finally. Caller must hold operator.lock.

    No guessing about earlier releases or a different owner's marker. Both
    inherited locks must be free and a matching process must no longer exist.
    A crash always requires an operator review, even when no journal survived.
    """
    if not os.path.lexists(marker):return
    info=marker.lstat()
    check(stat.S_ISREG(info.st_mode) and info.st_uid==os.geteuid() and info.st_size<512,
          "pending_owner_review")
    folder=Path(marker.read_text().strip())
    seal=folder/"owner-session.json"
    check(folder.parent==marker.parent and folder.name.startswith("chair3-preflight-s0-")
          and seal.resolve()==seal and seal.is_file(),"pending_owner_review")
    logged=json.loads(seal.read_bytes())
    check(logged["schema"]=="rsi3-live-marker/1" and logged["run"]==folder.name
          and type(logged["pid"]) is int and logged["pid"]>1,"pending_owner_review")
    verify_marker(marker,folder,tuple(logged["token"]))
    try:os.kill(logged["pid"],0)  # existence check only, no signal delivered
    except ProcessLookupError:pass
    else:raise RuntimeError("marker_owner_alive")
    prior=dict(gpu_lock_identity=logged["gpu"])
    finish(marker,gpu,folder,tuple(logged["token"]),prior)
    record["events"].append("abandoned_session_archived:"+folder.name)

