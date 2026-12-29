"""Verify the independent g0001 adapter without hardware, network or process launch."""
from pathlib import Path
import argparse
import io
import json
import sys
import unittest

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
ROOT = HERE.parents[3]
ENV = ROOT/"data/validation/rsi-compact-20261224"
if __name__ == "__main__":
    sys.path[:0] = [str(p) for p in (PROJECT/"adapter",PROJECT/"adapter/inputs/tests",PROJECT,
                    ROOT/"src",ROOT/"extensions",ROOT/"data/baselines/RSI-Baseline-1.0/dependencies/RPent",
                    ENV/"agent-deps")]
from checks import verify as original
if __name__ == "__main__":
    sys.addaudithook(original.offline)
from bridge3.contracts import require
from chair_approach_grip.binding import Binding, PACKAGE
from chair_approach_grip.audit import inspect_trial, control_faults
from chair_approach_grip.readiness import previous_tasks, site_evidence, STATION
from chair_approach_grip.replay import matrix, source_equivalence, check_journals, repeat_positive


def encode(value):
    return json.dumps(value, ensure_ascii=False,indent=2,sort_keys=True,allow_nan=False)+"\n"


def test_summary(path,pattern):
    class Results(unittest.TextTestResult):
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs)
            self.parts = 0
            self.successful = []
        def addSuccess(self,test):
            self.successful.append(test.id())
            super().addSuccess(test)
        def addSubTest(self,test,subtest,err):
            self.parts += 1
            super().addSubTest(test,subtest,err)
    trace = io.StringIO()
    tests = unittest.TestLoader().discover(str(path),pattern=pattern)
    result = unittest.TextTestRunner(stream=trace,resultclass=Results).run(tests)
    require(result.wasSuccessful() and not result.skipped and result.testsRun == len(result.successful) > 0,
            trace.getvalue())
    return dict(passed=result.testsRun, subtests=result.parts, skipped=0, tests=sorted(result.successful))


def collect(package,full,repeat=False):
    binding = Binding(package)
    data = dict(binding=binding.summary(), site=site_evidence(binding))
    if repeat:
        data["repeat"] = repeat_positive(binding)
    if full:
        current = {}
        runs = matrix(binding,journal=current)
        verified = check_journals(binding,runs,current)
        previous = json.loads((HERE/"evidence/sessions.json").read_bytes())
        require(check_journals(binding,runs,previous)==verified,"saved event counts differ")
        source = source_equivalence(binding,runs)
        controls = [inspect_trial(t) for t in binding.trials]
        faults = control_faults(binding.trials[0])
        checks = dict(adapter=test_summary(HERE/"tests","test_*.py"),
                      dependency_fixtures=test_summary(STATION/"ready3","test_preflight.py"),
                      previous=previous_tasks())
        success = runs["original"]
        data.update(replay=runs, native=controls, control_faults=faults, source=source, tests=checks,
                    summary=dict(schema="chair_approach_grip.offline/1",task=binding.version["task"],
                        archive=binding.summary()["package_sha256"], offline_verification="passed",
                        recorded_success=success["result"],recorded_occlusion=runs["occluded"]["result"],
                        original_expected_cases_matched=len(binding.expectations),
                        route_calls_verified=sum(r["public_calls_matched"] for r in source),
                        g0001_synthetic_control_faults=faults["count"],
                        recorded_offline_journals=verified,
                        recorded_controls=dict(policy_ticks=controls[0]["native"]["ticks"],
                              motor_steps=controls[0]["native"]["substeps"],
                              secure_simulation_s=controls[0]["secure_simulation_s"],
                              secure_dual_contact=controls[0]["secure_opposed_substeps"]),
                        adapter_tests=checks["adapter"]["passed"], ready3_fixture_tests=checks["dependency_fixtures"]["passed"],
                        source_and_bound_branches_matched=True, simulated_approvals_only=True,
                        new_simulations=0, live_runs=0, device_commands=0, camera_acquisitions=0,
                        hardware_ready=False,field_hold_verified=False,exit_verified=False,
                        timed_accepted=None,independent_frozen=False))
    require(not original.BLOCKED,"unexpected access attempt")
    return data


def main():
    parser = argparse.ArgumentParser(prog="verify.sh",description="仅核验本地握椅包和封存数据。无现场操作。",
                                     allow_abbrev=False)
    parser.add_argument("action",nargs="?",choices=("check","replay","readiness","repeat"),default="replay")
    parser.add_argument("--package",type=Path,default=PACKAGE)
    parser.add_argument("--json",action="store_true")
    args = parser.parse_args()
    data = collect(args.package, args.action=="replay", args.action=="repeat")
    for key,value in data.items():
        require((HERE/"evidence"/(key+".json")).read_text() == encode(value),"stored evidence differs: "+key)
    if args.json:
        sys.stdout.write(encode(data))
    else:
        print("chair_approach_grip · g0001 交付包、独立任务和本地模型已核对")
        if args.action=="repeat":
            print("同一份成功回执在 100 个独立离线会话中均正常结束，不能据此推算真机中断率。")
        if args.action=="replay":
            summary = data["summary"]
            print("原版宿主五次调用后握稳，遮挡反例一次观测后停止。8 组交付预期逐项一致。")
            print(f'适配层 {summary["adapter_tests"]} 项，准备依赖 {summary["ready3_fixture_tests"]} 项，旧路由回归通过。')
        print("仅离线。没有连接设备，没有执行现场动作。hardware_ready=false")
        if args.action=="readiness":
            print("缺少现场任务及原生执行端绑定、承重与时序、注册和握持退出凭据。")
    return 3 if args.action=="readiness" else 0


if __name__=="__main__":
    try:
        raise SystemExit(main())
    except (OSError,ValueError,KeyError,RuntimeError,AssertionError) as error:
        print("离线核验未通过",error,file=sys.stderr)
        raise SystemExit(1)
