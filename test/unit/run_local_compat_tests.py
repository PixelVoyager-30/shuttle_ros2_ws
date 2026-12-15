#!/usr/bin/env python3
"""一键编译并运行 ros2_ws 本地表单兼容离线回归测试（兼容 Linux/RK3588 与 Windows MSYS2）。"""

import os
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
CORE_APP = ROOT / "src" / "shuttle_core" / "src" / "app"
CORE_COMMON = ROOT / "src" / "shuttle_core" / "src" / "common"
UNIT_DIR = ROOT / "test" / "unit"
BUILD_TEST = ROOT / "build" / "test"
EXE_SUFFIX = ".exe" if os.name == "nt" else ""


def run_cmd(cmd, label):
    print(f"[RUN] {label}")
    res = subprocess.run(
        cmd,
        cwd=str(ROOT),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    if res.returncode != 0:
        print(f"[FAIL] {label} (exit={res.returncode})")
        if res.stdout:
            print(res.stdout)
        if res.stderr:
            print(res.stderr)
        return False
    out = (res.stdout or "").strip()
    if out:
        lines = out.splitlines()
        print("  " + lines[-1])
    return True


def rel(p):
    return os.path.relpath(str(p), str(ROOT)).replace("\\", "/")


def build_and_run_c(name, sources, extra_flags=None, is_cpp=False):
    out_bin = BUILD_TEST / f"{name}{EXE_SUFFIX}"
    compiler = "g++" if is_cpp else "gcc"
    flags = ["-Wall", "-Wextra", "-O0", "-g", "-DLOG_DISABLE", "-DPOSITION_STORE_NO_MYSQL"]
    if is_cpp:
        flags.append("-std=c++17")
    else:
        flags.append("-std=c11")
        if os.name != "nt":
            flags.append("-D_POSIX_C_SOURCE=200809L")
    flags += [f"-I{rel(CORE_APP)}", f"-I{rel(CORE_COMMON)}"]
    if extra_flags:
        flags += extra_flags
    cmd = [compiler] + flags + [rel(s) for s in sources] + ["-o", rel(out_bin), "-lpthread"]
    if not run_cmd(cmd, f"compile {name}"):
        return False
    return run_cmd([str(out_bin)], f"exec {name}")


def main():
    BUILD_TEST.mkdir(parents=True, exist_ok=True)
    tests = [
        ("common_utils_test", [
            UNIT_DIR / "common_utils_test.c",
            CORE_COMMON / "csv_utils.c",
            CORE_COMMON / "time_utils.c",
        ], None, False),
        ("local_execution_test", [
            UNIT_DIR / "local_execution_test.c",
            CORE_APP / "local_execution.c",
        ], None, False),
        ("local_task_resume_test", [
            UNIT_DIR / "local_task_resume_test.c",
            CORE_APP / "local_task_resume.c",
        ], None, False),
        ("local_motor_fault_test", [
            UNIT_DIR / "local_motor_fault_test.c",
        ], None, False),
        ("rcs_local_test", [
            UNIT_DIR / "rcs_local_test.c",
            CORE_APP / "local_execution.c",
        ], None, False),
        ("recovery_planner_test", [
            UNIT_DIR / "recovery_planner_test.cpp",
            CORE_APP / "recovery_planner.cpp",
        ], None, True),
        ("local_inbound_test", [
            UNIT_DIR / "local_inbound_test.c",
            CORE_APP / "local_task_config.c",
            CORE_COMMON / "csv_utils.c",
        ], None, False),
        ("local_storage_integration_test", [
            UNIT_DIR / "local_storage_integration_test.c",
            CORE_APP / "local_task_config.c",
            CORE_APP / "recovery_planner.cpp",
            CORE_COMMON / "csv_utils.c",
        ], None, "mixed"),
        ("local_task_pause_wait_test", [
            UNIT_DIR / "local_task_pause_wait_test.c",
            CORE_APP / "local_execution.c",
            CORE_APP / "local_task_resume.c",
            CORE_APP / "local_task_config.c",
            CORE_COMMON / "csv_utils.c",
        ], None, False),
        ("ros2_compat_integration_test", [
            UNIT_DIR / "ros2_compat_integration_test.c",
            CORE_APP / "distance_calculator.c",
            CORE_APP / "local_task_config.c",
            CORE_APP / "position_data_store.c",
            CORE_APP / "local_inbound.c",
            CORE_APP / "recovery_planner.cpp",
            CORE_COMMON / "csv_utils.c",
            CORE_COMMON / "time_utils.c",
        ], None, "mixed"),
    ]

    passed = 0
    failed = 0
    for name, srcs, extra, mode in tests:
        if mode == "mixed":
            # 混编 C + C++：先编对象再由 g++ 链接
            objs = []
            ok = True
            for src in srcs:
                obj = BUILD_TEST / f"{name}_{src.stem}.o"
                is_src_cpp = src.suffix == ".cpp"
                comp = "g++" if is_src_cpp else "gcc"
                fl = ["-Wall", "-Wextra", "-O0", "-g", "-DLOG_DISABLE", "-DPOSITION_STORE_NO_MYSQL",
                      "-std=c++17" if is_src_cpp else "-std=c11",
                      f"-I{rel(CORE_APP)}", f"-I{rel(CORE_COMMON)}"]
                if not is_src_cpp and os.name != "nt":
                    fl.append("-D_POSIX_C_SOURCE=200809L")
                if not run_cmd([comp] + fl + ["-c", rel(src), "-o", rel(obj)], f"cc {src.name}"):
                    ok = False
                    break
                objs.append(obj)
            if ok:
                out_bin = BUILD_TEST / f"{name}{EXE_SUFFIX}"
                ok = run_cmd(["g++"] + [rel(o) for o in objs] + ["-o", rel(out_bin), "-lpthread"], f"link {name}")
                if ok:
                    ok = run_cmd([str(out_bin)], f"exec {name}")
        else:
            ok = build_and_run_c(name, srcs, extra, bool(mode))
        if ok:
            passed += 1
        else:
            failed += 1

    # Python Web 协议与 6/7 列热力图回归测试
    if run_cmd([sys.executable, rel(UNIT_DIR / "web_compat_test.py")], "web_compat_test"):
        passed += 1
    else:
        failed += 1

    # Python 语法检查（py-app.py + launch）
    if run_cmd([sys.executable, "-m", "py_compile",
                str(ROOT / "src" / "shuttle_fleet" / "web" / "py-app.py"),
                str(ROOT / "src" / "shuttle_fleet" / "launch" / "shuttle.launch.py")],
               "py_compile web & launch"):
        passed += 1
    else:
        failed += 1

    print(f"\n=== SUMMARY: passed={passed}, failed={failed} ===")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
