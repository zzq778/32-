"""Run native world tests and focused regressions; pass --cc for a host C compiler."""
import argparse
from pathlib import Path
import subprocess
import os

parser = argparse.ArgumentParser()
parser.add_argument("--cc", default="gcc")
parser.add_argument("--optimization", choices=["O0", "O2", "O3"], default="O2")
parser.add_argument("--ubtrap", action="store_true", help="Trap undefined behavior without requiring libubsan")
args = parser.parse_args()
env = os.environ.copy()
compiler = Path(args.cc)
if compiler.is_absolute():
    env["PATH"] = str(compiler.parent) + os.pathsep + env.get("PATH", "")
root = Path(__file__).resolve().parents[1]
out = root / "build" / "world-host"
out.mkdir(parents=True, exist_ok=True)
includes = ["test/host_stub", "Core/world", "Core/Inc", "Core/pose", "Core/comm", "Core/motion", "Core/startup", "Core/decision", "Board", "Hardware/servo"]
cases = {
    "world_timing": ["Core/world/world.c", "Core/pose/pose.c", "test/world_timing_check.c"],
    "world_stress": ["Core/world/world.c", "Core/pose/pose.c", "test/world_stress_check.c"],
    "world_wire": ["Core/comm/comm_nano.c", "Core/world/world.c", "Core/pose/pose.c", "test/world_wire_check.c"],
    "world_check": ["Core/world/world.c", "Core/pose/pose.c", "Core/motion/motion.c", "test/world_host_check.c"],
    "pose_motion": ["Core/pose/pose.c", "Core/motion/motion.c", "test/integration_pose_motion.c"],
    "startup": ["Core/startup/startup.c", "Core/Src/field_config.c",
                "test/startup_host_check.c"],
    "field": ["Core/Src/field_config.c", "test/field_host_check.c"],
    "motion": ["Core/motion/motion.c", "test/motion_host_check.c"],
    "comm": ["test/comm_host_check.c"],
    "wheels": ["Board/board_wheels.c", "test/integration_wheels.c"],
    "decision": ["Core/decision/decision.c", "Core/Src/field_config.c",
                 "test/decision_host_check.c"],
}
for name, sources in cases.items():
    exe = out / (name + ".exe")
    flags = ["-std=c11", "-" + args.optimization, "-Wall", "-Wextra", "-Werror"]
    if args.ubtrap:
        flags += ["-fsanitize=undefined", "-fsanitize-undefined-trap-on-error"]
    # Older GCC warns about existing aggregate zero initializers in baseline tests.
    if name not in ("world_check", "world_wire", "world_stress", "world_timing"):
        flags += ["-Wno-missing-braces", "-Wno-missing-field-initializers"]
    subprocess.run([args.cc, *flags, *["-I" + i for i in includes], *sources, "-lm", "-o", str(exe)], cwd=root, check=True, env=env, timeout=60)
    subprocess.run([str(exe)], cwd=root, check=True, env=env, timeout=60)
    print("PASS " + name, flush=True)
print(f"PASS: {len(cases)} test executables; {args.optimization}; UB trap={args.ubtrap}")
