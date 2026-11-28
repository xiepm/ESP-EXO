"""Compile/run offline C regression groups; no device access."""
import argparse
from pathlib import Path
import subprocess
import shutil
import sys

ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("output", type=Path)
ap.add_argument("--compiler", help="Host C compiler (gcc, clang or zig)")
ap.add_argument("--case", action="append", help="Run only these case names")
args = ap.parse_args()
args.output.mkdir(parents=True, exist_ok=True)
bundled = Path("build/native_toolchain/zig-windows-x86_64-0.13.0/zig.exe")
cc = args.compiler or (str(bundled) if bundled.is_file() else
    next((shutil.which(c) for c in ("cc", "gcc", "clang", "zig") if shutil.which(c)), None))
if not cc:
    ap.error("No native C compiler; pass --compiler")
compiler = [str(cc)] + (["cc"] if Path(cc).stem == "zig" else [])
core = "main/exo_adaptive.c main/exo_afo.c main/exo_adaptive_event.c main/exo_adaptive_profile.c main/exo_adaptive_config.c main/exo_adaptive_safety.c".split()
extra = "main/exo_adaptive_runtime.c main/exo_assist.c main/exo_swing_pulse.c main/exo_phase_profile.c main/exo_controller.c main/exo_bench_peak.c main/exo_command_composer.c main/sine_reference.c main/exo_sensor_snapshot.c main/gait_estimator.c".split()
cases = [
    ("smoothing", "adaptive_smoothing_test", [], False),
    ("timing_recovery", "adaptive_timing_recovery_test", ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1"], True),
    ("gaussian_device", "gaussian_device_test", ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1"], True),
    ("motion_noise", "adaptive_motion_noise_test", ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1"], True),
    ("motion_observer", "assist_motion_observer_test", [], False),
    ("speed_recovery", "adaptive_speed_recovery_test", ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1"], True),
    ("shared_authority", "adaptive_shared_authority_test", ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1"], True),
    ("bilateral_recovery", "adaptive_bilateral_recovery_test", ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1"], True),
    ("reversal", "adaptive_reversal_test", [], False),
    ("latch_removal", "adaptive_latch_removal_test", ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1"], True),
    ("standard", "standard_gait_test", ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1"], True),
    ("core", "adaptive_replay", [], False),
    ("fault", "adaptive_fault_replay", [], False),
    ("walking", "adaptive_walking_replay", [], False),
    ("observer", "adaptive_walking_observer_test", [], False),
    ("continuity", "adaptive_continuity_replay", [], False),
    ("motion_confidence", "adaptive_motion_confidence_test", [], False),
    ("startup", "adaptive_startup_test", [], False),
    ("integration", "adaptive_integration_replay", [], True),
    ("active500", "adaptive_active_replay", ["-DEXO_ADAPTIVE_HOST_ACTIVE_MAX_MNM=500"], True),
    ("active15000", "adaptive_active_replay", ["-DEXO_ADAPTIVE_HOST_ACTIVE_MAX_MNM=15000"], True),
    ("lock", "adaptive_lock_replay", ["-DEXO_ADAPTIVE_HOST_ACTIVE_MAX_MNM=500"], True),
    ("regular", "adaptive_mode_replay", ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1"], True),
    ("usb_trace", "adaptive_usb_trace_replay", ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1"], True),
    ("trial", "adaptive_trial_replay", ["-DCONFIG_EXO_ADAPTIVE_BOUNDED_TRIAL=1", "-DEXO_ADAPTIVE_HOST_ACTIVE_MAX_MNM=5000"], True),
]
failed = []
for name, source, flags, integrated in cases:
    if args.case and name not in args.case:
        continue
    exe = args.output / (name + (".exe" if sys.platform == "win32" else ""))
    command = [*compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-pedantic",
               "-Itools/host_fakes", "-Itools/host_fakes/factory", "-Itools/host_fakes/system",
               "-Imain/include", *flags, "tools/" + source + ".c", *core,
               *(extra if integrated else []), "-o", str(exe)]
    if name == "usb_trace":
        command.append("main/exo_afo_trace_wire.c")
    if sys.platform != "win32":
        command.append("-lm")
    (args.output / (name + "_command.txt")).write_text(subprocess.list2cmdline(command))
    run = [str(exe.resolve())] + ([str(args.output / "usb_trace_wire.txt")] if name == "usb_trace" else [])
    for stage, cmd in [("build", command), ("run", run)]:
        result = subprocess.run(cmd, capture_output=True, text=True)
        (args.output / (name + "_" + stage + ".log")).write_text(result.stdout + result.stderr)
        if result.returncode:
            print(result.stdout + result.stderr)
            failed.append(f"{name} {stage}: {result.returncode}")
            break
    else:
        print("PASS", name, flush=True)
if failed:
    raise SystemExit("FAIL " + "; ".join(failed))
