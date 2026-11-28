"""Build actual first-layer C and verify SHADOW command equivalence; no hardware I/O."""
import argparse
import json
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parent.parent
ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("output", type=Path)
ap.add_argument("--compiler", default=str(root / ".venv/lib/python3.12/site-packages/ziglang/zig"))
args = ap.parse_args()
out = args.output.resolve()
out.mkdir(parents=True, exist_ok=True)
cc = [args.compiler] + (["cc"] if Path(args.compiler).name == "zig" else [])
geometry = ["main/exo_geometry_observer.c", "main/exo_event_validator.c",
            "main/exo_phase_mapping.c", "main/exo_phase_portrait.c"]
layer = geometry + ["main/exo_motion_observation.c", "main/exo_phase_estimator.c"]
product = ["main/"+name+".c" for name in (
    "exo_adaptive", "exo_afo", "exo_adaptive_event", "exo_adaptive_profile",
    "exo_adaptive_config", "exo_adaptive_safety", "exo_adaptive_runtime", "exo_assist",
    "exo_swing_pulse", "exo_phase_profile", "exo_controller", "exo_bench_peak",
    "exo_command_composer", "sine_reference", "exo_sensor_snapshot", "gait_estimator")]
cases = [
    ("telemetry_latency", ["tools/telemetry_latency_test.c", "main/exo_telemetry.c", "main/exo_ble_protocol.c"], []),
    ("priority_summary", ["tools/priority_summary_test.c", "main/exo_afo_aux_trace.c", "main/exo_phase_trace.c", "main/exo_telemetry.c", "main/exo_ble_protocol.c"], []),
    ("afo_aux_trace", ["tools/afo_aux_trace_test.c", "main/exo_afo_aux_trace.c", "main/exo_phase_trace.c", "main/exo_telemetry.c", "main/exo_ble_protocol.c"], []),
    ("afo_observer", ["tools/afo_observer_test.c", "main/exo_afo_observer.c", "main/exo_afo.c", "main/exo_motion_observation.c"]+geometry, []),
    ("observation_wire", ["tools/observation_wire_test.c", "main/exo_observation_wire.c", "main/exo_ble_protocol.c"], []),
    ("geometry_modules", ["tools/geometry_module_test.c"]+geometry, []),
    ("layer1", ["tools/motion_observation_test.c"]+layer, []),
    ("phase_contract", ["tools/phase_estimator_contract_test.c"]+layer, []),
    ("layer1_compact", ["tools/motion_observation_test.c"]+layer,
     ["-DEXO_GEOMETRY_SAMPLES=384", "-DEXO_GEOMETRY_HISTORY_CAPACITY=128"]),
    ("phase_trace", ["tools/phase_trace_test.c", "main/exo_phase_trace.c", "main/exo_telemetry.c", "main/exo_ble_protocol.c"], []),
    ("phase_robustness", ["tools/phase_robustness_test.c", "main/exo_adaptive_profile.c", "main/exo_adaptive_safety.c"]+layer, []),
    ("phase_recovery", ["tools/phase_recovery_test.c"]+layer, []),
    ("phase_dynamics", ["tools/phase_dynamics_test.c"]+layer, []),
    ("phase_filter", ["tools/phase_estimator_filter_test.c"]+layer, []),
    ("afo_chain", ["tools/afo_observer_chain_test.c"]+layer+product+
     ["main/exo_phase_control.c", "main/exo_afo_observer.c"],
     ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1", "-DCONFIG_EXO_PHASE_ESTIMATOR_CONTROL=1",
      "-DEXO_GEOMETRY_SAMPLES=384", "-DEXO_GEOMETRY_HISTORY_CAPACITY=128"]),
    ("phase_control", ["tools/phase_estimator_control_test.c"]+layer+product+
     ["main/exo_observation_runtime.c", "main/exo_phase_control.c", "main/exo_afo_observer.c"],
     ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1", "-DCONFIG_EXO_PHASE_ESTIMATOR_CONTROL=1",
      "-DEXO_GEOMETRY_SAMPLES=384", "-DEXO_GEOMETRY_HISTORY_CAPACITY=128"]),
    ("phase_direct", ["tools/phase_direct_reference_test.c"]+layer+product+
     ["main/exo_observation_runtime.c", "main/exo_phase_control.c", "main/exo_afo_observer.c"],
     ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1", "-DCONFIG_EXO_PHASE_ESTIMATOR_CONTROL=1",
      "-DCONFIG_EXO_PHASE_DIRECT_REFERENCE=1",
      "-DEXO_GEOMETRY_SAMPLES=384", "-DEXO_GEOMETRY_HISTORY_CAPACITY=128"]),
    ("shadow_commands", ["tools/observation_shadow_chain_test.c"]+layer+product+
     ["main/exo_observation_runtime.c", "main/exo_phase_control.c", "main/exo_afo_observer.c"], ["-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1",
      "-DEXO_GEOMETRY_SAMPLES=384", "-DEXO_GEOMETRY_HISTORY_CAPACITY=128"]),
]
for name, sources, flags in cases:
    exe = out/name
    command = cc+["-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-fsanitize=undefined", "-fno-sanitize-recover=all", "-Itools/host_fakes",
        "-Itools/host_fakes/factory", "-Itools/host_fakes/system", "-Imain/include"]
    command += flags+sources+["-lm", "-o", str(exe)]
    (out/(name+"_command.json")).write_text(json.dumps(command, indent=2)+"\n")
    for stage, cmd in [("build",command),("run",[str(exe)])]:
        result = subprocess.run(cmd, cwd=root, capture_output=True, text=True)
        (out/(name+"_"+stage+".log")).write_text(result.stdout+result.stderr)
        if result.returncode:
            print(result.stdout+result.stderr)
            raise SystemExit(f"FAIL {name} {stage}: {result.returncode}")
    print("PASS", name, flush=True)
