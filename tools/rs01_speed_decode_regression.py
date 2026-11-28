"""Exercise the real private-protocol RX decoder without accessing hardware."""
import argparse
from pathlib import Path
import subprocess

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("output", type=Path)
p.add_argument("--compiler", default="cc")
a = p.parse_args()
root = Path(__file__).resolve().parents[1]
out = a.output.resolve()
out.mkdir(parents=True, exist_ok=True)
compiler = [a.compiler] + (["cc"] if Path(a.compiler).stem == "zig" else [])
command = compiler + ["-std=c11", "-O2", "-UNDEBUG", "-Wall", "-Wextra", "-Werror",
    "-Imain/include", "-Itools/host_fakes/system", "-Itools/host_fakes/factory",
    "-Itools/host_fakes", "tools/rs01_speed_decode_test.c", "-lm",
    "-o", str(out / "rs01-speed-decode-test")]
for name, cmd in [("build", command), ("test", [str(out / "rs01-speed-decode-test")])]:
    result = subprocess.run(cmd, cwd=root, capture_output=True, text=True)
    (out / (name + ".log")).write_text(result.stdout + result.stderr)
    print(result.stdout + result.stderr, end="")
    result.check_returncode()
