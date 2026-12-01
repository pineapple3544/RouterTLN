"""Replay real, short scan windows that distinguished the old and new motion estimates."""
import csv
import gzip
import io
import math
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

executable, map_yaml, waypoints = sys.argv[1:]
fixtures = Path(__file__).with_name("fixtures") / "registration"
with TemporaryDirectory() as folder:
    for name, old, new in (("forward-jitter", "ambiguous_motion", "ok"),
                           ("backward-jitter", "constrained_residual", "reverse_scan_order")):
        path = Path(folder) / "input.bin"
        path.write_bytes(gzip.decompress((fixtures / (name + ".bin.gz")).read_bytes()))
        for args, expected in (([], old), (["--verify-motion"], new)):
            data = subprocess.check_output([executable, map_yaml, waypoints, path, *args], text=True)
            frames = list(csv.DictReader(io.StringIO(data)))
            actual = [row["reason"] for row in frames[44:48]]
            if actual != ["ok", expected, "ok", "ok"]:
                raise RuntimeError(f"{name} {args}: {actual}")

    # The final scan follows a long source interval approaching a box.
    # Offline observer position at this stamp anchors the comparison.
    path = Path(folder) / "long-step.bin"
    path.write_bytes(gzip.decompress((fixtures / "long-step.bin.gz").read_bytes()))
    data = subprocess.check_output([executable, map_yaml, waypoints, path, "--verify-motion"], text=True)
    final = list(csv.DictReader(io.StringIO(data)))[-1]
    error = math.hypot(float(final["x"]) - (-1.26012), float(final["y"]) - (-6.04666))
    if final["reason"] != "ok" or error > .06:
        raise RuntimeError(f"long source interval lost the wall alignment: {final}, error={error}")
