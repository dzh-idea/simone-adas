"""Validate real process I/O, restart and rejection behavior without an SDK."""

import csv
import io
import math
from pathlib import Path
import subprocess
import sys
import tempfile

binary, road, frames = map(Path, sys.argv[1:4])
paired = sys.argv[4:] == ["compare"]


def check(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def invoke(*args, code=0):
    result = subprocess.run([str(binary), *map(str, args)], capture_output=True, timeout=12)
    output = result.stdout.decode("utf-8")
    error = result.stderr.decode("utf-8", "replace")
    check(result.returncode == code and "OFFLINE" in error, str(args) + " " + error[:300])
    return output, error


def rows(text):
    return list(csv.DictReader(io.StringIO(text)))


first = invoke("--replay", road, frames)
check(first == invoke("--replay", road, frames), "two launches differed")
trace = rows(first[0])
check(len(trace) == 10 and "frames=10" in first[1], "wrong frame count")
check(float(trace[2]["brake_raw"]) > 23 and float(trace[2]["throttle_raw"]) > 0,
      "raw brake defect obscured")
check(int(trace[1]["candidate_index"]) == 0 and float(trace[1]["center_gap_m"]) == 7,
      "rear candidate mismatch")
check(trace[3]["brake_raw"] == "0.0000000" and "equal_speed_guards=1" in first[1],
      "same-speed guard")
check(trace[7]["lights"] == "2" and trace[8]["path_points"] == "2", "lost replan transition")
check(float(trace[9]["steer_raw"]) > 1, "steering saturation defect obscured")
check(("adas_brake" in trace[0]) == paired, "incorrect comparison layout")
if paired:
    for row in trace:
        throttle, brake = float(row["adas_throttle"]), float(row["adas_brake"])
        check(0 <= throttle <= 1 and 0 <= brake <= 1 and throttle * brake == 0, "pedal contract")
        check(abs(float(row["adas_steer_right_pct"])) <= 1, "steering contract")
    check(float(trace[5]["adas_brake"]) == 1 and float(trace[5]["brake_raw"]) == 0,
          "unprotected three-object branch should differ")

for args, code, message in [
        (("--platform",), 2, "SimOne-ADAS"),
        (("--closed-loop", "--unknown"), 2, "OFFLINE ONLY"),
        (("--replay", frames, road), 1, "header"),
        (("--replay", road, road.parent / "missing.csv"), 1, "cannot open")]:
    out, err = invoke(*args, code=code)
    check(not out and message in err, "unexpected command response")

header = frames.read_text(encoding="utf-8").splitlines()[0]
with tempfile.TemporaryDirectory(dir=Path.cwd()) as temp:
    # This name cannot be represented by a Windows narrow GBK or 1252 argv.
    relocated = Path(temp) / "车道 回放 𝒜.csv"
    relocated.write_bytes(frames.read_bytes())
    check(invoke("--replay", road, relocated) == first, "Unicode path changed replay")
    path = Path(temp) / "malformed.csv"
    for line, message in [
            ("", "no complete"),
            ("0,0,0,0,10,nan,0,0,", "invalid CSV number"),
            ("0,0,0,0,10,0,0,0,1:0:0:0", "invalid object row"),
            ("0,0,0,0,10,0,2,0,", "0/1"),
            ("0,0,0,0,10,0,0,0,\n0,0,0,0,10,0,0,0,", "timestamp")]:
        path.write_text(header + "\n" + line, encoding="utf8")
        _, err = invoke("--replay", road, path, code=1)
        check(message in err and "completed=1" not in err, "expected rejection: " + message)

summary, diagnostic = invoke("--closed-loop", "--calibrated")
trials = rows(summary)
check(len(trials) == (18 if paired else 9) and "passed 9/9" in diagnostic, "truncated trials")
for row in trials:
    check(row["status"] == "PASS" and float(row["rmse_m"]) <= 0.15 and
          float(row["peak_m"]) <= 0.30 and row["departures"] == "0" and
          float(row["progress_ratio"]) >= 0.98, "tracking metrics")
    if paired and row["controller"] == "SimOne-ADAS":
        check(math.isfinite(float(row["paired_rms_delta_rad"])), "missing same-state comparison")
print("PASS offline file I/O, raw outputs, restart, invalid input rejection and calibrated tracking")
