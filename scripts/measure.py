"""Make compact scenario evidence from CTest --output-junit results.xml (Python 3.9+)."""
import argparse
from collections import Counter
import math
from pathlib import Path
import re
from xml.etree import ElementTree

ROAD = set("case variant dt time s d peak rmse edge clearance min_lead vmin_kmh ax aeb_samples "
           "stops shift_s centered_s stall steer_rate mode_changes brake_s aeb_s aeb_ttc_s "
           "peak_jerk contacts edge_exits state".split())
PARK = set("dt_s duration_s stopped_s reverse_m shifts min_gap_m min_edge_m bay_yaw_error_rad "
           "final_error_m bay_center_error_m exit_yaw_rad contact line_gap_m sensors obstacle_hold "
           "predicted dropout gps_loss phase".split())
OPTIONAL_EVENTS = {"brake_s", "aeb_s", "aeb_ttc_s", "shift_s", "centered_s",
                   "clearance", "min_lead", "return_signal"}


def read_fields(row, name, required):
    values = {}
    for token in row.split():
        key, _, value = token.partition("=")
        if not key or not value or key in values:
            raise SystemExit(f"{name} malformed or duplicate field {key}")
        if key != "state" and not (value == "inf" and key in OPTIONAL_EVENTS):
            try:
                if not math.isfinite(float(value)):
                    raise ValueError
            except ValueError:
                raise SystemExit(f"{name} invalid measurement {key}") from None
        values[key] = value
    if required - values.keys():
        raise SystemExit(f"{name} missing fields: {sorted(required - values.keys())}")
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    entries = {}
    for case in ElementTree.parse(args.input).iter("testcase"):
        name = case.get("name", "")
        if not re.fullmatch(r"scenario_(0[1-9]|[1-3][0-9]|4[01])", name):
            continue
        if name in entries:
            raise SystemExit(f"duplicate result for {name}")
        if case.get("status") not in ("run", "passed") or any(
            case.find(t) is not None for t in ("failure", "error", "skipped")
        ):
            raise SystemExit(f"{name} did not pass, inspect the original CTest log")
        lines = case.findtext("system-out", "").strip().splitlines()
        if any("removed since it exceeds the threshold" in row for row in lines):
            raise SystemExit(f"{name} truncated by CTest. Reconfigure or add --test-output-size-passed 131072.")
        expected = 4 if name in ("scenario_07", "scenario_08") else 2
        samples = [line.strip() for line in lines if line.lstrip().startswith(("case=", "dt_s="))]
        if len(samples) != expected:
            raise SystemExit(f"{name} has {len(samples)} of {expected} expected runs")
        if len(set(samples)) != expected or any(re.search(r"=([+-]?nan)\b", row, re.I) for row in samples):
            raise SystemExit(f"{name} has duplicated or non-numeric output")
        if expected == 2:
            ids = [re.match(r"case=(\d+) variant=([01])\s", row) for row in samples]
            if not all(ids) or sorted((int(m[1]), int(m[2])) for m in ids) != [
                (int(name[-2:]), v) for v in (0, 1)
            ]:
                raise SystemExit(f"{name} case or variant mismatch")
        else:
            periods = Counter(row.split()[0] for row in samples)
            if periods != Counter({"dt_s=0.0500": 2, "dt_s=0.0200": 1, "dt_s=0.0800": 1}):
                raise SystemExit(f"{name} parking periods mismatch")
        for row in samples:
            fields = read_fields(row, name, ROAD if expected == 2 else PARK)
            if expected == 2:
                period = {"0": "0.0500", "1": "0.0800"}[fields["variant"]]
                if fields.get("dt") != period or fields.get("contacts") != "0" or fields.get("edge_exits") != "0":
                    raise SystemExit(f"{name} inconsistent period, contact or boundary evidence")
                if float(fields["edge"]) < 0 or float(fields["clearance"]) <= 0:
                    raise SystemExit(f"{name} unsafe clearance")
            elif fields["contact"] != "0" or fields["phase"] != "6" or float(fields["min_gap_m"]) <= 0:
                raise SystemExit(f"{name} incomplete parking or contact")
        entries[name] = samples
    if len(entries) != 41:
        raise SystemExit(f"expected 41 full scenario results, found {len(entries)}")
    lines = [
        "# Offline measurements", "",
        "All 41 offline scenario groups passed. Each block contains the CTest output "
        "for synthetic observations and a kinematic vehicle model.", "",
        "Distances are metres and times are seconds. Speed fields ending in kmh are in km/h. "
        "The other speed fields are m/s. The road tests report peak and RMS displacement "
        "from the navigation reference, including intended lane changes. Use only lane-keeping "
        "segments for PID acceptance. A negative min_lead means overlapping station intervals. "
        "The independent oriented-box clearance checks actual contact. "
        "Infinity means that no relevant event or object was measured.", "",
        "For road tests, edge is the minimum signed distance to the permitted corridor edge. "
        "ax is the maximum absolute longitudinal acceleration in m/s². "
        "shift_s and centered_s are timestamps for the first lane change. "
        "brake_s and aeb_s distinguish first pedal demand from emergency takeover. "
        "aeb_ttc_s is the longitudinal TTC at takeover. Crossing hazards may lack a finite TTC. "
        "steer_rate and peak_jerk are maxima in rad/s and m/s³. mode_changes counts controller "
        "state changes. gap_rmse and speed_rmse use the last four seconds of the 32 s following trials. "
        "The gap reference is queueGap + headway times lead speed. "
        "A parking sample distinguishes bay centre and heading errors from exit position and heading.", "",
    ]
    for name in sorted(entries):
        lines.extend([f"## {name}", "", "```text", *entries[name], "```", ""])
    args.output.write_bytes("\n".join(lines).encode("utf-8"))


if __name__ == "__main__":
    main()
