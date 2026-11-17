"""Build a per-anchor angle table from repeated measurements at known angles.

Input CSV: true_deg,raw_deg (multiple rows for each fixed pose). Raw angles
are BEFORE sign/offset correction. This command only writes a candidate table;
it does not certify the mounting pose or enable the chassis.
"""
import argparse
import csv
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path
from uwb_follow.config import validate_angle_table


def build_table(rows, *, invert=False, offset=0.0, min_samples=20, max_mad=3.0):
    groups = defaultdict(list)
    for row in rows:
        true, raw = float(row["true_deg"]), float(row["raw_deg"])
        if not all(math.isfinite(x) and abs(x) <= 90 for x in (true, raw)):
            raise ValueError("angles must be finite within +/-90 degrees")
        groups[true].append(raw * (-1 if invert else 1) + offset)
    if len(groups) < 7:
        raise ValueError("at least seven known angle poses are required")
    table, diagnostics = [], []
    for true, values in sorted(groups.items()):
        if len(values) < min_samples:
            raise ValueError(f"{true}: at least {min_samples} samples required")
        median = statistics.median(values)
        mad = statistics.median(abs(x-median) for x in values)
        if mad > max_mad:
            raise ValueError(f"{true}: unstable samples, MAD={mad:.2f}")
        table.append([median, true])
        diagnostics.append({"true_deg": true, "samples": len(values), "raw_median": median,
                            "mad_deg": mad})
    validate_angle_table(table)
    if table[0][1] > -45 or table[-1][1] < 45 or not any(p[1] == 0 for p in table):
        raise ValueError("poses must cover at least -45..+45 degrees and include zero")
    return {"azimuth_invert": invert, "azimuth_offset_deg": offset,
            "azimuth_calibration": table, "diagnostics": diagnostics,
            "calibrated": False, "note": "candidate only; verify independent poses and mount"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv")
    parser.add_argument("--output", required=True)
    parser.add_argument("--invert", action="store_true")
    parser.add_argument("--offset", type=float, default=0.0)
    args = parser.parse_args()
    with open(args.csv, encoding="utf-8-sig", newline="") as stream:
        result = build_table(csv.DictReader(stream), invert=args.invert, offset=args.offset)
    # Never overwrite a previous set of measured calibration results.
    with Path(args.output).open("x", encoding="utf-8") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
