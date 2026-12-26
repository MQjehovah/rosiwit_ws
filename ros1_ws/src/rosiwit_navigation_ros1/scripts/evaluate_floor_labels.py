#!/usr/bin/env python3
"""Evaluate aligned semantic BEV tiles: scene,truth,prediction (codes 0..3)."""
import argparse
import csv
import json
import sys


def evaluate(stream):
    rows = csv.DictReader(stream)
    required = {"scene", "truth", "prediction"}
    if not required.issubset(rows.fieldnames or []):
        raise ValueError("expected headers scene,truth,prediction")
    scenes = {}
    for row in rows:
        scene = (row["scene"] or "").strip()
        try:
            truth, pred = int(row["truth"]), int(row["prediction"])
            if not scene or truth not in range(4) or pred not in range(4):
                raise ValueError()
        except (ValueError, TypeError):
            raise ValueError("invalid scene or label at line %d" % rows.line_num)
        if scene not in scenes:
            scenes[scene] = [[0]*4 for _ in range(4)]
        scenes[scene][truth][pred] += 1
    if not scenes:
        raise ValueError("no labeled samples")
    total = [[sum(m[i][j] for m in scenes.values()) for j in range(4)] for i in range(4)]
    return {"all": metrics(total), "scenes": {s: metrics(m) for s, m in scenes.items()}}


def metrics(matrix):
    def rate(n, d):
        return n/d if d else None

    samples = sum(map(sum, matrix))
    known = samples - sum(matrix[0])
    result = {"confusion": matrix, "samples": samples,
              "unknown_on_visible": rate(sum(row[0] for row in matrix[1:]), known),
              "clean_on_unknown": rate(matrix[0][3], sum(matrix[0])),
              "clean_on_defect": rate(matrix[1][3]+matrix[2][3], sum(map(sum, matrix[1:3]))),
              "dirt_on_water": rate(matrix[2][1], sum(matrix[2]))}
    # An abstention on a real defect counts as a miss. Unobservable truth
    # is excluded from the specificity denominator and reported separately.
    for i, key in enumerate(("unknown", "dirt", "water", "clean")):
        if i == 0:
            continue
        positive = sum(matrix[i])
        tp = matrix[i][i]
        fp = sum(row[i] for row in matrix[1:])-tp
        result[key] = {"miss_rate": rate(positive-tp, positive),
                       "false_positive_rate": rate(fp, known-positive),
                       "precision": rate(tp, tp+fp)}
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", help="CSV path or - for stdin")
    args = parser.parse_args()
    try:
        if args.csv == "-":
            report = evaluate(sys.stdin)
        else:
            with open(args.csv, encoding="utf-8-sig", newline="") as stream:
                report = evaluate(stream)
    except (ValueError, OSError, csv.Error) as exc:
        parser.error(str(exc))
    print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True))
