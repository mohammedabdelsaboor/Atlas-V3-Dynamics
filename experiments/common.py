"""Paths and small helpers shared by the experiment scripts.

Every experiment writes its raw numbers to results/data, its figures to
results/graphs and any video to demos, so a figure in the documentation can
always be traced back to a CSV file and the script that produced it.
"""
import csv
import json
import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DATA = os.path.join(REPO, "results", "data")
GRAPHS = os.path.join(REPO, "results", "graphs")
DEMOS = os.path.join(REPO, "demos")

sys.path.insert(0, os.path.join(REPO, "control"))


def ensure_dirs():
    for d in (DATA, GRAPHS, DEMOS):
        os.makedirs(d, exist_ok=True)


def write_csv(name, header, rows, fmt="%.6g"):
    """Write rows (sequence of sequences) to results/data/<name>."""
    path = os.path.join(DATA, name)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        for r in rows:
            w.writerow([x if isinstance(x, str) else fmt % x for x in r])
    return path


def write_json(name, obj):
    path = os.path.join(DATA, name)
    with open(path, "w") as f:
        json.dump(obj, f, indent=2, sort_keys=False)
        f.write("\n")
    return path


def rel(path):
    return os.path.relpath(path, REPO)
