#!/usr/bin/env python3
"""Summarize a continuous RX trace, using the native input sample rate."""
import argparse
import csv
from math import ceil
from collections import deque


def summarize(label, rows, fs):
    stages = {name: [] for name in ("recv", "protect", "copy", "scan", "total")}
    run = longest = 0
    margin = 2**63 - 1
    for r in rows:
        recv = r["t_recv_exit_ns"] - r["t_recv_enter_ns"]
        protect = r["t_protect_ns"]
        copy = r["t_copy_done_ns"] - r["t_recv_exit_ns"] - r.get("post_wait_ns", 0)
        scan = r["t_scan_done_ns"] - r["t_copy_done_ns"]
        total = recv + protect + copy + scan
        for series, value in zip(stages.values(), (recv, protect, copy, scan, total)):
            series.append(value / 1000)
        run = run + 1 if r["samples"] and total > r["samples"] * 1e9 / fs else 0
        longest = max(run, longest)
        margin = min(margin, r["ring_margin"])
    print(label, "blocks", len(stages["total"]), "longest_over_budget", longest,
          "min_margin", margin if margin < 2**63 - 1 else "none")
    duration = sum(stages["total"])
    for name, values in stages.items():
        if values:
            values.sort()
            print(name + "_us", *(f"{key}={values[ceil(q * len(values))-1]:.3f}"
                                  for key, q in zip(("p50", "p95", "p99", "p99.9", "max"),
                                                    (.5, .95, .99, .999, 1))),
                  f"share={sum(values)/duration:.2%}" if duration else "")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path")
    parser.add_argument("--fs", type=float, default=1250e6)
    args = parser.parse_args()
    if not args.fs > 0:
        parser.error("positive fs required")

    def records():
        prior = deque()
        with open(args.path, newline="") as stream:
            for row in csv.DictReader(stream):
                r = {k: int(v) for k, v in row.items()}
                if prior is not None:
                    while prior and prior[0]["t_recv_exit_ns"] < r["t_recv_exit_ns"] - 50000000:
                        prior.popleft()
                    if r["flags"] & 1:
                        summarize("before_first_retained_overflow", prior, args.fs)
                        prior = None
                    else:
                        prior.append(r)
                yield r
    summarize("all", records(), args.fs)


if __name__ == "__main__":
    main()
