#!/usr/bin/env python3
"""Build the baseline comparison tables from runs.csv and paper.csv.

Cell rule (fixed before looking at the summary): a run passes if no node died, enough scans produced a pose
and max error <= 100 m (the failure rule in Stock_Baselines_Final_Status_3Dec). A cell shows the mean RMSE and
mean max over the PASSED runs and the pass count k/n. A cell with 0 passed runs shows "-", as in Switch-SLAM Table II.
Outputs: summary.csv, table_baselines.tex (main table: paper protocol, loop closure off) and
table_nonstock.tex (every other row, labelled).
usage: python3 make_tables.py   (run inside this folder)
"""
import csv
from collections import OrderedDict

SEQ = OrderedDict([("MF", "Multi Floor"), ("LC", "Long Corridor")])
METHODS = ["LIO-SAM", "LVI-SAM", "R3LIVE", "R2LIVE", "FAST-LIVO"]
ROW_TEXT = {
    "stock_paper": "stock, paper protocol (no loop closure)",
    "stock_upstream": "stock, upstream default (loop closure on)",
    "tuned_indoor": "tuned: upstream indoor voxel sizes, loops on",
    "tuned_indoor_loopsoff": "tuned: upstream indoor voxel sizes, loops off",
    "tuned_edge02": "tuned: edgeThreshold 0.2 (selected after 6 cycles)",
    "tuned_blind01": "tuned: blind distance 0.1 m",
    "patched_guard": "patched: guard before findFundamentalMat",
}


def load():
    runs = list(csv.DictReader(open("runs.csv")))
    paper = {(r["sequence"], r["method"]): r for r in csv.DictReader(open("paper.csv"))}
    return runs, paper


def summarise(runs):
    groups = OrderedDict()
    for r in runs:
        groups.setdefault((r["sequence"], r["method"], r["row"]), []).append(r)
    out = []
    for (seq, m, row), rs in groups.items():
        ok = [r for r in rs if r["verdict"] == "pass"]
        n, k = len(rs), len(ok)
        mr = sum(float(r["rmse"]) for r in ok) / k if k else None
        mm = sum(float(r["max"]) for r in ok) / k if k else None
        out.append(dict(sequence=seq, method=m, row=row, change=rs[0]["change"], n=n, passed=k,
                        mean_rmse=None if mr is None else round(mr, 2), mean_max=None if mm is None else round(mm, 2)))
    return out


def cell(s):
    if s is None:
        return "n/a"
    if s["passed"] == 0:
        return "- (0/%d)" % s["n"]
    return "%.2f / %.2f (%d/%d)" % (s["mean_rmse"], s["mean_max"], s["passed"], s["n"])


def pcell(p):
    return "-" if not p or not p["rmse"] else "%s / %s" % (p["rmse"], p["max"])


def main():
    runs, paper = load()
    summ = summarise(runs)
    with open("summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summ[0].keys()))
        w.writeheader()
        w.writerows(summ)
    by = {(s["sequence"], s["method"], s["row"]): s for s in summ}

    lines = [r"\begin{table}[t]", r"\centering",
             r"\caption{Stock baselines under the Switch-SLAM protocol (no loop closure, replay at 1.0x). "
             r"Cells: mean RMSE / mean max ATE in m over passed runs (passed/total). "
             r"``-'' = no run passed (node died, too few poses, or max error above 100 m). "
             r"Paper = Switch-SLAM Table II, mean of three runs on an i7-1165G7.}",
             r"\label{tab:baselines}", r"\begin{tabular}{l" + "ll" * len(SEQ) + "}", r"\hline",
             "Method & " + " & ".join(r"\multicolumn{2}{c}{%s}" % v for v in SEQ.values()) + r" \\",
             " & " + " & ".join("Ours & Paper" for _ in SEQ) + r" \\", r"\hline"]
    for m in METHODS:
        cells = []
        for seq in SEQ:
            cells += [cell(by.get((seq, m, "stock_paper"))), pcell(paper.get((seq, m)))]
        lines.append(m + " & " + " & ".join(cells) + r" \\")
    lines += [r"\hline", r"\end{tabular}", r"\end{table}"]
    open("table_baselines.tex", "w").write("\n".join(lines) + "\n")

    lines = [r"\begin{table}[t]", r"\centering",
             r"\caption{Rows that differ from the Switch-SLAM protocol or from upstream code or parameters. "
             r"Same cell format as Table~\ref{tab:baselines}.}",
             r"\label{tab:baselines_nonstock}", r"\begin{tabular}{ll" + "l" * len(SEQ) + "}", r"\hline",
             "Method & Row & " + " & ".join(SEQ.values()) + r" \\", r"\hline"]
    for m in METHODS:
        rows = [row for row in ROW_TEXT if row != "stock_paper" and any((seq, m, row) in by for seq in SEQ)]
        for row in rows:
            lines.append("%s & %s & " % (m, ROW_TEXT[row]) +
                         " & ".join(cell(by.get((seq, m, row))) for seq in SEQ) + r" \\")
    lines += [r"\hline", r"\end{tabular}", r"\end{table}"]
    open("table_nonstock.tex", "w").write("\n".join(lines) + "\n")
    for s in summ:
        print("%-3s %-9s %-22s %s" % (s["sequence"], s["method"], s["row"], cell(s)))


if __name__ == "__main__":
    main()
