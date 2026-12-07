# Baseline tables for the paper (built 8 Dec 2026)

Files: `runs.csv` (one line per scored run), `paper.csv` (Switch-SLAM Table II), `make_tables.py` (builds the rest),
`summary.csv`, `table_baselines.tex` (main table, paper protocol), `table_nonstock.tex` (every other row, labelled).
Rebuild after adding runs: `python3 make_tables.py`.

## Provenance and check still owed
The run values were transcribed from the project notes (Stock_Baselines_Long_Corridor_First_Runs, _Multi_Floor_First_Runs,
Stock_Baselines_Final_Status_3Dec and the LVI-SAM tune reports), not from the run folders. Before submission every line must be
checked against `~/sw_base/PROGRESS.md` and the run folders on the laptop. Batch labels: `nov27` = first harness (this repo's
`fusion_v4/stock_*`, loop closure off); `dec2to3` = laptop branch long-corridor-baselines-2dec (loop closure at the upstream
default, on, for LIO-SAM and LVI-SAM); `dec3` = LVI-SAM and FAST-LIVO tuning batches. Exact dates inside the Dec batches are not
in the notes.

## Rows
- `stock_paper`: Switch-SLAM Section IV-A protocol: no loop closure, no GNSS, real-time replay. For LIO-SAM and LVI-SAM only
  the nov27 runs qualify (both loop switches off: LIO-SAM `loopClosureEnableFlag`; LVI-SAM `loopClosureEnableFlag` and
  `loop_closure: 0`). R3LIVE, R2LIVE and FAST-LIVO have no loop closure, so all their stock runs qualify.
- `stock_upstream`: loop closure on, otherwise stock.
- `tuned_*`: config values changed, code untouched. `patched_guard`: R3LIVE source changed (one guard).

## Cell rule
Mean RMSE / mean max over passed runs, with passed/total. "-" when no run passed. Set before the summary was looked at.

## Runs still needed for n = 3 under the paper protocol
MF LIO-SAM +2, MF LVI-SAM +2, LC LVI-SAM +2, LC R3LIVE +1, MF FAST-LIVO +2 (9 runs). R2LIVE already has 4 per sequence.
