#!/usr/bin/env python3
"""R049, Figure 1: the protocol in order, with the outcome of each step.

Rules: refine-logs/R049_FIGURES_NOTE.md and R049_FIGURES_ADDENDUM.md. This script reads no data file. The rows below are
constants copied from R043_CLOSING_NOTE.md section 1 as relabelled by R043_ADDENDUM.md
section 2, from R042_NOTE.md for R041, and from the claims ledger for the last column. The
order is the tracker's order; the figure claims no dates and prints no result number.

Run from anywhere:  python3 refine-logs/R049_fig1_protocol.py
Writes R049_fig1_protocol.png and R049_fig1_protocol_rows.tsv beside this script.
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT_PNG = HERE / "R049_fig1_protocol.png"
OUT_TSV = HERE / "R049_fig1_protocol_rows.tsv"

INK, INK_2, GRID = "#191919", "#666666", "#e7e7e7"
# outcome -> (colour, marker, filled). The word is always printed beside the marker.
OUTCOMES = {
    "passed": ("#0aac23", "o", True),
    "done": ("#666666", "o", True),
    "failed": ("#dc3c3d", "X", True),
    "not passed": ("#dc3c3d", "X", True),
    "met under a deviation": ("#fbb315", "^", True),
    "stopped before reading": ("#f18a59", "s", True),
    "not exercised": ("#666666", "o", False),
    "not run": ("#666666", "o", False),
}

# (step, where, runs, outcome, what it left or removed)
ROWS = [
    ("Gate G0: scripted withdrawal", "Gazebo", "R006 to R010", "failed",
     "with G0b: no claim that the withdrawal works\nbeyond one episode under deviation D1"),
    ("Gate G0b: the gate repeated", "Gazebo", "R033, R034", "failed",
     "G0b stays failed"),
    ("Deviation D1: the one missing episode", "Gazebo", "R035", "met under a deviation",
     "claims resting on it carry the deviation's name"),
    ("Calibration of the withdrawal", "kinematic", "R011", "failed",
     "a correction was then pre-stated and tried"),
    ("The calibration's correction", "kinematic", "R011b", "not passed",
     "no kinematic claim about the withdrawal"),
    ("Selection of policy and method on set D", "kinematic", "R014 to R018", "done",
     "the stage1 policy under method P-A was selected;\nit passes under P0 too"),
    ("Freeze of policy, method, sets and criteria", "", "R021, R021a", "done",
     "fixed before sets C and C_turn were opened\n(one test incident disclosed in the notes)"),
    ("Confirmation on C, C_turn and three bands", "kinematic", "R022 to R024", "passed",
     "pass rule met against rule 2;\nthe contract is not shown to be needed"),
    ("Transfer, Part A: the selected method", "Gazebo", "R027 to R029", "stopped before reading",
     "nothing is stated about the selected method\nin Gazebo; two runs stay unread and sealed"),
    ("Transfer, Part B: the monitored method", "Gazebo", "R027, R031, R032", "passed",
     "bar met, for one policy seed; the difference is carried\nby one turning person; the second transfer statement\nis the same comparison"),
    ("The monitor in the transfer runs", "Gazebo", "R030 Part B", "not exercised",
     "no request was made: no claim about the monitor"),
    ("Check of the side the person turns to", "kinematic", "R041", "not run",
     "the scene cannot hold the case: the turn's side\nis not tested and not testable here"),
]

X_STEP, X_WHERE, X_RUNS, X_MARK, X_WORD, X_LEFT = 0.035, 0.335, 0.415, 0.545, 0.56, 0.705


def draw() -> None:
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 8.5})
    n = len(ROWS)
    fig = plt.figure(figsize=(11.5, 0.56 * n + 1.5))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, 1)
    ax.set_ylim(-1.3, n + 0.9)
    ax.axis("off")
    for x, head in ((X_STEP, "Step, in the order it was taken"), (X_WHERE, "Simulator"), (X_RUNS, "Runs"),
                    (X_MARK - 0.006, "Outcome"), (X_LEFT, "What it left, or removed from the claims")):
        ax.text(x, n + 0.25, head, fontsize=8.5, color=INK_2, va="center")
    ax.plot([0.02, 0.985], [n - 0.3, n - 0.3], color="#c2c2c2", linewidth=0.8)
    ax.plot([0.022, 0.022], [0.0, n - 1.0], color="#c2c2c2", linewidth=1.2)  # the order, top to bottom
    for i, (step, where, runs, outcome, left) in enumerate(ROWS):
        y = n - 1 - i
        colour, marker, filled = OUTCOMES[outcome]
        ax.plot(0.022, y, marker="o", markersize=4, color="#c2c2c2")
        ax.text(X_STEP, y, step, color=INK, va="center")
        ax.text(X_WHERE, y, where, color=INK_2, va="center")
        ax.text(X_RUNS, y, runs, color=INK_2, va="center")
        ax.plot(X_MARK, y, marker=marker, markersize=8, linestyle="none", markeredgewidth=1.4,
                markerfacecolor=colour if filled else "white", markeredgecolor=colour)
        ax.text(X_WORD, y, outcome, color=INK, va="center")
        ax.text(X_LEFT, y, left, color=INK, va="center", linespacing=1.25)
        if i:
            ax.plot([0.035, 0.985], [y + 0.5, y + 0.5], color=GRID, linewidth=0.6)
    ax.text(0.5, -0.95,
            "Simulation only, with a scripted person. Every criterion was written, checksummed and committed before the rows it governs "
            "were read,\nwith the exceptions the notes disclose. Failures and stops are results and stay in the record.",
            ha="center", va="center", fontsize=8, color=INK_2)
    fig.savefig(OUT_PNG, dpi=200, metadata={"Software": None})


def dump() -> None:
    lines = ["step\tsimulator\truns\toutcome\tleft_or_removed"]
    for step, where, runs, outcome, left in ROWS:
        lines.append("\t".join((step, where, runs, outcome, left.replace("\n", " "))))
    OUT_TSV.write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    dump()
    draw()
    print(f"drew {len(ROWS)} steps; wrote {OUT_PNG.name} and {OUT_TSV.name}")
