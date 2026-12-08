#!/usr/bin/env python3
"""R049, Figure 2: the comparison by initial-facing band, [kin], five seeds.

Rules: refine-logs/R049_FIGURES_NOTE.md and R049_FIGURES_ADDENDUM.md. Input: refine-logs/R042_descriptive.md only, whose
SHA-256 must equal EXPECTED_SHA256 (the value in R042_NOTE.sha256); the script stops otherwise.
Nothing is recomputed from raw rows and no file under ~/.ros is read. The only arithmetic is
the mean of the five "pairs per seed" counts.

Run from anywhere:  python3 refine-logs/R049_fig2_bands.py
Writes R049_fig2_bands.png and R049_fig2_bands_values.tsv beside this script.
"""
import hashlib
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
TABLE = HERE / "R042_descriptive.md"
EXPECTED_SHA256 = "24ab4b1f97ccdbd3bbff530e31a5efdc40b1db26ee795c62d85af39b35c71232"
OUT_PNG = HERE / "R049_fig2_bands.png"
OUT_TSV = HERE / "R049_fig2_bands_values.tsv"

SETS = {"C": "## 2. [kin] C:", "C_turn": "## 2. [kin] C_turn:"}
REFERENCES = {
    "rule 2 as it is": "### against rule 2 as it is",
    "rule 3, P-A": "### against rule 3, P-A",
    "rule 4, P-A": "### against rule 4, P-A",
}
SMALL_N = 5.0  # bands with fewer pairs per seed are drawn hollow

INK, INK_2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
STYLE = {  # reference -> (colour, marker, vertical offset inside the band's line)
    "rule 2 as it is": ("#257de0", "o", 0.22),
    "rule 3, P-A": ("#f47230", "s", 0.0),
    "rule 4, P-A": ("#00b894", "^", -0.22),
}
POLICY_STYLE = (INK, "D")


def read_table() -> list[dict]:
    data = TABLE.read_bytes()
    found = hashlib.sha256(data).hexdigest()
    if found != EXPECTED_SHA256:
        sys.exit(f"{TABLE.name}: SHA-256 is {found}, expected {EXPECTED_SHA256}. Not drawn.")
    rows, current_set, current_ref = [], None, None
    for line in data.decode("utf-8").splitlines():
        if line.startswith("## "):
            current_set = next((k for k, h in SETS.items() if line.startswith(h)), None)
            current_ref = None
        elif line.startswith("### "):
            current_ref = next((k for k, h in REFERENCES.items() if line.strip() == h), None)
        elif line.startswith("|") and current_set and current_ref:
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            if cells[0].startswith("initial facing") or set(cells[0]) <= {"-"}:
                continue
            pairs = [int(x) for x in cells[2].split(",")]
            share_policy, share_ref = (float(x) for x in cells[7].split("/"))
            rows.append({
                "set": current_set, "reference": current_ref,
                "band": cells[0], "sign": cells[1],
                "n": sum(pairs) / len(pairs),
                "d_outside": float(cells[4]), "d_window": float(cells[6]),
                "share_policy": share_policy, "share_ref": share_ref,
            })
    if not rows:
        sys.exit("no rows parsed")
    return rows


def band_label(row: dict) -> str:
    if row["band"] == "all":
        return f"all persons  (n {row['n']:.0f})"
    return f"{row['band'].replace(' to ', '–')}°, {row['sign']}  (n {row['n']:.0f})"


def draw(rows: list[dict]) -> None:
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 8.5,
                         "axes.edgecolor": AXIS, "axes.linewidth": 0.8})
    fig, axes = plt.subplots(2, 3, figsize=(11.5, 7.6), gridspec_kw={"wspace": 0.12, "hspace": 0.42})
    titles = [
        "a  Time outside the ±70° limit:\n    policy minus reference (s)",
        "b  Delivery window:\n    policy minus reference (s)",
        "c  Share of the delivery outside the limit",
    ]
    for r, set_name in enumerate(SETS):
        base = [x for x in rows if x["set"] == set_name and x["reference"] == "rule 2 as it is"]
        keys = [(x["band"], x["sign"]) for x in base]
        ypos = {k: len(keys) - 1 - i for i, k in enumerate(keys)}
        for c in range(3):
            ax = axes[r][c]
            ax.set_yticks(list(ypos.values()))
            ax.set_yticklabels([band_label(x) for x in base] if c == 0 else [], color=INK)
            ax.set_ylim(-0.6, len(keys) - 0.1)
            ax.grid(axis="x", color=GRID, linewidth=0.8)
            ax.set_axisbelow(True)
            ax.tick_params(axis="both", length=0, colors=INK_2)
            for side in ("top", "right", "left"):
                ax.spines[side].set_visible(False)
            for y in ypos.values():
                ax.axhline(y, color=GRID, linewidth=0.6, zorder=0)
            if r == 0:
                ax.set_title(titles[c], loc="left", fontsize=9, color=INK)
        for c, field in enumerate(("d_outside", "d_window")):
            ax = axes[r][c]
            ax.axvline(0, color=AXIS, linewidth=1.0, zorder=1)
            for x in rows:
                if x["set"] != set_name or (x["band"], x["sign"]) not in ypos:
                    continue
                colour, marker, dy = STYLE[x["reference"]]
                hollow = x["n"] < SMALL_N
                ax.plot(x[field], ypos[(x["band"], x["sign"])] + dy, marker=marker, markersize=6.5,
                        markerfacecolor="white" if hollow else colour, markeredgecolor=colour,
                        markeredgewidth=1.3, linestyle="none", zorder=3)
            if c == 0:
                top = next(x for x in base if x["band"] == "all")
                ax.annotate(f"{top['d_outside']:+.1f} s: the pre-stated primary",
                            (top["d_outside"], ypos[("all", "all")] + 0.22), xytext=(0, 7),
                            textcoords="offset points", va="bottom", ha="center", fontsize=8, color=INK)
        ax = axes[r][2]
        ax.set_xlim(-0.03, 1.03)
        for x in base:
            y = ypos[(x["band"], x["sign"])]
            hollow = x["n"] < SMALL_N
            ax.plot([x["share_policy"], x["share_ref"]], [y, y], color=AXIS, linewidth=1.5, zorder=2)
            for value, (colour, marker) in ((x["share_ref"], STYLE["rule 2 as it is"][:2]),
                                            (x["share_policy"], POLICY_STYLE)):
                ax.plot(value, y, marker=marker, markersize=6.5, linestyle="none", zorder=3,
                        markerfacecolor="white" if hollow else colour, markeredgecolor=colour,
                        markeredgewidth=1.3)
        axes[r][0].text(-0.02, 1.02, f"Set {set_name}", transform=axes[r][0].transAxes,
                        ha="right", va="bottom", fontsize=10, fontweight="bold", color=INK)

    handles = [plt.Line2D([], [], marker=m, color=col, linestyle="none", markersize=6.5, label=name)
               for name, (col, m, _) in STYLE.items()]
    handles.append(plt.Line2D([], [], marker=POLICY_STYLE[1], color=POLICY_STYLE[0], linestyle="none",
                              markersize=6.5, label="the policy (panel c)"))
    handles.append(plt.Line2D([], [], marker="o", markerfacecolor="white", markeredgecolor=INK_2,
                              linestyle="none", markersize=6.5, label="hollow: fewer than 5 pairs per seed"))
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False, fontsize=8.5,
               bbox_to_anchor=(0.5, 0.045))
    fig.text(0.5, 0.012,
             "[kin], five seeds, mean of seeds, pairs both deciders delivered; frozen policy under P-A at 0. "
             "Negative = policy shorter. n = mean pairs per seed against rule 2.\nThe two 'all persons' values against rule 2 in panel a are the pre-stated primary (ledger sentences 1 and 2). "
             "The by-band split, the delivery window and the share are post hoc, descriptive, with no criterion.",
             ha="center", va="bottom", fontsize=8, color=INK_2)
    fig.subplots_adjust(left=0.19, right=0.985, top=0.92, bottom=0.14)
    fig.savefig(OUT_PNG, dpi=200, metadata={"Software": None})


def dump(rows: list[dict]) -> None:
    cols = ["set", "reference", "band", "sign", "n", "d_outside", "d_window", "share_policy", "share_ref"]
    lines = ["\t".join(cols)]
    for x in rows:
        lines.append("\t".join(f"{x[c]:.1f}" if c == "n" else str(x[c]) for c in cols))
    OUT_TSV.write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    table_rows = read_table()
    dump(table_rows)
    draw(table_rows)
    print(f"read {len(table_rows)} rows from {TABLE.name}; wrote {OUT_PNG.name} and {OUT_TSV.name}")
