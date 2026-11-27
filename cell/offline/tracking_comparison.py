"""Plot original-denominator maxima from historical and fresh ordered ledgers."""

import argparse
import csv
from html import escape
from pathlib import Path

import run_cell as cell


def records(folder):
    rows = []
    for name in ("trials.csv", "fault_trials.csv"):
        with (folder / name).open(newline="") as stream:
            rows.extend(csv.DictReader(stream))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    candidate_path = parser.parse_args().results.resolve()
    if not candidate_path.is_relative_to(cell.ROOT / "results"):
        parser.error("candidate ledger must be under results/")
    historical = cell.ROOT / "historical/baseline/results"
    old, new = records(historical), records(candidate_path)
    if [row["case_id"] for row in old] != [row["case_id"] for row in new]:
        raise ValueError("ordered case denominators differ")
    left, right, top, bottom = 76, 1100, 64, 366
    limit = cell.TRACKING_TARGET
    ceiling = max(float(row["peak_tracking_mrad"]) for row in [*old, *new] if row.get("peak_tracking_mrad"))
    ceiling = max(ceiling, limit) * 1.09

    def x(index):
        return left + (right - left) * index / (len(old) - 1)

    def y(value):
        return bottom - (bottom - top) * value / ceiling

    boundary = x(len(old) - sum(row["group"] == "native_fault" for row in old) - .5)
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1120 435" role="img"'
           ' aria-labelledby="title desc" font-family="sans-serif">',
           '<title id="title">Native joint tracking by frozen case</title>',
           '<desc id="desc">Original same-tick absolute peaks in campaign order, including home and faults.</desc>',
           '<rect width="1120" height="435" fill="#ffffff"/>',
           '<text x="76" y="29" font-size="20" fill="#182b2d">Native joint tracking by frozen case</text>',
           '<text x="76" y="51" font-size="13" fill="#354c4c">Peak simultaneous joint error (mrad)</text>',
           f'<rect x="{boundary:.2f}" y="{top}" width="{right-boundary:.2f}" height="{bottom-top}" fill="#e9f3ef"/>']
    for value in range(0, int(ceiling) + 1, 5):
        svg.append(f'<path d="M{left} {y(value):.2f}H{right}" stroke="#ccd7d5"/>')
        svg.append(f'<text x="{left-12}" y="{y(value)+4:.2f}" text-anchor="end" font-size="12"'
                   f' fill="#354c4c">{value}</text>')
    svg.append(f'<path d="M{left} {y(limit):.2f}H{right}" stroke="#9e3d30" stroke-width="1.7" stroke-dasharray="6 5"/>')
    svg.append(f'<text x="80" y="{y(limit)-7:.2f}" font-size="12" fill="#913d2f">'
               f'{limit:g} mrad gate [FROM FILE: historical/baseline/A8_OFFLINE_CELL_REPORT.md]</text>')
    for rows, color, provenance in ((old, "#90632e", "[FROM FILE: historical/baseline/results ledgers]"),
                                    (new, "#166d58", "[COMPUTED]")):
        for index, row in enumerate(rows):
            raw = row.get("peak_tracking_mrad")
            if raw:
                label = escape(f"{row['case_id']}: {float(raw):.6f} mrad; {row['peak_phase']}; {row['peak_joint']} {provenance}")
                svg.append(f'<circle cx="{x(index):.2f}" cy="{y(float(raw)):.2f}" r="2" fill="{color}"'
                           f' opacity="0.8"><title>{label}</title></circle>')
    svg.extend(['<text x="76" y="394" font-size="13" fill="#90632e">Historical accepted defaults</text>',
                '<text x="283" y="394" font-size="13" fill="#166d58">Frozen native candidate</text>',
                '<text x="76" y="417" font-size="12" fill="#354c4c">Manifest order, then paired faults (shaded). '
                'Blank positions had no motion evidence.</text>', '</svg>'])
    (candidate_path / "tracking_comparison.svg").write_text("\n".join(svg) + "\n")
    print(f"COMPARISON [COMPUTED]: {len(new)} ordered rows aligned; original same-tick maxima plotted")


if __name__ == "__main__":
    main()
