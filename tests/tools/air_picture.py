"""Draw one transfer_sweep timeline. Run air_picture.py INPUT.csv OUTPUT.svg."""

from collections import Counter
import csv
from html import escape
from pathlib import Path
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from air_rows import SAMPLE_RATE, slices  # noqa: E402


# View box units. Both lanes, including every silence, have one linear scale.
LEFT = 110
SPAN = 960
LANES = (("A", 168), ("B", 230))
COLORS = {
    "useful": "#087f71", "redundant": "#73c8bf", "duplicate": "#8a63bd",
    "refused": "#c75125", "lost": "#e36e61", "deaf": "#9e455d",
    "data_head": "#365c72", "control": "#465ece", "ack": "#cc8b1c",
    "late": "#9542af", "both_keyed": "#b12333", "open": "#743b2a",
    "keying": "#8296ad", "listen": "#d3e8f6", "turnaround": "#cdd3e0",
    "dead": "#e9d7c2", "close": "#c0dde1",
}
LABELS = {"data_head": "DATA overhead", "ack": "ACK", "dead": "Dead air",
          "close": "After last key", "keying": "Keying / recovery",
          "both_keyed": "Both keyed", "open": "Open key", "late": "Late key"}


def label(category):
    return LABELS.get(category, category.capitalize())


def text(x, y, value, style="", anchor="start"):
    return f'<text x="{x}" y="{y}" class="{style}" text-anchor="{anchor}">{escape(value)}</text>'


def duration(samples):
    seconds = samples / SAMPLE_RATE
    if seconds >= 100000:
        return f"{seconds:.4g} s"
    return f"{seconds:,.3f} s" if seconds >= 0.001 else f"{samples} smp"


def header(height, end):
    yield f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1120 {height}" role="img">'
    yield '<title>ProjectUltra • Two-station call timeline</title>'
    yield ('<desc>Air sample intervals by physical station. Both lanes share silent intervals. '
           'The list below counts each interval once. Hover for exact samples and details.</desc>')
    yield """<style>
text {font: 16px 'Segoe UI',sans-serif; fill:#162e45; font-variant-numeric:tabular-nums}
.heading {font-size:32px; font-weight:650; letter-spacing:-.6px}
.sub {font-size:14px; fill:#455c71}
.tag {font-size:13px; fill:#087165; font-weight:700; letter-spacing:1.7px}
.strong {font-size:18px; font-weight:650}
.scale {font-size:13px; fill:#516276}
g[data-start]:hover rect {stroke:#0c1d34; stroke-width:1.5}
</style>"""
    yield '<rect width="100%" height="100%" fill="#fff"/>'
    yield text(48, 42, "PROJECTULTRA    /    TRANSFER SWEEP", "tag")
    yield text(46, 88, "Call timeline", "heading")
    yield text(1070, 42, f"{end:,} air samples   /   {SAMPLE_RATE:,} Hz", "sub", "end")
    yield text(1070, 88, duration(end), "heading", "end")


def ticks(end):
    # Leave at least 105 view box units per label. Keep subsecond axes exact.
    unit, suffix = (1, "smp") if end < SAMPLE_RATE else (SAMPLE_RATE, "s")
    limit = SPAN // 105
    step = 10 ** (len(str(max(1, end // (unit * limit)))) - 1)
    spacing = next(step * k for k in (1, 2, 5, 10) if step * k * unit * limit >= end)
    for value in range(0, end // unit + 1, spacing):
        yield LEFT + SPAN * value * unit / end, f"{value:.6g} {suffix}"


def grid(end):
    for station, y in LANES:
        yield f'<rect x="{LEFT}" y="{y}" width="{SPAN}" height="38" fill="#f0f4f8"/>'
        yield text(60, y + 25, station, "strong")
    for x, stamp in ticks(end):
        yield text(x, 149, stamp, "scale", "middle")
        yield f'<path d="M{x} 158v122" stroke="#d4dde5"/>'
    yield text(48, 314, "Shared silence spans both lanes. Hover for the exact samples and frame detail.", "sub")
    yield '<path d="M802 308h22" stroke="#233855" stroke-width="4"/>'
    yield text(832, 313, "Deaf", "sub")
    yield '<path d="M932 308h22" stroke="#d53421" stroke-width="4"/>'
    yield text(962, 313, "Clipped", "sub")
    yield '<path d="M48 342h1022" stroke="#d4dde5"/>'
    yield text(48, 381, "Time by category", "strong")
    yield text(1070, 381, "Each interval counts once", "sub", "end")


def interval(part, end):
    x = LEFT + SPAN * part.start / end
    width = SPAN * (part.end - part.start) / end
    yield (f'<g data-start="{part.start}" data-end="{part.end}" '
           f'data-station="{part.station}" data-category="{part.category}">')
    key = part.kind + (" R" + part.rung if part.rung else "")
    title = f"{part.station or 'Silence'} · {label(part.category)} {key}".strip()
    yield (f"<title>{title} · [{part.start}, {part.end}) · "
           f"{duration(part.end - part.start)}\n{escape(part.detail)}</title>")
    flags = part.detail.split()
    for station, y in LANES:
        if station in (part.station or "AB"):
            yield (f'<rect data-lane="{station}" x="{x}" y="{y}" width="{width}" '
                   f'height="38" fill="{COLORS[part.category]}"/>')
        # The affected radio can be opposite the one charged for airtime.
        for flag, offset, color in (("deaf", 41, "#233855"), ("clipped", 47, "#d53421")):
            if f"{flag}={station}" in flags or f"{flag}=AB" in flags:
                yield (f'<rect data-flag="{flag}" data-radio="{station}" '
                       f'x="{x}" y="{y + offset}" width="{width}" '
                       f'height="4" fill="{color}"/>')
    yield "</g>"


def legend(totals):
    end = sum(totals.values())
    for i, (category, count) in enumerate(totals.most_common()):
        x = 48 + (i % 3) * 352
        y = 424 + (i // 3) * 46
        percent = 100 * count / end
        share = f"{percent:.1f}%" if percent >= 0.1 else "<0.1%"
        yield f'<g><title>{category} · {count:,} air samples</title>'
        yield (f'<rect x="{x}" y="{y - 12}" width="12" height="12" rx="2" '
               f'fill="{COLORS[category]}"/>')
        yield text(x + 22, y, label(category))
        yield text(x + 248, y, duration(count), "sub", "end")
        yield text(x + 318, y, share, "sub", "end")
        yield "</g>"


def picture(path):
    parts = list(slices(path))
    end = parts[-1].end
    totals = Counter()
    for part in parts:
        totals[part.category] += part.end - part.start
    height = 424 + 46 * ((len(totals) + 2) // 3)
    lines = list(header(height, end))
    lines.extend(grid(end))
    for part in parts:
        lines.extend(interval(part, end))
    lines.extend(legend(totals))
    lines.append("</svg>")
    return "\n".join(lines) + "\n"


def main(source, output):
    drawing = picture(source)
    with output.open("x", encoding="utf-8", newline="\n") as stream:
        stream.write(drawing)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: air_picture.py INPUT.csv OUTPUT.svg")
    try:
        main(Path(sys.argv[1]), Path(sys.argv[2]))
    except (OSError, ValueError, csv.Error) as error:
        sys.exit(str(error))
