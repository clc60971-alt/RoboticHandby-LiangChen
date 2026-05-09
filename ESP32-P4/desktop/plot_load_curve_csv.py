import argparse
import csv
import math
from collections import Counter
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


LOAD_COLUMN_PRIORITY = ("load_kalman", "load_filt", "load_mag", "load")


def parse_float(value):
    try:
        if value is None or value == "":
            return None
        value = str(value).strip()
        if value.lower() in {"nan", "none", "-"}:
            return None
        out = float(value)
        if not math.isfinite(out):
            return None
        return out
    except Exception:
        return None


def read_rows(path):
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def pick_motor(rows, requested):
    if requested:
        return requested.upper()
    counts = Counter(row.get("motor", "") for row in rows if row.get("motor"))
    if not counts:
        return ""
    return counts.most_common(1)[0][0]


def pick_load_column(rows):
    if not rows:
        return "load"
    fields = set(rows[0].keys())
    for name in LOAD_COLUMN_PRIORITY:
        if name in fields:
            return name
    return "load"


def collect_points(rows, motor, y_key):
    points = []
    for row in rows:
        if motor and row.get("motor", "").upper() != motor:
            continue
        x = parse_float(row.get("servo_abs"))
        y = parse_float(row.get(y_key))
        if x is None or y is None:
            continue
        points.append((x, y))
    return points


def padded_range(values, min_pad=1.0):
    lo = min(values)
    hi = max(values)
    if lo == hi:
        lo -= min_pad
        hi += min_pad
    span = hi - lo
    pad = max(span * 0.12, min_pad)
    return lo - pad, hi + pad


def nice_label(value):
    if abs(value) >= 100:
        return f"{value:.0f}"
    if abs(value) >= 10:
        return f"{value:.1f}"
    return f"{value:.2f}"


def load_font(size=22):
    candidates = [
        r"C:\Windows\Fonts\arial.ttf",
        r"C:\Windows\Fonts\segoeui.ttf",
    ]
    for candidate in candidates:
        try:
            return ImageFont.truetype(candidate, size)
        except Exception:
            pass
    return ImageFont.load_default()


def draw_curve(points, title, y_label, output_path, width=1800, height=650):
    img = Image.new("RGB", (width, height), "white")
    draw = ImageDraw.Draw(img)
    font = load_font(22)
    small = load_font(18)

    pad_l, pad_r, pad_t, pad_b = 95, 45, 70, 75
    plot_w = width - pad_l - pad_r
    plot_h = height - pad_t - pad_b

    draw.rectangle((pad_l, pad_t, width - pad_r, height - pad_b), outline="#d8d8d8", width=2)
    draw.text((pad_l, 20), title, fill="#222", font=font)
    draw.text((pad_l + plot_w // 2 - 45, height - 42), "ServoAbs", fill="#555", font=small)
    draw.text((16, pad_t + plot_h // 2 - 14), y_label, fill="#555", font=small)

    if not points:
        draw.text((width // 2 - 120, height // 2), "No valid points", fill="#888", font=font)
        img.save(output_path)
        return output_path

    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    min_x, max_x = padded_range(xs, 5.0)
    min_y, max_y = padded_range(ys, 0.5)

    def sx(x):
        return pad_l + (x - min_x) / (max_x - min_x) * plot_w

    def sy(y):
        return pad_t + plot_h - (y - min_y) / (max_y - min_y) * plot_h

    for i in range(5):
        t = i / 4
        x = pad_l + t * plot_w
        y = pad_t + t * plot_h
        draw.line((x, pad_t, x, height - pad_b), fill="#eeeeee", width=1)
        draw.line((pad_l, y, width - pad_r, y), fill="#eeeeee", width=1)
        y_value = max_y - t * (max_y - min_y)
        x_value = min_x + t * (max_x - min_x)
        draw.text((pad_l - 82, y - 10), nice_label(y_value), fill="#777", font=small)
        draw.text((x - 35, height - pad_b + 14), nice_label(x_value), fill="#777", font=small)

    coords = [(sx(x), sy(y)) for x, y in points]
    if len(coords) >= 2:
        draw.line(coords, fill="#2b74c7", width=2)
    for x, y in coords[:: max(1, len(coords) // 500)]:
        draw.ellipse((x - 2, y - 2, x + 2, y + 2), fill="#2b74c7")
    x, y = coords[-1]
    draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill="#d23b3b")

    draw.text((width - pad_r - 210, 22), f"points: {len(points)}", fill="#777", font=small)
    img.save(output_path)
    return output_path


def stack_images(top_path, bottom_path, output_path):
    top = Image.open(top_path).convert("RGB")
    bottom = Image.open(bottom_path).convert("RGB")
    width = max(top.width, bottom.width)
    out = Image.new("RGB", (width, top.height + bottom.height + 20), "white")
    out.paste(top, (0, 0))
    out.paste(bottom, (0, top.height + 20))
    out.save(output_path)
    return output_path


def safe_stem(path):
    return Path(path).stem.replace(" ", "_")


def main():
    parser = argparse.ArgumentParser(description="Plot load curve CSV exported by load_curve_test_ui.py")
    parser.add_argument("csv_path", help="CSV file path")
    parser.add_argument("--motor", default="", help="Motor label, e.g. M10. Defaults to most common motor in CSV.")
    parser.add_argument("--out-dir", default="", help="Output directory. Defaults to CSV parent directory.")
    args = parser.parse_args()

    csv_path = Path(args.csv_path)
    rows = read_rows(csv_path)
    motor = pick_motor(rows, args.motor)
    load_col = pick_load_column(rows)

    out_dir = Path(args.out_dir) if args.out_dir else csv_path.parent
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = safe_stem(csv_path)

    load_points = collect_points(rows, motor, load_col)
    angle_points = collect_points(rows, motor, "actual_deg")

    load_png = out_dir / f"{stem}_{motor}_{load_col}_vs_servoabs.png"
    angle_png = out_dir / f"{stem}_{motor}_actualdeg_vs_servoabs.png"
    combined_png = out_dir / f"{stem}_{motor}_combined.png"

    draw_curve(load_points, f"{motor} {load_col} vs ServoAbs", load_col, load_png)
    draw_curve(angle_points, f"{motor} ActualDeg vs ServoAbs", "ActualDeg", angle_png)
    stack_images(load_png, angle_png, combined_png)

    print(f"motor={motor}")
    print(f"load_column={load_col}")
    print(f"load_png={load_png}")
    print(f"angle_png={angle_png}")
    print(f"combined_png={combined_png}")


if __name__ == "__main__":
    main()
