import csv
import math
import tkinter as tk
from collections import Counter
from pathlib import Path
from tkinter import filedialog, messagebox, ttk


LOAD_COLUMN_PRIORITY = ("load_kalman", "load_filt", "load_mag", "load")


def parse_float(value):
    try:
        if value is None or value == "":
            return None
        text = str(value).strip()
        if text.lower() in {"nan", "none", "-"}:
            return None
        out = float(text)
        return out if math.isfinite(out) else None
    except Exception:
        return None


def read_rows(path):
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def pick_motor(rows, requested):
    if requested:
        return requested.upper()
    counts = Counter(row.get("motor", "") for row in rows if row.get("motor"))
    return counts.most_common(1)[0][0] if counts else ""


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


def filter_motor_rows(rows, motor):
    if not motor:
        return list(rows)
    return [row for row in rows if row.get("motor", "").upper() == motor]


def last_direction_segment(rows, direction):
    target_direction = direction.upper()
    end = None
    for idx in range(len(rows) - 1, -1, -1):
        if rows[idx].get("direction", "").upper() == target_direction:
            end = idx
            break
    if end is None:
        return []

    start = end
    while start > 0 and rows[start - 1].get("direction", "").upper() == target_direction:
        start -= 1
    return rows[start : end + 1]


def filter_view_rows(rows, motor, mode):
    motor_rows = filter_motor_rows(rows, motor)
    if mode == "Last M+ segment":
        return last_direction_segment(motor_rows, "M+")
    if mode == "Last M- segment":
        return last_direction_segment(motor_rows, "M-")
    if mode == "Last direction segment":
        for row in reversed(motor_rows):
            direction = row.get("direction", "").upper()
            if direction:
                return last_direction_segment(motor_rows, direction)
        return []
    return motor_rows


def padded_range(values, min_pad=1.0):
    lo = min(values)
    hi = max(values)
    if lo == hi:
        return lo - min_pad, hi + min_pad
    span = hi - lo
    pad = max(span * 0.08, min_pad)
    return lo - pad, hi + pad


def nice_label(value):
    if abs(value) >= 100:
        return f"{value:.0f}"
    if abs(value) >= 10:
        return f"{value:.1f}"
    return f"{value:.2f}"


class LoadCurveViewerUI:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("Load Curve CSV Viewer")
        self.root.geometry("1280x860")

        self.csv_path_var = tk.StringVar(value="")
        self.motor_var = tk.StringVar(value="")
        self.view_mode_var = tk.StringVar(value="Last M+ segment")
        self.status_var = tk.StringVar(value="Open a CSV exported by load_curve_test_ui.py")
        self.rows = []

        self._build_ui()

    def _build_ui(self):
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(1, weight=1)

        top = ttk.Frame(self.root, padding=10)
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(1, weight=1)

        ttk.Button(top, text="Open CSV", command=self._open_csv).grid(row=0, column=0, padx=(0, 8))
        ttk.Entry(top, textvariable=self.csv_path_var).grid(row=0, column=1, sticky="ew", padx=(0, 8))
        ttk.Label(top, text="Motor").grid(row=0, column=2, padx=(0, 6))
        self.motor_combo = ttk.Combobox(top, textvariable=self.motor_var, state="readonly", width=8)
        self.motor_combo.grid(row=0, column=3, padx=(0, 8))
        ttk.Label(top, text="View").grid(row=0, column=4, padx=(0, 6))
        self.view_combo = ttk.Combobox(
            top,
            textvariable=self.view_mode_var,
            state="readonly",
            width=18,
            values=("Last M+ segment", "Last M- segment", "Last direction segment", "All rows"),
        )
        self.view_combo.grid(row=0, column=5, padx=(0, 8))
        ttk.Button(top, text="Draw", command=self._draw).grid(row=0, column=6, padx=(0, 8))
        ttk.Label(top, textvariable=self.status_var, foreground="#087").grid(
            row=1, column=0, columnspan=7, sticky="w", pady=(8, 0)
        )

        frame = ttk.Frame(self.root, padding=(10, 0, 10, 10))
        frame.grid(row=1, column=0, sticky="nsew")
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(0, weight=1)

        self.canvas = tk.Canvas(frame, bg="white")
        self.canvas.grid(row=0, column=0, sticky="nsew")
        ybar = ttk.Scrollbar(frame, orient="vertical", command=self.canvas.yview)
        ybar.grid(row=0, column=1, sticky="ns")
        xbar = ttk.Scrollbar(frame, orient="horizontal", command=self.canvas.xview)
        xbar.grid(row=1, column=0, sticky="ew")
        self.canvas.configure(yscrollcommand=ybar.set, xscrollcommand=xbar.set)

    def _open_csv(self):
        path = filedialog.askopenfilename(
            title="Open load curve CSV",
            filetypes=[("CSV", "*.csv"), ("All Files", "*.*")],
        )
        if not path:
            return
        self.csv_path_var.set(path)
        try:
            self.rows = read_rows(path)
        except Exception as exc:
            messagebox.showerror("Open Failed", str(exc))
            return

        motors = sorted({row.get("motor", "") for row in self.rows if row.get("motor")})
        self.motor_combo["values"] = motors
        self.motor_var.set(pick_motor(self.rows, ""))
        self.status_var.set(f"Loaded {len(self.rows)} rows. Pick motor and Draw.")
        self._draw()

    def _draw(self):
        path_text = self.csv_path_var.get().strip()
        if not path_text:
            messagebox.showwarning("No CSV", "Open a CSV first.")
            return
        if not self.rows:
            try:
                self.rows = read_rows(path_text)
            except Exception as exc:
                messagebox.showerror("Read Failed", str(exc))
                return

        motor = pick_motor(self.rows, self.motor_var.get())
        load_col = pick_load_column(self.rows)
        view_rows = filter_view_rows(self.rows, motor, self.view_mode_var.get())
        if not view_rows:
            messagebox.showwarning("No Segment", f"No rows found for {motor} / {self.view_mode_var.get()}.")
            return
        load_points = collect_points(view_rows, motor, load_col)
        angle_points = collect_points(view_rows, motor, "actual_deg")

        self.canvas.delete("all")
        width = max(1200, self.canvas.winfo_width() - 20)
        panel_h = 360
        gap = 36
        total_h = panel_h * 2 + gap + 30

        self._draw_curve(load_points, f"{motor} {load_col} vs ServoAbs", "LoadFilt", 10, 10, width, panel_h)
        self._draw_curve(
            angle_points,
            f"{motor} ActualDeg vs ServoAbs",
            "ActualDeg",
            10,
            10 + panel_h + gap,
            width,
            panel_h,
        )
        self.canvas.configure(scrollregion=(0, 0, width + 30, total_h))
        self.status_var.set(
            f"Drawn {motor}; view={self.view_mode_var.get()}; load={load_col}; "
            f"view rows={len(view_rows)} / total rows={len(self.rows)}; points={len(load_points)}"
        )

    def _draw_curve(self, points, title, y_label, x0, y0, width, height):
        c = self.canvas
        pad_l, pad_r, pad_t, pad_b = 78, 28, 42, 52
        plot_x0 = x0 + pad_l
        plot_y0 = y0 + pad_t
        plot_w = width - pad_l - pad_r
        plot_h = height - pad_t - pad_b

        c.create_text(plot_x0, y0 + 16, text=title, anchor="w", fill="#222", font=("Segoe UI", 12, "bold"))
        c.create_rectangle(plot_x0, plot_y0, plot_x0 + plot_w, plot_y0 + plot_h, outline="#d8d8d8")
        c.create_text(plot_x0 + plot_w // 2, y0 + height - 16, text="ServoAbs", fill="#555")
        c.create_text(x0 + 18, plot_y0 + plot_h // 2, text=y_label, fill="#555", angle=90)

        if not points:
            c.create_text(plot_x0 + plot_w // 2, plot_y0 + plot_h // 2, text="No valid points", fill="#888")
            return

        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        min_x, max_x = padded_range(xs, 5.0)
        min_y, max_y = padded_range(ys, 0.5)

        def sx(value):
            return plot_x0 + (value - min_x) / (max_x - min_x) * plot_w

        def sy(value):
            return plot_y0 + plot_h - (value - min_y) / (max_y - min_y) * plot_h

        for i in range(5):
            t = i / 4.0
            gx = plot_x0 + t * plot_w
            gy = plot_y0 + t * plot_h
            c.create_line(gx, plot_y0, gx, plot_y0 + plot_h, fill="#eeeeee")
            c.create_line(plot_x0, gy, plot_x0 + plot_w, gy, fill="#eeeeee")
            x_value = min_x + t * (max_x - min_x)
            y_value = max_y - t * (max_y - min_y)
            c.create_text(gx, plot_y0 + plot_h + 16, text=nice_label(x_value), fill="#777")
            c.create_text(plot_x0 - 40, gy, text=nice_label(y_value), fill="#777")

        coords = []
        step = max(1, len(points) // 1800)
        for x, y in points[::step]:
            coords.extend([sx(x), sy(y)])
        if len(coords) >= 4:
            c.create_line(*coords, fill="#2b74c7", width=2)

        dot_step = max(1, len(points) // 500)
        for x, y in points[::dot_step]:
            px, py = sx(x), sy(y)
            c.create_oval(px - 2, py - 2, px + 2, py + 2, fill="#2b74c7", outline="")

        px, py = sx(points[-1][0]), sy(points[-1][1])
        c.create_oval(px - 4, py - 4, px + 4, py + 4, fill="#d23b3b", outline="")
        c.create_text(plot_x0 + plot_w - 4, y0 + 16, text=f"points: {len(points)}", anchor="e", fill="#777")

    def run(self):
        self.root.mainloop()


def main():
    LoadCurveViewerUI().run()


if __name__ == "__main__":
    main()
