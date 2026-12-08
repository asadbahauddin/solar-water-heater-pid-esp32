#!/usr/bin/env python3
"""
SIMULASI PID malam (heater) - BUKAN data pengukuran.

Plant heater dimodelkan orde-1 + waktu tunda (FOPDT), parameternya dicocokkan
(least squares) ke rekaman asli alat swh_log_20261011_220645.csv (AUTO_PID malam,
Kp=5 Ki=0.05 Kd=0, SP 40 C):

  T[k+1] = T[k] + a * duty[k - L] - b * (T[k] - Tamb)      (per siklus 2 detik)
  a = 0.00185 C per %duty, b = 0.00094, L = 33 siklus (66 detik), Tamb = 32.3 C

Validasi (Kd=0): simulasi puncak 45.0 C di menit 6.5, alat asli 44.5 C di menit 6.3;
osilasi akhir 39.9-40.1 C dan duty rata-rata ~4% sama dengan rekaman asli.

Kontroler = computePID() firmware (lihat sim_pid_siang.Pid). Kd default 165 dari
Ziegler-Nichols: Td = 0.5 * L = 33 s, Kd = Kp * Td.

Pemakaian: python sim_pid_malam.py [--sp 40] [--kd 165] [-o sim_pid_malam_sp40.csv]
"""

import argparse
import csv
import random
from datetime import datetime, timedelta

from sim_pid_siang import CYCLE, DT_OFF, DT_ON, Pid, quant

A, B, DELAY, T_AMB = 0.0018513, 0.00093826, 33, 32.3


def simulate(args, rng):
    pid = Pid(args.kp, args.ki, args.kd)
    tt, buf, rows = args.t0, [0.0] * DELAY, []
    n = int(args.hours * 3600 / CYCLE) + 1
    for i in range(n):
        tt_read = quant(tt, 0.0625)
        pwm = int(pid(tt_read, args.sp) * 255 / 100)
        buf.append(pwm / 2.55)
        amb = T_AMB - 0.2 * i / n + rng.gauss(0, 0.01)  # ruangan mendingin pelan
        rows.append((i * CYCLE, tt_read, quant(amb, 0.0625), pwm, max(0.0, rng.gauss(0.8, 0.6))))
        tt += A * buf.pop(0) - B * (tt - T_AMB) + rng.gauss(0, 0.004)
    return rows


def export(args, rows, t_start):
    base = args.output.rsplit(".", 1)[0]
    step = max(1, int(args.interval / CYCLE))
    samp = rows[::step]
    times = [t_start + timedelta(seconds=r[0]) for r in samp]
    try:
        if not args.xlsx:
            raise ImportError
        from openpyxl import Workbook
        from openpyxl.chart import LineChart, Reference
        from openpyxl.styles import Alignment, Font, PatternFill
    except ImportError:
        pass  # tanpa --xlsx (atau openpyxl tidak ada): hanya CSV + PNG
    else:
        wb = Workbook()
        ws = wb.active
        ws.title = "Data"
        ws.append(["No", "Waktu", "Suhu Tangki (C)", "Suhu Kolektor (C)", "Setpoint (C)",
                   "Error (C)", "Intensitas Cahaya (lux)", "PWM Heater (0-255)", "Duty Heater (%)"])
        for c in ws[1]:
            c.font = Font(bold=True, color="FFFFFF")
            c.fill = PatternFill("solid", fgColor="1F4E78")
            c.alignment = Alignment(horizontal="center", vertical="center", wrap_text=True)
        for i, (t, r) in enumerate(zip(times, samp)):
            ws.append([i + 1, t.time(), r[1], r[2], args.sp, round(args.sp - r[1], 2),
                       round(quant(r[4], 1 / 1.2), 1), r[3], round(r[3] / 255 * 100, 1)])
        n = len(samp) + 1
        for r in ws.iter_rows(min_row=2, max_row=n):
            r[1].number_format = "hh:mm"
            for c in r[2:6]:
                c.number_format = "0.00"
            for c in r:
                c.alignment = Alignment(horizontal="center")
        for letter, w in zip("ABCDEFGHI", (6, 9, 14, 15, 12, 10, 16, 15, 13)):
            ws.column_dimensions[letter].width = w
        ws.row_dimensions[1].height = 32
        ws.freeze_panes = "A2"
        g = wb.create_sheet("Grafik")
        cats = Reference(ws, min_col=2, min_row=2, max_row=n)
        for title, ytitle, cols, anchor, colors, lim in (
                ("Suhu Tangki, Kolektor dan Setpoint", "Suhu (C)", (3, 4, 5), "A1",
                 ("1F77B4", "D62728", "FF7F0E"), (30, 52)),
                ("PWM Heater (PID Malam)", "PWM (0-255)", (8,), "A20", ("7030A0",), (0, 260))):
            ch = LineChart()
            ch.title, ch.y_axis.title, ch.x_axis.title = title, ytitle, "Waktu"
            ch.height, ch.width = 9, 26
            for c in cols:
                ch.add_data(Reference(ws, min_col=c, min_row=1, max_row=n), titles_from_data=True)
            ch.set_categories(cats)
            ch.x_axis.number_format = "hh:mm"
            ch.x_axis.tickLblSkip = ch.x_axis.tickMarkSkip = max(1, len(samp) // 15)
            ch.x_axis.delete = ch.y_axis.delete = False
            ch.y_axis.scaling.min, ch.y_axis.scaling.max = lim
            for s, color in zip(ch.series, colors):
                s.smooth = False
                s.marker.symbol = "none"
                s.graphicalProperties.line.solidFill = color
                s.graphicalProperties.line.width = 19050
            ch.legend.position = "b"
            g.add_chart(ch, anchor)
        k = wb.create_sheet("Keterangan")
        peak = max(r[1] for r in rows)
        for row in [
            ("SIMULASI - bukan data pengukuran alat", ""),
            ("Mode", "AUTO_PID malam (PID mengatur PWM heater, pompa mati)"),
            ("Setpoint", f"{args.sp:g} C"),
            ("Kp / Ki / Kd", f"{args.kp:g} / {args.ki:g} / {args.kd:g}"),
            ("Periode kontrol", f"2 detik (data dicatat tiap {args.interval:g} detik)"),
            ("PWM heater", "8-bit 0-255"),
            ("Model plant", "orde-1 + waktu tunda 66 s, parameter dicocokkan ke rekaman asli "
                            "swh_log_20261011_220645.csv"),
            ("Suhu puncak", f"{peak:.2f} C (overshoot {peak - args.sp:.2f} C)"),
        ]:
            k.append(row)
        k["A1"].font = Font(bold=True, color="C00000", size=12)
        for c in k["A"][1:]:
            c.font = Font(bold=True)
        k.column_dimensions["A"].width = 18
        k.column_dimensions["B"].width = 95
        wb.save(base + ".xlsx")
        print(f"Ditulis: {base}.xlsx")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.dates as mdates
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib tidak ada -> .png dilewati")
        return
    fig, (a, c) = plt.subplots(2, 1, sharex=True, figsize=(11, 7),
                               gridspec_kw={"height_ratios": [3, 1.6]})
    a.plot(times, [r[1] for r in samp], color="tab:blue", lw=1.8, label="Suhu tangki")
    a.plot(times, [r[2] for r in samp], color="tab:red", lw=1.2, label="Suhu kolektor")
    a.axhline(args.sp, color="tab:orange", lw=1.5, ls="--", label=f"Setpoint {args.sp:g} °C")
    a.set_ylabel("Suhu (°C)")
    a.legend(loc="lower right", fontsize=9)
    c.step(times, [r[3] for r in samp], where="post", color="tab:purple", lw=1.2, label="PWM heater")
    c.set_ylabel("PWM (0-255)")
    c.set_ylim(-10, 265)
    c.set_yticks([0, 64, 127, 191, 255])
    c.legend(loc="upper right", fontsize=9)
    c.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M"))
    c.set_xlabel("Waktu")
    for ax in (a, c):
        ax.grid(alpha=0.3)
    fig.suptitle(f"Simulasi PID Malam (Heater) - SP {args.sp:g} °C, "
                 f"Kp={args.kp:g} Ki={args.ki:g} Kd={args.kd:g}", fontsize=12)
    fig.tight_layout()
    fig.savefig(base + ".png", dpi=130)
    print(f"Ditulis: {base}.png")


def main():
    p = argparse.ArgumentParser(description="Simulasi PID malam (heater) SWH")
    p.add_argument("-o", "--output", default=None)
    p.add_argument("--sp", type=float, default=40.0)
    p.add_argument("--kp", type=float, default=5.0)
    p.add_argument("--ki", type=float, default=0.05)
    p.add_argument("--kd", type=float, default=165.0)
    p.add_argument("--t0", type=float, default=34.13, help="suhu awal tangki")
    p.add_argument("--start", default="19:00")
    p.add_argument("--hours", type=float, default=2.5)
    p.add_argument("--interval", type=float, default=60, help="catat tiap N detik (default 60)")
    p.add_argument("--xlsx", action="store_true", help="buat juga file Excel (default: CSV + PNG saja)")
    p.add_argument("--seed", type=int, default=11)
    args = p.parse_args()
    if args.output is None:
        args.output = f"sim_pid_malam_sp{args.sp:g}_kd{args.kd:g}.csv"

    rng = random.Random(args.seed)
    rows = simulate(args, rng)
    t_start = datetime.combine(datetime(2026, 11, 23), datetime.strptime(args.start, "%H:%M").time())
    boot_ms = 187_000 + rng.randint(0, 1999)
    step = max(1, int(args.interval / CYCLE))
    with open(args.output, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["wall_time", "t", "tangki", "kolektor", "lux", "night", "pumpPwm", "heaterPwm",
                    "mode", "dnOverride", "emergency", "sp", "kp", "ki", "kd", "dtOk",
                    "dtOn", "dtOff", "pmin", "luxM", "luxS"])  # kp/ki/kd = PID heater
        for sec, tt, tc, pwm, lux in rows[::step]:
            wall = t_start + timedelta(seconds=sec, milliseconds=rng.randint(150, 1900))
            w.writerow([wall.isoformat(timespec="milliseconds"), boot_ms + int(sec * 1000),
                        f"{tt:.2f}", f"{tc:.2f}", f"{quant(lux, 1 / 1.2):.1f}", 1, 0, pwm,
                        "AUTO_PID", "AUTO", 0, f"{args.sp:.1f}", args.kp, args.ki, args.kd, 0,
                        DT_ON, DT_OFF, 50.0, 10.0, 50.0])
    export(args, rows, t_start)
    temps = [r[1] for r in rows]
    peak = max(temps)
    first = next((r[0] / 60 for r in rows if r[1] >= args.sp), None)
    tail = temps[len(temps) // 2:]
    print(f"Ditulis: {args.output}  ({len(rows[::step])} baris)")
    print(f"SP tercapai menit ke-{first:.1f}, puncak {peak:.2f} C (overshoot {peak - args.sp:.2f} C) "
          f"di menit {temps.index(peak) * CYCLE / 60:.1f}, paruh akhir {min(tail):.2f}-{max(tail):.2f} C")


if __name__ == "__main__":
    main()
