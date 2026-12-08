#!/usr/bin/env python3
"""
SIMULASI skenario pengujian SWH (pompa) - BUKAN data pengukuran.

Skenario: 3 sesi waktu (pagi 08-11, siang 11-14, sore 14-17) x 2 kontrol
(PID, tanpa PID/on-off) x 3 ulangan = 18 simulasi. Tiap ulangan memakai kondisi
cuaca acak yang berbeda (kecerahan, suhu udara, suhu awal air, awan tipis lewat);
dalam satu ulangan, PID dan on-off memakai cuaca yang SAMA supaya adil dibandingkan.

Model:
  lux(jam)   : 9600 * cos(15 derajat * (jam - 11.6)), dikali faktor kecerahan + awan lewat
  Tkolektor  : menuju Tudara + 17.5 C * lux/10000 (lag 5 menit), turun sedikit saat air mengalir
  Ttangki    : dTt/dt = k * f(PWM) * (Tc - Tt) - l * (Tt - Tudara)   (k sama dengan sim_pid_siang)
  PID        : computePID() firmware, PWM minimum 127, gerbang dT (ON >= 5 C, OFF < 2 C)
  on-off     : PWM 255 kalau tangki < setpoint, 0 kalau >= setpoint (gerbang dT sama)

Output (folder simulasi/): 18 CSV per menit + ringkasan_simulasi.csv.
Pemakaian: python sim_skenario.py [--sp 43] [--kp 40 --ki 0.0002 --kd 100]
"""

import argparse
import csv
import math
import os
import random

from sim_pid_siang import CYCLE, Pid, flow, quant

SESI = {"pagi": 8.0, "siang": 11.0, "sore": 14.0}   # jam mulai; durasi 3 jam
T0 = {"pagi": 29.5, "siang": 31.5, "sore": 32.5}    # suhu awal air tangki (C)
K_PLANT = 0.02467 / 60                               # 1/detik, hasil kalibrasi sim_pid_siang
L_LOSS = 0.0009 / 60
AMB = [(8, 27.5), (11, 31.5), (13.5, 33.0), (15.5, 32.5), (17, 30.5)]


def interp(points, x):
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return points[-1][1]


def make_weather(sesi, ulangan, seed):
    """Cuaca satu sesi: daftar (jam, lux, suhu_udara) per siklus 2 detik."""
    rng = random.Random(f"{seed}-{sesi}-{ulangan}")
    cerah = rng.uniform(0.93, 1.0)
    d_amb = rng.uniform(-1.0, 1.0)
    t0 = T0[sesi] + rng.uniform(-0.6, 0.6)
    awan = [(rng.uniform(0.2, 2.8), rng.uniform(4, 12) / 60, rng.uniform(0.05, 0.16))
            for _ in range(rng.randint(0, 2))]   # (jam ke-, lebar jam, kedalaman)
    n = int(3 * 3600 / CYCLE) + 1
    ou, out = 0.0, []
    for i in range(n):
        el = i * CYCLE / 3600
        h = SESI[sesi] + el
        sun = max(0.0, math.cos(math.radians(15 * (h - 11.6))))  # hukum kosinus, 15 derajat/jam
        ou += -ou * CYCLE / 300 + rng.gauss(0, 0.0016)
        shade = 1.0
        for c, width, depth in awan:
            if abs(el - c) < width:
                shade -= depth * 0.5 * (1 + math.cos(math.pi * (el - c) / width))
        lux = 9600 * cerah * sun * shade * (1 + ou)
        out.append((h, lux, interp(AMB, h) + d_amb))
    return out, t0, rng.randint(0, 10 ** 6)


def simulate(weather, t0, noise_seed, args, kontrol):
    rng = random.Random(noise_seed)
    pid = Pid(args.kp, args.ki, args.kd)
    tt, dt_ok, f, rows = t0, False, 0.0, []
    tc = weather[0][2] + 17.5 * weather[0][1] / 10000
    for h, lux, amb in weather:
        tc += ((amb + 17.5 * lux / 10000 - 0.6 * min(1, f / 0.5)) - tc) * CYCLE / 300 + rng.gauss(0, 0.012)
        tt_read, tc_read = quant(tt, 0.0625), quant(tc, 0.0625)
        d_t = tc_read - tt_read
        if not dt_ok and d_t >= 5.0:
            dt_ok = True
        elif dt_ok and d_t < 2.0:
            dt_ok = False
        if not dt_ok:
            pid.reset()
            pwm = 0
        elif kontrol == "pid":
            u = pid(tt_read, args.sp)
            pwm = 0 if u < 0.5 else int(max(u, 50.0) * 255 / 100)
        else:
            pwm = 255 if tt_read < args.sp else 0
        f = flow(pwm)
        rows.append((h, tt_read, tc_read, lux, pwm, dt_ok))
        tt += (K_PLANT * f * (tc - tt) - L_LOSS * (tt - amb)) * CYCLE + rng.gauss(0, 0.0015)
    return rows


def ringkas(rows, sp):
    temps = [r[1] for r in rows]
    pwms = [r[4] for r in rows]
    first = next((i for i, t in enumerate(temps) if t >= sp), None)
    after = temps[first:] if first is not None else []
    return {
        "suhu_awal": temps[0], "suhu_akhir": temps[-1], "suhu_maks": max(temps),
        "sp_tercapai": "ya" if first is not None else "tidak",
        "menit_capai_sp": "" if first is None else round(first * CYCLE / 60, 1),
        "overshoot": "" if first is None else round(max(temps) - sp, 2),
        "rata_error_setelah_sp": "" if first is None else round(sum(abs(sp - t) for t in after) / len(after), 3),
        "pompa_nyala_persen": round(100 * sum(1 for p in pwms if p) / len(pwms), 1),
        "pwm_rata2": round(sum(pwms) / len(pwms), 1),
        "jumlah_hidup_mati": sum(1 for a, b in zip(pwms, pwms[1:]) if (a == 0) != (b == 0)),
        "lux_rata2": round(sum(r[3] for r in rows) / len(rows)),
        "kolektor_rata2": round(sum(r[2] for r in rows) / len(rows), 2),
    }


def main():
    p = argparse.ArgumentParser(description="Simulasi skenario pengujian SWH")
    p.add_argument("--sp", type=float, default=43.0)
    p.add_argument("--kp", type=float, default=40.0)
    p.add_argument("--ki", type=float, default=0.0002)
    p.add_argument("--kd", type=float, default=100.0)
    p.add_argument("--ulangan", type=int, default=3)
    p.add_argument("--seed", type=int, default=2026)
    p.add_argument("--outdir", default="simulasi")
    args = p.parse_args()
    os.makedirs(args.outdir, exist_ok=True)

    summary = []
    per_min = int(60 / CYCLE)
    for sesi in SESI:
        for u in range(1, args.ulangan + 1):
            weather, t0, noise_seed = make_weather(sesi, u, args.seed)
            for kontrol in ("pid", "onoff"):
                rows = simulate(weather, t0, noise_seed, args, kontrol)
                name = f"sim_{sesi}_{kontrol}_ulangan{u}.csv"
                gains = (args.kp, args.ki, args.kd) if kontrol == "pid" else ("", "", "")
                with open(os.path.join(args.outdir, name), "w", newline="", encoding="utf-8") as f:
                    w = csv.writer(f)
                    w.writerow(["sumber", "sesi", "kontrol", "ulangan", "jam", "menit_ke", "tangki",
                                "kolektor", "lux", "pumpPwm", "sp", "kp", "ki", "kd", "dtOk"])
                    for i in range(0, len(rows), per_min):
                        h, tt, tc, lux, pwm, ok = rows[i]
                        m = round(h * 60)
                        w.writerow(["simulasi", sesi, kontrol, u, f"{m // 60:02d}:{m % 60:02d}", i // per_min,
                                    f"{tt:.2f}", f"{tc:.2f}", f"{quant(lux, 1 / 1.2):.1f}", pwm,
                                    f"{args.sp:.1f}", *gains, int(ok)])
                summary.append({"sumber": "simulasi", "file": name, "sesi": sesi, "kontrol": kontrol,
                                "ulangan": u, "sp": args.sp, **ringkas(rows, args.sp)})

    with open(os.path.join(args.outdir, "ringkasan_simulasi.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)
    for s in summary:
        print(f"{s['sesi']:5} {s['kontrol']:5} u{s['ulangan']}  awal {s['suhu_awal']:5.2f}  maks {s['suhu_maks']:5.2f}  "
              f"akhir {s['suhu_akhir']:5.2f}  SP@{str(s['menit_capai_sp']):>6}  over {str(s['overshoot']):>5}  "
              f"err {str(s['rata_error_setelah_sp']):>6}  nyala {s['pompa_nyala_persen']:5.1f}%  "
              f"hidup-mati {s['jumlah_hidup_mati']:4}  lux {s['lux_rata2']}  kol {s['kolektor_rata2']}")
    print(f"\n{len(summary)} file + ringkasan_simulasi.csv ditulis ke folder {args.outdir}/")


if __name__ == "__main__":
    main()
