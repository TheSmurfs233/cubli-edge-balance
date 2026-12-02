#!/usr/bin/env python3
# -*- coding: ascii -*-
"""cubli_sim.py -- one runnable model of the whole machine.

This is the simulator the explanations in docs/48 and docs/49 refer to.  It is
the *same* structure as the firmware, only with an ideal plant:

    plant      : I*phi_dd = mgh*sin(phi + zero) - tau + fr
                 J*(phi_dd + omega_dd) = tau - fr            (stiction aware)
    actuator   : tau = clamp(cmd, +/- min(ceiling, back-emf cap))
    balance    : 200 Hz, on a new IMU frame only (ZOH)
                 cmd = sign*[kp*(phi - trim) + kd*phi_d + kw*omega] + ff
    friction ff: tau_f * clamp(omega / 40 rpm) + c_v*omega   (linear band)
    walk       : every 0.5 s (2 Hz): trim -= k*omega_filt*dt, gates + clamp
    safety     : tilt 12 deg / rate 200 deg/s / wheel 1700 rpm trips

Everything SI inside; degrees and rpm only at the edges.

Usage (Windows venv, from the repo root):

    .tmp_env\\venv\\Scripts\\python.exe sim\\cubli_sim.py poles
    .tmp_env\\venv\\Scripts\\python.exe sim\\cubli_sim.py openloop
    .tmp_env\\venv\\Scripts\\python.exe sim\\cubli_sim.py capture
    .tmp_env\\venv\\Scripts\\python.exe sim\\cubli_sim.py zeroerr
    .tmp_env\\venv\\Scripts\\python.exe sim\\cubli_sim.py ff
    .tmp_env\\venv\\Scripts\\python.exe sim\\cubli_sim.py walkfreq
    .tmp_env\\venv\\Scripts\\python.exe sim\\cubli_sim.py walkfilt
    .tmp_env\\venv\\Scripts\\python.exe sim\\cubli_sim.py figures

Each subcommand prints the table the corresponding doc section quotes; the
figures land in sim/figs/s9_*.png.
"""

import math
import sys

import numpy as np

# ---------------------------------------------------------------- plant data
G = 9.81
A_CUBE = 0.104            # edge length [m]
M_CUBE = 0.301 + 0.158    # incl. 4S battery [kg]
H_COM = 0.073             # COM to pivot, user measured [m]
MGH = M_CUBE * G * H_COM  # 0.3287 N.m/rad
J_W = 5.12e-5             # wheel + rotor, measured on the bench (S3)
I_SOLID = (2.0 / 3.0) * M_CUBE * A_CUBE ** 2
I_HOLLOW = (7.0 / 6.0) * M_CUBE * A_CUBE ** 2
I_BODY = I_HOLLOW         # conservative pick until measured (18#T31)

KT = 0.02891              # N.m/A
R_PHASE = 2.3             # ohm
V_LIM = 5.7               # V left after the modulation limit (12 V bus)
I_MAX = 1.20              # A
TAU_PHYS = KT * I_MAX     # 34.7 mN.m
TAU_FRIC = 2.05e-3        # N.m, measured (S3)
OMEGA_STICK = 0.5         # rad/s, static friction can hold below this

# --------------------------------------------------------- control constants
KP, KD, KW = 1.313830, 0.175517, 3.819719e-04     # 1.0x LQR (docs/44 4.3)
BAL_SCALE = 0.7                                    # first-flight derating
CEIL = 28e-3                                       # BAL_MAX_MNM (ripple budget)
SLEW = 3e-3                                        # BAL_SLEW_MNM_STEP per frame
FF_MNM = 2.05e-3                                   # friction feed-forward
FF_BAND = 40.0 * 2.0 * math.pi / 60.0              # rad/s (linear band)
FF_VISC = 3e-6                                     # N.m.s
WALK_K = 1.0e-4                                    # deg per rpm per s
WALK_DT = 0.5                                      # s (2 Hz)
WALK_TAU = 30.0                                    # s low-pass on wheel speed
WALK_DB_RPM = 40.0
WALK_GATE_DEG = 2.0
WALK_STEP_DEG = 0.05
WALK_CLAMP_DEG = 12.0
TRIP_DEG, TRIP_DPS, TRIP_RPM = 12.0, 200.0, 1700.0

RPM = 60.0 / (2.0 * math.pi)
DEG = math.pi / 180.0

GAINS_1_0 = (KP, KD, KW)
GAINS_0_7 = (KP * BAL_SCALE, KD * BAL_SCALE, KW * BAL_SCALE)


def back_emf_cap(omega):
    """Torque the motor can still make at a given wheel speed (12 V bus)."""
    emf = KT * abs(omega)
    i_cap = (V_LIM - emf) / R_PHASE
    i_cap = min(i_cap, I_MAX)
    i_cap = max(i_cap, 0.0)
    return KT * i_cap


# ------------------------------------------------------------------- one run
def run(gains=GAINS_0_7, phi0_deg=0.0, t_end=20.0, frame_dt=5e-3,
        zero_deg=0.0, noise_deg=0.02, bias_dps=0.25, delay_frames=0,
        ceiling_mnm=None, slew_mnm_step=0.0, ff=True,
        walk_hz=2.0, walk_k=WALK_K, walk_tau=WALK_TAU, ext_mnm=0.0,
        inertia=I_BODY, trips=True, trim0_deg=0.0, rigid_wheel=False):
    """Simulate the closed loop and return an (N,6) array.

    columns: t[s], phi[deg], rate[deg/s], rpm, tau[mN.m], trim[deg]

    rigid_wheel=True reproduces the older s4_design.py model, which folds J_w
    into the body inertia (a tighter, pessimistic plant); the default is the
    exact form used on the bench.
    """
    kp, kd, kw = gains
    sign = 1.0
    ceil = (ceiling_mnm * 1e-3) if ceiling_mnm is not None else TAU_PHYS
    slew = slew_mnm_step * 1e-3

    body_i = (inertia + J_W) if rigid_wheel else inertia
    zero = zero_deg * DEG
    phi = phi0_deg * DEG
    rate = 0.0
    omega = 0.0
    trim = trim0_deg * DEG
    omega_filt = 0.0
    cmd_prev = 0.0
    frame_n = 0
    walk_div = max(int(round(1.0 / (walk_hz * frame_dt))), 1) if walk_hz > 0 else 0
    rng = np.random.RandomState(7)
    delay_buf = [0.0] * (delay_frames + 1)
    sub = 10
    h = frame_dt / sub
    out = []
    t = 0.0
    tripped = False
    while t < t_end:
        # ---- sensor frame (200 Hz on the bench, plus noise and bias)
        phi_m = phi + rng.randn() * noise_deg * DEG
        rate_m = rate + bias_dps * DEG + rng.randn() * noise_deg * 10.0 * DEG

        # ---- balance law, exactly as alg_bal.c does it
        u = sign * (kp * (phi_m - trim) + kd * rate_m + kw * omega)
        if ff:
            band = max(-1.0, min(1.0, omega / FF_BAND))
            u += FF_MNM * band + FF_VISC * omega
        if abs(u) < 1e-3:
            u = 0.0
        if slew > 0.0:
            u = max(cmd_prev - slew, min(cmd_prev + slew, u))
        cmd_prev = u
        u = max(-ceil, min(ceil, u))
        saturated = abs(u) >= ceil - 1e-9

        # ---- ZOH / actuator delay
        delay_buf.append(u)
        tau_cmd = delay_buf.pop(0) if delay_frames else u

        # ---- integrate the plant
        for _ in range(sub):
            cap = back_emf_cap(omega)
            tau = max(-cap, min(cap, tau_cmd))
            ext = ext_mnm * 1e-3
            stick = (abs(omega) < OMEGA_STICK) and (abs(tau) <= TAU_FRIC)
            if stick:
                fr = tau
                phi_dd = (MGH * math.sin(phi + zero) - tau + fr + ext) / body_i
                omega_dd = 0.0
            else:
                fr = TAU_FRIC * (1.0 if omega >= 0.0 else -1.0)
                phi_dd = (MGH * math.sin(phi + zero) - tau + fr + ext) / body_i
                omega_dd = (tau - fr) / J_W - phi_dd
            phi += rate * h
            rate += phi_dd * h
            omega = 0.0 if stick else omega + omega_dd * h

        # ---- one walk tick every 0.5 s (2 Hz), the only outer loop
        frame_n += 1
        rpm = omega * RPM
        if walk_div and frame_n % walk_div == 0 and walk_k > 0.0:
            a = WALK_DT / (walk_tau + WALK_DT)
            omega_filt += (rpm - omega_filt) * a
            rel_deg = math.degrees(phi) - math.degrees(trim)
            if (abs(rel_deg) <= WALK_GATE_DEG and not saturated
                    and abs(omega_filt) >= WALK_DB_RPM):
                step = walk_k * omega_filt * WALK_DT
                step = max(-WALK_STEP_DEG, min(WALK_STEP_DEG, step))
                trim -= step * DEG
                lim = WALK_CLAMP_DEG * DEG
                trim = max(-lim, min(lim, trim))

        # ---- protections
        if trips and (abs(math.degrees(phi)) > TRIP_DEG
                      or abs(math.degrees(rate)) > TRIP_DPS
                      or abs(rpm) > TRIP_RPM):
            tripped = True
            out.append((t, math.degrees(phi), math.degrees(rate), rpm,
                        tau_cmd * 1e3, math.degrees(trim)))
            break

        out.append((t, math.degrees(phi), math.degrees(rate), rpm,
                    tau_cmd * 1e3, math.degrees(trim)))
        t += frame_dt
    return np.array(out), tripped


def summary(h, tripped, tail_s=5.0):
    t, phi, rate, rpm, u, trim = h.T
    tail = h[:, 0] >= (h[-1, 0] - tail_s)
    return dict(
        fell=tripped,
        phi_pp=float(np.ptp(phi)),
        phi_end=float(phi[-1]),
        rpm_tail=float(np.mean(rpm[tail])),
        rpm_absmax=float(np.max(np.abs(rpm))),
        trim_end=float(trim[-1]),
        sat_frac=float(np.mean(np.abs(u) >= CEIL * 1e3 - 1e-6)),
    )


# ------------------------------------------------------------------- reports
def cmd_poles():
    """doc 48 section 6.3: closed-loop poles and time constants."""
    def eig(kp, kd, kw, inertia=I_BODY):
        # matches run(): the body equation uses the body inertia alone, the
        # wheel equation uses J_w and picks up -phi_dd as well.
        amat = np.array([[0.0, 1.0, 0.0],
                         [MGH / inertia, 0.0, 0.0],
                         [-MGH / inertia, 0.0, 0.0]])
        bvec = np.array([[0.0], [-1.0 / inertia],
                         [1.0 / J_W + 1.0 / inertia]])
        # the firmware command is u = +kp*phi + kd*rate + kw*omega, and a
        # positive u pushes phi_dd negative (B is negative in the first row),
        # so the closed-loop matrix is A + B*K, not A - B*K.
        kvec = np.array([kp, kd, kw])
        return np.linalg.eigvals(amat + bvec @ kvec.reshape(1, 3))

    print("plant: m=%.3f kg  h=%.3f m  mgh=%.4f N.m/rad  I=%.4e  Jw=%.3e"
          % (M_CUBE, H_COM, MGH, I_BODY, J_W))
    print("open loop unstable pole sqrt(mgh/I) = %.2f rad/s (tau %.3f s)"
          % (math.sqrt(MGH / I_BODY), 1.0 / math.sqrt(MGH / I_BODY)))
    print()
    print("%-8s %-34s %-22s" % ("gains", "poles", "time constants"))
    for tag, g in (("1.0x", GAINS_1_0), ("0.7x", GAINS_0_7)):
        ev = np.sort_complex(eig(*g))
        poles = ", ".join("%.2f%+.2fj" % (e.real, e.imag) if abs(e.imag) > 1e-6
                          else "%.2f" % e.real for e in ev)
        taus = ", ".join("%.3f s" % (-1.0 / e.real) for e in ev)
        print("%-8s %-34s %-22s" % (tag, poles, taus))
    print()
    print("self-checks that must be recomputed whenever a gain changes:")
    print("  saturation angle  CEIL/kp           = %.2f deg (1.0x) / %.2f deg (0.7x)"
          % (math.degrees(CEIL / KP), math.degrees(CEIL / KP / BAL_SCALE)))
    print("  zero error -> rpm (kp/kw)*1deg      = %.0f rpm/deg"
          % (KP / KW * DEG * RPM))
    print("  friction floor    tau_f/kw          = %.0f rpm"
          % (TAU_FRIC / KW * RPM))
    print("  static fall limit asin(tau/mgh)     = %.2f deg (28 mN.m) / %.2f deg (34.7)"
          % (math.degrees(math.asin(CEIL / MGH)),
             math.degrees(math.asin(TAU_PHYS / MGH))))


def cmd_openloop():
    """doc 48 section 2.4: without control the cube is gone in 0.5 s."""
    print("no control, release from 0.5 deg:")
    h, _ = run(gains=(0.0, 0.0, 0.0), phi0_deg=0.5, t_end=2.0, trips=False)
    for row in h[h[:, 0] <= 0.62][::6]:
        print("  t=%4.2f s  phi=%6.2f deg  rate=%7.2f deg/s  rpm=%7.1f"
              % (row[0], row[1], row[2], row[3]))
    idx = np.argmax(np.abs(h[:, 1]) > 12.0)
    print("  crosses the 12 deg trip at t = %.2f s  (time constant 0.133 s)"
          % (h[idx, 0] if idx else float("nan")))
    print()
    print("closed loop (0.7x), release from 0.5 deg:")
    h, fell = run(phi0_deg=0.5, t_end=6.0)
    s = summary(h, fell)
    print("  peak|phi|=%.2f deg  settle to |phi|<0.3 deg by t=%.2f s  end rpm=%+.0f"
          % (np.max(np.abs(h[:, 1])),
             h[np.argmax(np.abs(h[:, 1]) < 0.3)][0] if not fell else -1.0,
             h[-1, 3]))


def _capture_scan(gains, **kw):
    best = 0.0
    for phi0 in np.arange(0.25, 6.01, 0.25):
        h, _ = run(gains=gains, phi0_deg=float(phi0), t_end=12.0,
                   walk_hz=0.0, trips=False, **kw)
        tail = h[int(len(h) * 0.75):, 1]
        if float(np.max(np.abs(tail))) < 0.3:
            best = float(phi0)
        else:
            break
    return best


def cmd_capture():
    """doc 48 section 6.4: the capture window shrinks with the derating."""
    print("design plant (no ceiling, no feed-forward, no slew), 12 s runs,")
    print("criterion: tail |phi| < 0.3 deg:")
    print("%-8s %-12s %-12s" % ("scale", "exact", "rigid-wheel*"))
    for scale in (0.4, 0.5, 0.6, 0.7, 0.85, 1.0):
        g = (KP * scale, KD * scale, KW * scale)
        a = _capture_scan(g)
        b = _capture_scan(g, rigid_wheel=True)
        print("%-8.2f %-12.2f %-12.2f" % (scale, a, b))
    print("  * rigid-wheel folds J_w into the body inertia: pessimistic, and the")
    print("    model the historical BAL_SCALE comment was measured with.")
    print()
    print("as-built (ceiling 28 mN.m, ff on, slew 3 mN.m/frame):")
    print("%-8s %-12s" % ("scale", "exact"))
    for scale in (0.4, 0.7, 1.0):
        g = (KP * scale, KD * scale, KW * scale)
        print("%-8.2f %-12.2f"
              % (scale, _capture_scan(g, ceiling_mnm=28.0, slew_mnm_step=3.0)))
    print()
    print("reading: 0.4x collapses in both models -- arming it is arming a lost loop.")


def cmd_zeroerr():
    """doc 48 section 8.2: wheel speed is a readout of the zero error."""
    print("steady wheel speed vs zero error (walk off, ff on):")
    print("%-10s %-10s %-10s %-12s" % ("zero/deg", "sim rpm", "573*zero", "phi_end"))
    for zero in (0.0, 0.2, 0.5, 1.0, 1.5):
        h, fell = run(zero_deg=zero, t_end=40.0, walk_hz=0.0, phi0_deg=zero,
                      ceiling_mnm=28.0, slew_mnm_step=3.0)
        s = summary(h, fell, tail_s=10.0)
        print("%-10.2f %-10.0f %-10.0f %-12.2f"
              % (zero, s["rpm_tail"], KP / KW * DEG * RPM * zero, s["phi_end"]))
    print("  note: a zero error above CEIL/kp (1.74 deg at 0.7x) saturates the law")
    print("  and cannot be held at all -- that is why trim is learned at engage.")
    print()
    print("same, with the walk enabled (2 Hz, k=1e-4, tau=30 s):")
    print("%-10s %-10s %-10s %-12s" % ("zero/deg", "rpm start", "rpm end", "trim_end"))
    for zero in (0.5, 1.2):
        h, fell = run(zero_deg=zero, t_end=240.0, walk_hz=2.0, phi0_deg=zero,
                      ceiling_mnm=28.0, slew_mnm_step=3.0)
        s = summary(h, fell, tail_s=20.0)
        print("%-10.2f %-10.0f %-10.0f %-12.2f"
              % (zero, h[0, 3], s["rpm_tail"], s["trim_end"]))


def cmd_ff():
    """doc 48 section 9: friction feed-forward removes the 51 rpm floor."""
    print("residual wheel speed with and without friction feed-forward:")
    print("%-14s %-12s %-12s %-12s" % ("case", "ff off rpm", "ff on rpm", "phi pp"))
    for zero in (0.0, 0.3, 1.0):
        h0, _ = run(zero_deg=zero, t_end=40.0, walk_hz=0.0, ff=False, phi0_deg=zero)
        h1, _ = run(zero_deg=zero, t_end=40.0, walk_hz=0.0, ff=True, phi0_deg=zero)
        s0, s1 = summary(h0, False, 10.0), summary(h1, False, 10.0)
        print("%-14s %-12.0f %-12.0f %-12.2f"
              % ("zero=%.1f deg" % zero, s0["rpm_tail"], s1["rpm_tail"], s1["phi_pp"]))
    print()
    print("viscous term only (linear band) vs hard sign():")
    h, _ = run(zero_deg=1.0, t_end=60.0, walk_hz=0.0, ff=True, phi0_deg=1.0)
    print("  phi pp over the last 20 s = %.3f deg (the sign() version rings at ~0.76)"
          % np.ptp(h[h[:, 0] > 40, 1]))


def cmd_walkfreq():
    """doc 48 section 8.5 case A: a 2 Hz outer loop, not 560 Hz."""
    print("cable 12 mN.m; the body leans 2.09 deg against it and the learn")
    print("step left trim at -1.50 (residual 0.59 deg = ~340 rpm of wheel):")
    print("loop as built (ceiling 28, slew 3, ff on), 180 s runs:")
    print("%-10s %-10s %-16s %-11s %-10s"
          % ("tick Hz", "phi pp", "rpm range", "trim end", "verdict"))
    for hz in (2.0, 20.0, 200.0, 560.0):
        h, fell = run(phi0_deg=-2.09, trim0_deg=-1.50, t_end=180.0,
                      walk_hz=hz, ceiling_mnm=28.0, slew_mnm_step=3.0,
                      ext_mnm=12.0)
        s_ = summary(h, fell, tail_s=20.0)
        tail = h[h[:, 0] > h[-1, 0] - 20.0, 1]
        if fell:
            verdict = "FELL"
        elif float(np.ptp(tail)) < 1.5:
            verdict = "stable"
        else:
            verdict = "oscillates"
        rpm_tail = h[h[:, 0] > h[-1, 0] - 20.0, 3]
        print("%-10.0f %-10.2f %-16s %-11.2f %-10s"
              % (hz, float(np.ptp(tail)),
                 "%.0f..%.0f" % (rpm_tail.min(), rpm_tail.max()),
                 s_["trim_end"], verdict))


def cmd_walkfilt():
    """doc 48 section 8.5: what the 30 s low-pass does, and what it cannot."""
    print("cable 12 mN.m, trim learned to -1.50 vs -2.09 true: 240 s runs;")
    print("'flips' = wheel speed sign changes in the last half")
    print("%-8s %-8s %-10s %-8s %-11s" % ("tick Hz", "tau/s", "phi pp", "flips",
                                          "trim end"))
    for hz in (2.0, 560.0):
        for tau in (8.0, 30.0):
            h, fell = run(phi0_deg=-2.09, trim0_deg=-1.50, t_end=240.0,
                          walk_hz=hz, walk_tau=tau, ceiling_mnm=28.0,
                          slew_mnm_step=3.0, ext_mnm=12.0)
            tail = h[h[:, 0] > h[-1, 0] * 0.5]
            if len(tail) == 0:
                tail = h
            flips = int(np.sum(np.diff(np.sign(tail[:, 3])) != 0))
            s_ = summary(h, fell, tail_s=60.0)
            print("%-8.0f %-8.0f %-10.2f %-8d %-11.2f  rpm_end=%+.0f%s"
                  % (hz, tau, float(np.ptp(tail[:, 1])), flips, s_["trim_end"],
                     tail[-1, 3], "  FELL" if fell else ""))


def cmd_figures():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # ---- (1) capture window vs scale
    scales = (0.4, 0.5, 0.6, 0.7, 0.85, 1.0)
    best = [_capture_scan((KP * s_, KD * s_, KW * s_)) for s_ in scales]
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.plot([s * 100 for s in scales], best, "o-", lw=2)
    for s, b in zip(scales, best):
        ax.annotate("%.2f deg" % b, (s * 100, b), textcoords="offset points",
                    xytext=(0, 8), ha="center", fontsize=9)
    ax.set_xlabel("BAL_SCALE [% of the LQR gains]")
    ax.set_ylabel("largest recoverable release angle [deg]")
    ax.set_title("Capture window vs derating (2 deg derating = a lost loop)")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig("sim/figs/s9_1_capture_vs_scale.png", dpi=120)
    plt.close(fig)

    # ---- (2) zero error -> wheel speed
    zeros = np.array([0.0, 0.2, 0.5, 1.0, 1.5])
    rpms = []
    for z in zeros:
        h, _ = run(zero_deg=float(z), t_end=40.0, walk_hz=0.0, phi0_deg=float(z),
                   ceiling_mnm=28.0, slew_mnm_step=3.0)
        rpms.append(summary(h, False, 10.0)["rpm_tail"])
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.plot(zeros, rpms, "o-", lw=2, label="simulation")
    ax.plot(zeros, KP / KW * DEG * RPM * zeros, "--", lw=1.5,
            label="573 rpm/deg")
    ax.set_xlabel("zero error (trim - phi_eq) [deg]")
    ax.set_ylabel("steady wheel speed [rpm]")
    ax.set_title("The wheel is a zero-error readout")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig("sim/figs/s9_2_zero_to_rpm.png", dpi=120)
    plt.close(fig)

    # ---- (3) walk tick rate: 2 Hz vs 200 Hz
    fig, axes = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    for hz, style in ((2.0, "-"), (200.0, "--")):
        h, fell = run(phi0_deg=-2.09, trim0_deg=-1.50, t_end=180.0,
                      walk_hz=hz, ceiling_mnm=28.0, slew_mnm_step=3.0,
                      ext_mnm=12.0)
        axes[0].plot(h[:, 0], h[:, 1], style, lw=1.4, label="%g Hz" % hz)
        axes[1].plot(h[:, 0], h[:, 3], style, lw=1.4, label="%g Hz" % hz)
    axes[0].set_ylabel("phi [deg]")
    axes[0].set_title("Walk tick rate: 2 Hz settles, 200 Hz fights itself")
    axes[0].grid(alpha=0.3)
    axes[0].legend()
    axes[1].set_ylabel("wheel [rpm]")
    axes[1].set_xlabel("time [s]")
    axes[1].grid(alpha=0.3)
    axes[1].legend()
    fig.tight_layout()
    fig.savefig("sim/figs/s9_3_walk_tick_rate.png", dpi=120)
    plt.close(fig)

    # ---- (4) ff on/off
    fig, ax = plt.subplots(figsize=(7, 4))
    for ff, style in ((False, "--"), (True, "-")):
        h, _ = run(zero_deg=1.0, t_end=90.0, walk_hz=0.0, ff=ff, phi0_deg=1.0,
                   ceiling_mnm=28.0, slew_mnm_step=3.0)
        ax.plot(h[:, 0], h[:, 3], style, lw=1.6,
                label="ff %s" % ("on" if ff else "off"))
    ax.set_xlabel("time [s]")
    ax.set_ylabel("wheel [rpm]")
    ax.set_title("Friction feed-forward removes the 51 rpm floor")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig("sim/figs/s9_4_feedforward.png", dpi=120)
    plt.close(fig)
    print("wrote sim/figs/s9_1..s9_4")


COMMANDS = {
    "poles": cmd_poles,
    "openloop": cmd_openloop,
    "capture": cmd_capture,
    "zeroerr": cmd_zeroerr,
    "ff": cmd_ff,
    "walkfreq": cmd_walkfreq,
    "walkfilt": cmd_walkfilt,
    "figures": cmd_figures,
}


def main(argv):
    if len(argv) < 2 or argv[1] not in COMMANDS:
        print(__doc__)
        print("commands:", ", ".join(COMMANDS))
        return 2
    COMMANDS[argv[1]]()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
