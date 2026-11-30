"""Figures of amb_capability.tex -> figs/amb_theory.pdf, figs/amb_capability.pdf.

Self-contained: the measured points below are copied from the static-hold runs
of 2026-11-29 (simulation, ground-truth state, one run per point, first
diagonal held for 8 s on the trot's footprint, AMB in offset mode).

    /home/ege/legged/iros/.venv/bin/python latex/make_figure.py
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

# Model values at the trot's stance posture (Sec. 2 of the document).
M, H, G = 15.206, 0.2755, 9.81
W = np.sqrt(G / H)                 # pendulum rate [1/s]
I_E = 0.0549                       # legs' effective inertia about the line [kg m^2]
J = I_E / (M * H)                  # [m/rad]
ALPHA_MAX = 0.9                    # [rad], [trot] amb_alpha_max
K0, K1, K2 = 950.0, 360.0, 41.0    # [trot] amb_gains
SIN_LINE = np.sin(np.radians(40.0))

# Start offset c0 [mm], momentum at lift-off L0 [kg m^2/s], leg angle at the end of the hold [deg], held
OFF = [(-7.42, 0.051, 51.6, False), (-6.70, 0.049, 51.6, False), (-5.98, 0.046, 35.3, False),
       (-5.26, 0.043, 48.1, True), (-4.54, 0.039, 39.1, True), (-3.82, 0.036, 30.9, True),
       (-3.10, 0.033, 22.9, True), (-2.38, 0.030, 15.4, True), (-1.65, 0.027, 7.8, True),
       (-0.93, 0.024, 1.7, True), (-0.21, 0.021, 10.0, True), (0.51, 0.019, 17.1, True),
       (1.23, 0.016, 23.5, True), (1.95, 0.014, 30.0, True), (2.67, 0.011, 36.8, True),
       (3.39, 0.008, 43.6, True), (4.11, 0.005, 50.3, True), (4.83, 0.002, 51.6, False),
       (5.55, -0.001, 51.6, False), (6.28, -0.003, 51.6, False), (7.00, -0.006, 51.6, False)]
# Lateral push [N] for 0.1 s, momentum it left about the line [kg m^2/s], peak leg travel [deg], held
PUSH = [(-15, -0.304, 71.3, False), (-14, -0.282, 73.4, False), (-13, -0.259, 73.8, False),
        (-12, -0.236, 90.0, False), (-10, -0.198, 54.8, True), (-8, -0.160, 50.4, True),
        (-6, -0.120, 38.0, True), (-5, -0.100, 28.4, True), (-4, -0.079, 19.3, True),
        (-3, -0.059, 14.1, True), (-2, -0.039, 14.1, True), (-1, -0.019, 14.1, True),
        (1, 0.019, 17.8, True), (2, 0.038, 24.1, True), (3, 0.058, 30.3, True), (4, 0.077, 36.4, True),
        (5, 0.095, 42.5, True), (6, 0.114, 48.6, True), (8, 0.152, 54.0, True), (10, 0.189, 55.1, True),
        (12, 0.230, 68.2, False), (13, 0.250, 63.0, False), (14, 0.271, 83.6, False), (15, 0.292, 66.9, False)]

plt.rcParams.update({"font.size": 8, "axes.titlesize": 8.5, "legend.fontsize": 7, "axes.grid": True,
                     "grid.color": "#e4e4e4", "grid.linewidth": 0.6, "axes.spines.top": False,
                     "axes.spines.right": False})
fig, ax = plt.subplots(1, 3, figsize=(7.4, 2.5))

# (a) rest offset: final leg angle, measured against the law's prediction (Sec. 4 of the document)
c0 = np.array([r[0] for r in OFF]); L0 = np.array([r[1] for r in OFF])
ang = np.array([r[2] for r in OFF]); held = np.array([r[3] for r in OFF])
p_f = c0 * 1e-3 * (1 + K2 * W**2 / K0) + (W**2 + K1) * L0 / (K0 * M * H)
pred = np.degrees(np.abs(p_f) / J)
a = ax[0]
a.plot(c0, np.minimum(pred, 90), "-", color="0.45", lw=1.0, label="predicted")
a.plot(c0[held], ang[held], "o", color="C0", ms=3.5, label="measured, held")
a.plot(c0[~held], ang[~held], "x", color="C3", ms=4.5, label="measured, lost")
a.axhline(np.degrees(ALPHA_MAX), color="k", ls="--", lw=0.7)
a.text(-1.4, np.degrees(ALPHA_MAX) + 1.5, "leg bound", fontsize=6.5)
a.set_ylim(0, 92); a.set_xlabel("start offset of the CoM from the line [mm]")
a.set_ylabel("leg angle at the end of the hold [deg]"); a.set_title("(a) standing start off the line")
a.legend(loc="upper center", frameon=False)

# (b) push: momentum left about the line
dL = np.array([abs(r[1]) for r in PUSH]); tr = np.array([r[2] for r in PUSH]); ok = np.array([r[3] for r in PUSH])
a = ax[1]
a.plot(dL[ok], tr[ok], "o", color="C0", ms=3.5, label="held")
a.plot(dL[~ok], tr[~ok], "x", color="C3", ms=4.5, label="lost")
a.axvline(W * I_E * ALPHA_MAX, color="k", ls="--", lw=0.7)
a.text(W * I_E * ALPHA_MAX - 0.004, 6, "ideal bound", rotation=90, ha="right", fontsize=6.5)
a.axvline(0.273, color="C2", ls=":", lw=1.0)
a.text(0.273 - 0.004, 6, "thesis, largest recovered", rotation=90, ha="right", fontsize=6.5, color="C2")
a.set_xlim(0, 0.33); a.set_ylim(0, 95)
a.set_xlabel(r"momentum left by the push [kg m$^2$/s]"); a.set_ylabel("peak leg travel [deg]")
a.set_title("(b) push while on a diagonal"); a.legend(loc="upper left", frameon=False)

# (c) what a trot asks for
v = np.linspace(0, 1.0, 50)
a = ax[2]
for T, col in ((0.15, "C0"), (0.3, "C1"), (0.5, "C2"), (1.0, "C3")):
    a.plot(v, 1e3 * v * SIN_LINE * T / 2, color=col, lw=1.1, label=f"{T:g} s")
a.axhspan(0, 1e3 * J * ALPHA_MAX, color="0.85", lw=0)
a.axhspan(0, 1e3 * J * ALPHA_MAX / (1 + K2 * W**2 / K0), color="0.65", lw=0)
a.text(0.98, 1e3 * J * ALPHA_MAX - 0.6, "ideal bound", ha="right", va="top", fontsize=6.5)
a.text(0.98, 0.5, "this law", ha="right", va="bottom", fontsize=6.5)
a.set_xlim(0, 1.0); a.set_ylim(0, 60)
a.set_xlabel("forward speed [m/s]"); a.set_ylabel("CoM offset from the diagonal [mm]")
a.set_title("(c) offset a trot needs")
a.legend(title="two-foot time", loc="upper right", bbox_to_anchor=(1.0, 0.82), framealpha=1.0, edgecolor="0.8")

fig.tight_layout()
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figs", "amb_capability.pdf")
fig.savefig(out)
print(out)

# ---- theory figure (Sec. 1 of the document): no measurement in it
# Legs swung to the hip joints' limits (model sweep from the planned mid-swing posture): CoM-equivalent
# shift towards +c (1.03 rad) and towards -c (1.15 rad). A state is recoverable if -S_P <= xi <= S_M.
S_P, S_M = 12.3, 15.5              # [mm]
XI = S_P                           # the smaller side; it is also the one a forward crossing meets
MHW = M * H * W                    # [kg m/s]
L_P, L_M = MHW * S_P * 1e-3, MHW * S_M * 1e-3   # [kg m^2/s]
fig, ax = plt.subplots(1, 3, figsize=(7.4, 2.5))

# (a) recoverable states: -S_P <= c + L / (M h w) <= S_M
a = ax[0]
c = np.linspace(-30, 30, 2)
conv = 1e3 / (M * H * W)           # mm per kg m^2/s
a.fill_between(c, (-S_P - c) / conv, (S_M - c) / conv, color="0.8", lw=0)
a.plot([S_M, -S_P], [0, 0], "o", color="C0", ms=3.5)
a.plot([0, 0], [L_M, -L_P], "o", color="C1", ms=3.5)
a.annotate("15.5 mm\nat rest", (S_M, 0), (16, 0.30), fontsize=6.5, arrowprops=dict(arrowstyle="-", lw=0.5))
a.annotate("-12.3 mm", (-S_P, 0), (-29, 0.12), fontsize=6.5, arrowprops=dict(arrowstyle="-", lw=0.5))
a.annotate("0.39 on\nthe line", (0, L_M), (4, 0.58), fontsize=6.5, arrowprops=dict(arrowstyle="-", lw=0.5))
a.annotate("-0.31", (0, -L_P), (-22, -0.62), fontsize=6.5, arrowprops=dict(arrowstyle="-", lw=0.5))
a.text(-27, 0.36, "recoverable", fontsize=7, rotation=-37)
a.set_xlim(-30, 30); a.set_ylim(-0.8, 0.8)
a.set_xlabel("CoM offset from the line [mm]"); a.set_ylabel(r"momentum about the line [kg m$^2$/s]")
a.set_title("(a) what the legs can recover")

# (b) momentum a trot carries across its diagonal
a = ax[1]
v = np.linspace(0, 1.0, 2)
a.plot(v, M * H * SIN_LINE * v, color="C3", lw=1.2, label="trot")
a.axhline(L_P, color="k", ls="-", lw=0.8, label="legs, forward (0.31)")
a.axhline(L_M, color="k", ls="--", lw=0.8, label="legs, backward (0.39)")
a.plot([L_P / (M * H * SIN_LINE)], [L_P], "o", color="k", ms=3.5)
a.annotate("0.11 m/s", (L_P / (M * H * SIN_LINE), L_P), (0.2, 0.08), fontsize=6.5,
           arrowprops=dict(arrowstyle="-", lw=0.5))
a.set_xlim(0, 1.0); a.set_ylim(0, 2.8)
a.set_xlabel("forward speed [m/s]"); a.set_ylabel(r"momentum about the diagonal [kg m$^2$/s]")
a.set_title("(b) what a trot carries"); a.legend(loc="upper left", frameon=False)

# (c) largest start error that is still recoverable at the end of a phase nobody balances
a = ax[2]
T = np.linspace(0, 1.0, 100)
a.semilogy(T, XI * np.ones_like(T), color="C0", lw=1.2, label="legs act all through")
a.semilogy(T, XI * np.exp(-W * T), color="C3", lw=1.2, label="nothing acts until the end")
a.set_xlim(0, 1.0); a.set_ylim(0.02, 30)
a.set_xlabel("two-foot time [s]"); a.set_ylabel("allowed error at phase start [mm]")
a.set_title("(c) allowed start error"); a.legend(loc="lower left", frameon=False)

fig.tight_layout()
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figs", "amb_theory.pdf")
fig.savefig(out)
print(out)
