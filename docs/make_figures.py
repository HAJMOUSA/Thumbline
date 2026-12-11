"""
Regenerate the figures and key numbers for docs/HARDWARE_DESIGN.md.

    python docs/make_figures.py

Models the analog front end from schematic values and simulates the firmware
detector exactly as signal_analyzer.c / main.c implement it (Q15 periodic Hann
table, fs/4 I/Q mixing, 64-sample phase discriminator, timer-trim tracking).
Writes PNGs to docs/figures/ and prints the numbers quoted in the document.
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
os.makedirs(OUT, exist_ok=True)

plt.rcParams.update({
    "figure.dpi": 110, "savefig.dpi": 140, "font.size": 9.5,
    "axes.grid": True, "grid.alpha": 0.3, "axes.spines.top": False,
    "axes.spines.right": False, "legend.frameon": False,
})
C_NEW, C_OLD, C_ALT, C_MARK = "#1f6fb4", "#c0392b", "#7f8c8d", "#e67e22"

# ---------------------------------------------------------------- constants
CPUCLK = 32e6
L_NOM, L_MIN, L_MAX = 1024, 1008, 1040
FS = CPUCLK / L_NOM                 # 31250 Hz
F0 = FS / 4                         # 7812.5 Hz
N = 2048                            # SA_BLOCK
SUB = 64                            # SA_SUB
L_OLD = 1035
FS_OLD = CPUCLK / L_OLD
N_OLD = 512
LSB_mV = 3000.0 / 4095.0


def db(x):
    return 20 * np.log10(np.maximum(np.abs(x), 1e-12))


# ======================================================= 1. analog front end
R11, C4, R13 = 1e3, 220e-9, 10.0
C_PD = 200e-12                      # 8 x BPW34S at ~4.5 V reverse bias (estimate)
R15, C7 = 2.8e3, 10e-12             # original stage-1 feedback
C9, R17, R20 = 100e-9, 2.0e3, 22.1e3
GBW = 10e6                          # AD8606

# Front-end variants: stage-1 feedback (r15 || c7), stage-2 feedback (r20 || c11)
ORIG = dict(r15=R15, c7=C7, r20=R20, c11=10e-12)                  # first JLC build
PROP = dict(r15=R15, c7=C7, r20=R20, c11=470e-12)                 # earlier anti-alias proposal
REWORK = dict(r15=100e3, c7=100e-12, r20=100e3, c11=100e-12)      # Dec 2026 rework (oscillation)


def front_end(f, r15=R15, c7=C7, r20=R20, c11=10e-12, c4=C4, c_pd=None):
    c_pd = C_PD if c_pd is None else c_pd
    s = 2j * np.pi * f
    z_shunt = 1 / (1 / R11 + s * c_pd)
    z_in1 = 1 / (s * c4) + R13
    i_frac = z_shunt / (z_shunt + z_in1)            # share of photocurrent into U1
    zf1 = 1 / (1 / r15 + s * c7)
    a = GBW / s
    ng1 = 1 + zf1 / (z_in1 + z_shunt)
    stage1 = -zf1 / (1 + ng1 / a)                   # V per A into the node
    zin2 = R17 + 1 / (s * C9)
    zf2 = 1 / (1 / r20 + s * c11)
    ng2 = 1 + zf2 / zin2
    stage2 = -(zf2 / zin2) / (1 + ng2 / a)
    return i_frac, stage1, stage2, i_frac * stage1 * stage2


def stage1_margin(r15, c7, c_pd=None, **_):
    """Stage-1 phase margin: loop gain a/ng1 with the photodiode C (via C4/R13) and R11 as source."""
    c_pd = C_PD if c_pd is None else c_pd
    ff = np.logspace(3, 8, 20000)
    s = 2j * np.pi * ff
    z_src = 1 / (1 / R11 + s * c_pd) + 1 / (s * C4) + R13
    zf1 = 1 / (1 / r15 + s * c7)
    t = (GBW / s) / (1 + zf1 / z_src)
    i = np.argmin(np.abs(np.abs(t) - 1))
    return ff[i], 180 + np.degrees(np.angle(t[i]))


f = np.logspace(1, 7, 3000)
_, _, _, h10 = front_end(f, **ORIG)
_, _, _, h470 = front_end(f, **PROP)
_, _, _, hrw = front_end(f, **REWORK)
_, _, _, hbad = front_end(f, **ORIG, c4=100e-12)
fr, s1, s2, _ = front_end(f, **REWORK)

g = lambda h, fx: np.abs(np.interp(fx, f, np.abs(h)))
print("== Front end")
for name, h in [("original 10p", h10), ("proposed 470p", h470), ("rework 100k/100p", hrw), ("C4=100pF fault", hbad)]:
    print(f"  {name:17s} |Z| at f0 = {g(h, F0)/1e3:8.1f} mV/uA ({db(g(h, F0)):.1f} dBohm)")
print(f"  rework / original at f0         = x{g(hrw, F0)/g(h10, F0):.0f} ({db(g(hrw, F0)/g(h10, F0)):.1f} dB)")
_, s10, s20, _ = front_end(np.array([F0]), **REWORK)
print(f"  rework stage 1 |Z| at f0        = {abs(s10[0])/1e3:.1f} kohm, stage 2 = x{abs(s20[0]):.1f}")
print(f"  input HPF corner (R11+R13, C4)  = {1/(2*np.pi*(R11+R13)*C4):.0f} Hz")
print(f"  stage-2 HPF corner (R17, C9)    = {1/(2*np.pi*R17*C9):.0f} Hz")
print(f"  rework feedback poles           = {1/(2*np.pi*100e3*100e-12)/1e3:.1f} kHz (both stages)")
for name, v in [("original", ORIG), ("rework", REWORK)]:
    for cpd in (160e-12, 200e-12, 300e-12):
        fc, pm = stage1_margin(**v, c_pd=cpd)
        print(f"  stage-1 phase margin {name:8s} C_PD={cpd*1e12:.0f}p: {pm:5.1f} deg at {fc/1e3:.0f} kHz")
print(f"  rework clip (1.34 V pk at ADC)  = {1.34/g(hrw, F0)*1e9:.0f} nA peak photocurrent")
print(f"  original clip                   = {1.34/g(h10, F0)*1e6:.1f} uA peak photocurrent")
print(f"  rework 1 LSB                    = {LSB_mV*1e-3/g(hrw, F0)*1e12:.0f} pA")
print(f"  rework 35 mV threshold          = {35e-3/g(hrw, F0)*1e9:.1f} nA RMS (ch0+ch1)")
_, _, _, h100 = front_end(np.array([100.0, 120.0]), **REWORK)
_, _, _, o100 = front_end(np.array([100.0, 120.0]), **ORIG)
print(f"  gain at 100/120 Hz              = rework {abs(h100[0])/1e3:.0f}/{abs(h100[1])/1e3:.0f}, "
      f"original {abs(o100[0])/1e3:.2f}/{abs(o100[1])/1e3:.2f} mV/uA")
x2 = (F0 * 2 * np.pi * 100e3 * 100e-12) ** 2
print(f"  gain sensitivity to C per pole  = {x2/(1+x2):.3f} x dC/C")

fig, ax = plt.subplots(1, 2, figsize=(11, 4))
ax[0].semilogx(f, db(fr), color=C_ALT, label="Input split (share into U1)")
ax[0].semilogx(f, db(s1) - db(100e3), color=C_MARK, label="Stage 1 rel. 100 kΩ (∥ 100 pF)")
ax[0].semilogx(f, db(s2), color=C_NEW, label="Stage 2 voltage gain (100k/2k ∥ 100 pF)")
ax[0].axvline(F0, color="k", ls=":", lw=1)
ax[0].text(F0 * 1.1, 36, "7.8125 kHz", fontsize=8)
ax[0].set(xlabel="Frequency (Hz)", ylabel="Gain (dB)", title="Per-stage response (rework)", ylim=(-40, 40))
ax[0].legend(loc="lower left", fontsize=8)

ax[1].semilogx(f, db(hrw / 1e3), color=C_NEW, label="Rework: 100 kΩ ∥ 100 pF, both stages")
ax[1].semilogx(f, db(h10 / 1e3), color=C_OLD, label="Original: 2.8k∥10p, 22.1k∥10p")
ax[1].semilogx(f, db(h470 / 1e3), color=C_ALT, label="Earlier proposal: C11/C12 = 470 pF")
ax[1].semilogx(f, db(hbad / 1e3), color=C_ALT, ls="--", label="Fault found: C4/C5 = 100 pF")
ax[1].axvline(F0, color="k", ls=":", lw=1)
ax[1].axvspan(FS / 2, 1e7, color=C_OLD, alpha=0.06)
ax[1].text(FS / 2 * 1.15, 70, "above fs/2:\naliases", fontsize=8, color=C_OLD)
ax[1].set(xlabel="Frequency (Hz)", ylabel="Transimpedance (dB re 1 mV/µA)",
          title="Photocurrent → ADC pin", ylim=(-40, 80))
ax[1].legend(loc="lower center", fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "frontend_response.png"))
plt.close(fig)

# ---- aliasing: every k*fs +- fs/4 folds onto the detection bin
alias_f = np.array(sorted({k * FS + sgn * F0 for k in range(0, 400) for sgn in (1, -1) if k * FS + sgn * F0 > 0}))
alias_f = alias_f[alias_f < 1e7]


def fold_penalty(v):
    h = np.abs(front_end(alias_f, **v)[3])
    return 10 * np.log10(np.sum(h ** 2) / h[0] ** 2)


print("== Aliasing (white noise at the op-amp input region, folded onto f0)")
for name, v in [("original 10p", ORIG), ("proposed 470p", PROP), ("rework", REWORK)]:
    print(f"  noise power penalty {name:14s}: +{fold_penalty(v):.1f} dB")
harm = np.arange(3, 16, 2)
hh10 = np.abs(front_end(harm * F0, **ORIG)[3]) / g(h10, F0) / harm
hhrw = np.abs(front_end(harm * F0, **REWORK)[3]) / g(hrw, F0) / harm
for n_, a, b in zip(harm, db(hh10), db(hhrw)):
    print(f"  square-wave harmonic {n_:2d}: {a:6.1f} dB (original)   {b:6.1f} dB (rework)  re fundamental")

fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
fa = np.linspace(0, 6 * FS, 4000)
ha10 = np.abs(front_end(np.maximum(fa, 1), **ORIG)[3])
harw = np.abs(front_end(np.maximum(fa, 1), **REWORK)[3])
ax[0].plot(fa / 1e3, db(ha10 / g(h10, F0)), color=C_OLD, label="Original")
ax[0].plot(fa / 1e3, db(harw / g(hrw, F0)), color=C_NEW, label="Rework (two 15.9 kHz poles)")
for af in alias_f[alias_f < 6 * FS]:
    ax[0].axvline(af / 1e3, color=C_MARK, lw=0.8, alpha=0.6)
for k in range(1, 7):
    ax[0].axvline(k * FS / 1e3, color="k", lw=0.5, alpha=0.3)
ax[0].set(xlabel="Frequency (kHz)", ylabel="Gain re 7.8125 kHz (dB)", ylim=(-50, 5),
          title="Bands that fold onto the 7.8 kHz bin (orange)")
ax[0].legend(loc="lower left")
w = 0.38
ax[1].bar(harm - w / 2, db(hh10), w, color=C_OLD, label="Original")
ax[1].bar(harm + w / 2, db(hhrw), w, color=C_NEW, label="Rework")
ax[1].set(xlabel="Harmonic of 7.8125 kHz (square-wave source)", ylabel="Level folded onto bin (dB re fund.)",
          title="Source harmonics land exactly on the bin", xticks=harm, ylim=(-70, 0))
ax[1].legend(loc="lower left")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "aliasing.png"))
plt.close(fig)

# ========================================================= 2. window / DFT
HALF = N // 2
hann_q15 = np.round(0.5 * (1 - np.cos(2 * np.pi * np.arange(HALF + 1) / N)) * 32767).astype(np.int64)
w_fw = np.concatenate([hann_q15, hann_q15[HALF - 1:0:-1]]).astype(float)   # w[n] = w[N-n]
assert len(w_fw) == N
hann_sum = w_fw.sum()


def response(w, fs, df):
    """|sum w[n] e^{-j 2pi df n / fs}| normalised to 1 at df = 0."""
    n = np.arange(len(w))
    e = np.exp(-2j * np.pi * np.outer(df, n) / fs)
    return np.abs(e @ w) / w.sum()


df = np.linspace(-400, 400, 4001)
r_hann = response(w_fw, FS, df)
r_rect2k = response(np.ones(N), FS, df)
r_old = response(np.ones(N_OLD), FS_OLD, df)


def sidelobe_peak(r, df, start):
    m = df > start
    rr, dd = r[m], df[m]
    i = np.argmax(rr)
    return dd[i], db(rr[i])


bin_new, bin_old = FS / N, FS_OLD / N_OLD
enbw_hann = FS * np.sum(w_fw ** 2) / w_fw.sum() ** 2
enbw_old = FS_OLD / N_OLD
print("== Windows")
print(f"  bin width new {bin_new:.2f} Hz, old {bin_old:.2f} Hz")
print(f"  ENBW Hann-2048 {enbw_hann:.2f} Hz, rect-512 (old) {enbw_old:.2f} Hz -> {10*np.log10(enbw_old/enbw_hann):.1f} dB less noise")
print(f"  Hann first null {2*bin_new:.2f} Hz; first sidelobe at {sidelobe_peak(r_hann, df, 2*bin_new)[0]:.1f} Hz, {sidelobe_peak(r_hann, df, 2*bin_new)[1]:.1f} dB")
print(f"  rect-512 first sidelobe {sidelobe_peak(r_old, df, bin_old)[1]:.1f} dB")
for x in (15, 30, 45, 60, 100, 200, 500, 1000, 4000):
    hv = db(response(w_fw, FS, np.array([x]))[0])
    env_mask = np.abs(df) >= x
    envelope = db(np.max(r_hann[env_mask])) if env_mask.any() else hv
    ov = db(response(np.ones(N_OLD), FS_OLD, np.array([x]))[0])
    print(f"  {x:5d} Hz: Hann {hv:7.1f} dB (worst beyond: {envelope:6.1f})  old rect-512 {ov:6.1f} dB")
scallop = db(response(w_fw, FS, np.array([bin_new / 2]))[0])
print(f"  Hann scalloping at half bin {scallop:.2f} dB")
# DC leakage of the actual Q15 table into the fs/4 bin
n = np.arange(N)
ref = np.exp(-2j * np.pi * n / 4)
dc_leak = np.abs(np.sum(w_fw * ref)) / (hann_sum / 2)
print(f"  DC -> bin leakage (Q15 table) {db(dc_leak):.0f} dB re a tone of equal amplitude")
for fl in (100, 120):
    leak = response(w_fw, FS, np.array([F0 - fl]))[0]
    print(f"  {fl} Hz flicker -> bin: {db(leak):.0f} dB")

fig, ax = plt.subplots(1, 2, figsize=(11, 4))
ax[0].plot(df, db(r_old), color=C_OLD, lw=1.2, label="Old: rectangular, 512 samples")
ax[0].plot(df, db(r_rect2k), color=C_ALT, lw=0.8, label="Rectangular, 2048 samples")
ax[0].plot(df, db(r_hann), color=C_NEW, lw=1.6, label="New: Hann, 2048 samples")
ax[0].axhline(-31.5, color=C_NEW, ls=":", lw=0.8)
ax[0].axhline(-13.3, color=C_OLD, ls=":", lw=0.8)
ax[0].text(330, -12, "−13 dB", color=C_OLD, fontsize=8)
ax[0].text(330, -30, "−31.5 dB", color=C_NEW, fontsize=8)
ax[0].set(xlabel="Offset from detector frequency (Hz)", ylabel="Response (dB)",
          title="Detector passband (±400 Hz)", ylim=(-120, 3), xlim=(-400, 400))
ax[0].legend(loc="lower center", fontsize=8, frameon=True, framealpha=0.95, edgecolor="none", ncol=1)

dfw = np.logspace(0, np.log10(7800), 1500)
rw_h = response(w_fw, FS, dfw)
rw_o = response(np.ones(N_OLD), FS_OLD, dfw)


def env(r):
    out = np.empty_like(r)
    for i in range(len(r)):
        out[i] = r[i:].max()
    return out


ax[1].semilogx(dfw, db(env(rw_o)), color=C_OLD, label="Old: rect-512 (worst-case envelope)")
ax[1].semilogx(dfw, db(env(rw_h)), color=C_NEW, label="New: Hann-2048 (worst-case envelope)")
ax[1].semilogx(dfw, db(rw_h), color=C_NEW, lw=0.4, alpha=0.5)
ax[1].set(xlabel="Offset from detector frequency (Hz, log)", ylabel="Rejection (dB)",
          title="Far-out rejection", ylim=(-130, 3))
ax[1].legend(loc="lower left", fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "window_response.png"))
plt.close(fig)

# ---- window shape + mistuning
fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
t_ms = np.arange(N) / FS * 1e3
ax[0].plot(t_ms, w_fw / 32767, color=C_NEW, label="Hann (Q15 table, 1025 entries mirrored)")
ax[0].plot(t_ms, np.ones(N), color=C_ALT, ls="--", label="Rectangular")
ax[0].set(xlabel="Time in block (ms)", ylabel="Weight", title="Window over one 65.5 ms block", ylim=(0, 1.1))
ax[0].legend(loc="lower center", fontsize=8)

off_old = F0 - FS_OLD / 4
ax[1].plot(df, db(r_old), color=C_OLD, label=f"Old detector @ {FS_OLD/4:.1f} Hz")
ax[1].plot(df, db(r_hann), color=C_NEW, label="New detector @ 7812.5 Hz (tracked)")
loss_old = db(response(np.ones(N_OLD), FS_OLD, np.array([off_old]))[0])
ax[1].plot([off_old], [loss_old], "o", color=C_OLD)
ax[1].annotate(f"7812.5 Hz source\n+{off_old:.0f} Hz off → {loss_old:.1f} dB",
               (off_old, loss_old), (140, -35), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.8))
ax[1].plot([0], [0], "o", color=C_NEW)
ax[1].set(xlabel="Offset from detector frequency (Hz)", ylabel="Response (dB)",
          title="Old firmware was tuned 83 Hz off the source", ylim=(-60, 3), xlim=(-300, 300))
ax[1].legend(loc="upper left", fontsize=8, frameon=True, framealpha=0.95, edgecolor="none")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "window_and_mistuning.png"))
plt.close(fig)
print(f"== Old mistuning: offset {off_old:.1f} Hz = {off_old/bin_old:.2f} bins -> {loss_old:.1f} dB")

# ============================================ 3. discriminator and tracking
rng = np.random.default_rng(1)


def analyse(x0, x1):
    """Python port of SignalAnalyzer_ProcessChunk over one full block."""
    a, b = x0.astype(float), x1.astype(float)
    I = [np.sum(w_fw[0::4] * a[0::4] - w_fw[2::4] * a[2::4]), np.sum(w_fw[0::4] * b[0::4] - w_fw[2::4] * b[2::4])]
    Q = [np.sum(w_fw[3::4] * a[3::4] - w_fw[1::4] * a[1::4]), np.sum(w_fw[3::4] * b[3::4] - w_fw[1::4] * b[1::4])]
    s = (a + b).reshape(-1, SUB)
    zi = s[:, 0::4].sum(1) - s[:, 2::4].sum(1)
    zq = s[:, 3::4].sum(1) - s[:, 1::4].sum(1)
    z = zi + 1j * zq
    d = np.sum(z[1:] * np.conj(z[:-1]))
    e = np.sum(np.abs(z) ** 2)
    rms = [2 * np.hypot(I[c], Q[c]) / hann_sum * LSB_mV / np.sqrt(2) for c in range(2)]
    nsub = N / SUB
    wide = 2 * np.sqrt(e / nsub) / SUB * LSB_mV / np.sqrt(2)
    ferr = np.angle(d) * FS / (2 * np.pi * SUB)
    coh = np.abs(d) / (e * (nsub - 1) / nsub) if e > 0 else 0
    return rms, wide, ferr, coh


def tone(df_hz, amp, noise_rms=0.0, fs=FS, phase=0.0):
    n = np.arange(N)
    x = amp * np.cos(2 * np.pi * (fs / 4 + df_hz) * n / fs + phase)
    return np.round(x + noise_rms * rng.standard_normal(N))


# scaling check
amp = 300
rms, *_ = analyse(tone(0, amp), tone(0, amp))
print(f"== Scaling: {amp} counts peak -> {rms[0]:.2f} mV RMS (expected {amp*LSB_mV/np.sqrt(2):.2f})")

dfs = np.linspace(-400, 400, 161)
est = np.array([analyse(tone(d, 200, 5), tone(d, 200, 5))[2] for d in dfs])
snrs_db = np.arange(-20, 31, 2)
coh_tone = []
for sdb in snrs_db:
    nr = 200 / np.sqrt(2) / 10 ** (sdb / 20)     # per-sample SNR
    coh_tone.append(np.mean([analyse(tone(20, 200, nr), tone(20, 200, nr))[3] for _ in range(8)]))
coh_noise = np.mean([analyse(np.round(50 * rng.standard_normal(N)), np.round(50 * rng.standard_normal(N)))[3] for _ in range(50)])
print(f"== Discriminator: range +-{FS/(2*SUB):.1f} Hz, noise-only coherence {coh_noise:.2f}")
thr_idx = np.argmax(np.array(coh_tone) >= 0.7)
print(f"   coherence reaches 0.7 at per-sample SNR ~ {snrs_db[thr_idx]} dB")

fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
ax[0].plot(dfs, dfs, color=C_ALT, ls="--", lw=0.8, label="Ideal")
ax[0].plot(dfs, est, ".", color=C_NEW, ms=4, label="Simulated firmware estimate")
ax[0].axvspan(-FS / 128, FS / 128, color=C_NEW, alpha=0.06)
lock_lo, lock_hi = CPUCLK / (4 * L_MAX) - F0, CPUCLK / (4 * L_MIN) - F0
ax[0].axvspan(lock_lo, lock_hi, color=C_MARK, alpha=0.12)
ax[0].text(-390, 300, f"blue: unambiguous ±{FS/128:.0f} Hz\norange: timer trim range {lock_lo:+.0f}/{lock_hi:+.0f} Hz", fontsize=8)
ax[0].set(xlabel="True tone offset (Hz)", ylabel="Measured offset (Hz)", title="Phase discriminator transfer")
ax[0].legend(loc="lower right", fontsize=8)
ax[1].plot(snrs_db, coh_tone, "o-", color=C_NEW, ms=3, label="Tone + noise")
ax[1].axhline(coh_noise, color=C_OLD, ls="--", lw=1, label=f"Noise only ≈ {coh_noise:.2f}")
ax[1].axhline(0.7, color=C_MARK, lw=1, label="Tracking gate 0.7")
ax[1].set(xlabel="Per-sample SNR (dB, ch0+ch1)", ylabel="Coherence", title="Coherence gate", ylim=(0, 1.05))
ax[1].legend(loc="lower right", fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "discriminator.png"))
plt.close(fig)

# ---- tracking: closed loop on a board whose clock is off
def simulate_tracking(clk_err, src=7812.5, blocks=10, amp=200, noise=20):
    L = L_NOM
    clk = CPUCLK * (1 + clk_err)
    hist = []
    for _ in range(blocks):
        fs_true = clk / L
        d = src - fs_true / 4
        x = tone(d, amp, noise, fs=fs_true, phase=rng.uniform(0, 6.28))
        rms, wide, ferr_nom, coh = analyse(x, x)
        ferr = ferr_nom * (fs_true / (CPUCLK / L))     # firmware scales with nominal fs
        hist.append((L, d, rms[0]))
        if coh < 0.7 or wide < 5:
            continue
        step = CPUCLK / (4 * L * L)
        counts = ferr / step
        if abs(counts) < 0.6:
            continue
        delta = int(np.clip(np.round(counts), -8, 8))
        L = int(np.clip(L - delta, L_MIN, L_MAX))
    return hist


fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
print("== Tracking (clock error -> blocks to lock, final residual)")
for err, col in [(0.01, C_OLD), (-0.008, C_NEW), (0.004, C_MARK)]:
    h = simulate_tracking(err)
    t = np.arange(len(h)) * N / FS * 1e3
    resid = [x[1] for x in h]
    ax[0].step(t, resid, where="post", color=col, label=f"Clock {err*100:+.1f} %")
    loss = [db(response(w_fw, FS, np.array([r]))[0]) for r in resid]
    ax[1].step(t, loss, where="post", color=col, label=f"Clock {err*100:+.1f} %")
    lock = next((i for i, r in enumerate(resid) if abs(r) < 8), None)
    print(f"  {err*100:+.1f} %: start {resid[0]:+.1f} Hz, locked after {lock} blocks, final {resid[-1]:+.2f} Hz, L={h[-1][0]}")
ax[0].axhspan(-4.6, 4.6, color=C_NEW, alpha=0.08)
ax[0].set(xlabel="Time (ms)", ylabel="Tone offset from detector (Hz)", title="Timer-trim tracking converges in 1–2 blocks")
ax[0].legend(fontsize=8)
ax[1].set(xlabel="Time (ms)", ylabel="Signal response (dB)", title="Signal recovered once locked", ylim=(-80, 3))
ax[1].legend(fontsize=8, loc="lower right")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "tracking.png"))
plt.close(fig)
dead = 0.6 * CPUCLK / (4 * L_NOM ** 2)
print(f"   deadband {dead:.2f} Hz -> worst residual loss {db(response(w_fw, FS, np.array([dead]))[0]):.2f} dB")
print(f"   +-1% clock untracked = +-{0.01*F0:.0f} Hz -> Hann response {db(response(w_fw, FS, np.array([0.01*F0]))[0]):.0f} dB")

# ---- position transfer from the ladder
R_SEG, NSEG = 332.0, 7
z_end = abs(1 / (1 / R11 + 2j * np.pi * F0 * C_PD) * 0 + (1 / (2j * np.pi * F0 * C4) + R13))
z_end = np.hypot(R13, 1 / (2 * np.pi * F0 * C4))
pos = np.arange(8)
r_left = z_end + pos * R_SEG
r_right = z_end + (NSEG - pos) * R_SEG
i0 = r_right / (r_left + r_right)
ratio = 2 * i0 - 1
print("== Ladder position ratio (CH0-CH1)/(CH0+CH1) per diode:", np.round(ratio, 3))
fig, ax = plt.subplots(figsize=(5.5, 3.4))
ax.plot(pos + 1, ratio, "o-", color=C_NEW, label="Ladder + 94 Ω C4/R13 at each end")
ax.plot(pos + 1, np.linspace(1, -1, 8), "--", color=C_ALT, label="Ideal ±1")
ax.set(xlabel="Illuminated photodiode (D1 … D8)", ylabel="(CH0 − CH1)/(CH0 + CH1)", title="Position transfer")
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "position.png"))
plt.close(fig)
print("Figures written to", OUT)

# ======================================== 4. beam width vs position response
from math import erf
verf = np.vectorize(erf)
PITCH = 36.0 / 8          # mm, from LENGTH_MM = 36/2 in main.c (8 diodes over 36 mm)
ACTIVE = 2.75             # mm, BPW34S active width (7.5 mm^2 chip)
LENGTH_MM = 18.0
centres = (3.5 - np.arange(8)) * PITCH          # D1 at +15.75 mm ... D8 at -15.75 mm
share0 = (1 + ratio) / 2                        # CH0 share of each diode's current (section 3 ladder)


def beam_currents(x, width):
    """Gaussian beam, width = 1/e^2 full width; returns per-diode collected fraction."""
    sig = width / 4
    hi = (centres[None, :] + ACTIVE / 2 - x[:, None]) / (sig * np.sqrt(2))
    lo = (centres[None, :] - ACTIVE / 2 - x[:, None]) / (sig * np.sqrt(2))
    return 0.5 * (verf(hi) - verf(lo))


xs = np.linspace(-24, 24, 2401)
beams = [(2.0, C_OLD, "2 mm beam"), (3.0, C_MARK, "3 mm beam"), (10.0, C_NEW, "10 mm beam")]
fig, ax = plt.subplots(2, 2, figsize=(11, 7.2))
xp = np.linspace(-24, 24, 1200)
for c in centres:
    for a_ in (ax[0, 0],):
        a_.axvspan(c - ACTIVE / 2, c + ACTIVE / 2, color="#d5dbe0", alpha=0.8, lw=0)
for k, c in enumerate(centres):
    ax[0, 0].text(c, 1.04, f"D{k+1}", ha="center", fontsize=7.5)
print("== Beam width (pitch %.2f mm, active %.2f mm, Gaussian 1/e^2 width)" % (PITCH, ACTIVE))
for width, col, lab in beams:
    sig = width / 4
    ax[0, 0].plot(xp, np.exp(-xp ** 2 / (2 * sig ** 2)), color=col, label=lab)
    cur = beam_currents(xs, width)
    tot = cur.sum(1)
    ch0 = (cur * share0).sum(1)
    r = np.where(tot > 1e-9, (2 * ch0 - tot) / np.maximum(tot, 1e-12), np.nan)
    pos = r * LENGTH_MM
    ax[0, 1].plot(xs, pos, color=col, label=lab)
    inside = np.abs(xs) <= centres[0]
    err = pos - xs
    ax[1, 0].plot(xs[inside], err[inside], color=col, label=lab)
    tot_n = tot / beam_currents(np.array([centres[3]]), width).sum()
    ax[1, 1].plot(xs, tot_n, color=col, label=lab)
    # metrics over the array (between end-diode centres)
    slope = np.gradient(pos, xs)
    flat = inside & (slope < 0.1)
    green = np.abs(pos) <= 1.0
    gx = xs[green]
    m = inside & (np.abs(xs) < centres[0] - 1)
    print(f"  {lab}: max |error| {np.nanmax(np.abs(err[inside])):.1f} mm, "
          f"dead (slope<0.1) {flat.sum()*(xs[1]-xs[0]):.1f} mm of {2*centres[0]:.1f}, "
          f"green band = true {gx.min():+.2f}..{gx.max():+.2f} mm, "
          f"signal min/max over array {tot_n[m].min():.2f}/{tot_n[m].max():.2f}")
ax[0, 0].set(xlabel="Position along array (mm)", ylabel="Relative intensity", ylim=(0, 1.12),
             title="Beam profiles centred at 0 mm over the diodes (grey)")
ax[0, 0].legend(fontsize=8, loc="center left", frameon=True, framealpha=0.95, edgecolor="none")
ax[0, 1].plot(xs, xs, "--", color=C_ALT, lw=0.8, label="Ideal")
ax[0, 1].axhspan(-1, 1, color="#2ecc71", alpha=0.15)
ax[0, 1].text(-23, 1.6, "green-LED band ±1 mm", fontsize=8)
ax[0, 1].set(xlabel="True beam centre (mm)", ylabel="Reported position (mm)",
             title="Reported vs. true position", ylim=(-22, 22))
ax[0, 1].legend(fontsize=8, loc="lower right")
ax[1, 0].axhline(0, color=C_ALT, lw=0.8)
ax[1, 0].set(xlabel="True beam centre (mm), D1–D8 centres", ylabel="Error (mm)",
             title="Position error across the array")
ax[1, 0].legend(fontsize=8)
for c in centres:
    ax[1, 1].axvline(c, color=C_ALT, lw=0.4, alpha=0.5)
ax[1, 1].set(xlabel="True beam centre (mm)", ylabel="CH0 + CH1 (rel. beam centred on a diode)",
             title="Total signal: gaps between diodes", ylim=(0, 1.15))
ax[1, 1].legend(fontsize=8, loc="lower center", frameon=True, framealpha=0.95, edgecolor="none")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "beam_width.png"))
plt.close(fig)

# zoom on the centre crossing
fig, ax = plt.subplots(figsize=(6, 3.6))
xz = np.linspace(-6, 6, 1201)
for width, col, lab in beams:
    cur = beam_currents(xz, width)
    tot = cur.sum(1)
    pos = (2 * (cur * share0).sum(1) - tot) / tot * LENGTH_MM
    ax.plot(xz, pos, color=col, label=lab)
ax.plot(xz, xz, "--", color=C_ALT, lw=0.8, label="Ideal")
ax.axhspan(-1, 1, color="#2ecc71", alpha=0.15)
for c in centres[2:6]:
    ax.axvspan(c - ACTIVE / 2, c + ACTIVE / 2, color="#d5dbe0", alpha=0.6, lw=0)
ax.set(xlabel="True beam centre (mm)  (grey: D3–D6 active areas)", ylabel="Reported position (mm)",
       title="Centre crossing (D4/D5 gap at 0 mm)", xlim=(-6, 6), ylim=(-6, 6))
ax.legend(fontsize=8, loc="upper left")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "beam_centre.png"))
plt.close(fig)

# sweep: error and signal ripple vs beam width, over D2..D7 (away from array ends)
ws = np.linspace(1, 14, 53)
xin = np.linspace(-centres[1], centres[1], 1201)
max_err, ripple, rel = [], [], []
for wd in ws:
    cur = beam_currents(xin, wd)
    tot = cur.sum(1)
    pos = (2 * (cur * share0).sum(1) - tot) / tot * LENGTH_MM
    fit = np.polyfit(xin, pos, 1)                 # remove a fixed scale error (calibratable)
    max_err.append(np.max(np.abs(pos - np.polyval(fit, xin))))
    ripple.append(tot.min() / tot.max())
    rel.append(tot.max())
ripple_db = 20 * np.log10(np.array(ripple))
fig, ax = plt.subplots(1, 2, figsize=(11, 3.6))
ax[0].plot(ws, max_err, color=C_NEW)
ax[0].axvline(PITCH, color=C_ALT, ls=":", lw=1); ax[0].text(PITCH + 0.15, max(max_err) * 0.9, "pitch 4.5 mm", fontsize=8)
for wd, col, lab in beams:
    ax[0].plot([wd], [np.interp(wd, ws, max_err)], "o", color=col, label=lab)
ax[0].set(xlabel="Beam width, 1/e² (mm)", ylabel="Max nonlinearity (mm)",
          title="Position nonlinearity over D2–D7 (after linear calibration)")
ax[0].legend(fontsize=8)
ax[1].plot(ws, ripple_db, color=C_NEW, label="Signal dip in the gaps")
ax[1].plot(ws, 20 * np.log10(np.array(rel) / rel[0]), color=C_MARK, label="Peak signal vs. 1 mm beam")
for wd, col, lab in beams:
    ax[1].plot([wd], [np.interp(wd, ws, ripple_db)], "o", color=col)
ax[1].set(xlabel="Beam width, 1/e² (mm)", ylabel="dB", title="Signal level vs. beam width (same total power)")
ax[1].legend(fontsize=8, loc="lower right")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "beam_sweep.png"))
plt.close(fig)
for wd in (2, 3, 4.5, 6, 8, 10, 12):
    i = np.argmin(np.abs(ws - wd))
    print(f"  sweep {ws[i]:4.1f} mm: nonlinearity {max_err[i]:.2f} mm, gap dip {ripple_db[i]:6.1f} dB, peak {20*np.log10(rel[i]/rel[0]):5.1f} dB")
