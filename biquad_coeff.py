import math
import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import freqz

# y[n]=B0​x[n]+B1​x[n−1]+B2​x[n−2]+A1​y[n−1]+A2​y[n−2]

def calc_biquad_coeffs(Ts, w_cp0, w_cp1, w_cz1):
    denom = 2 + Ts * w_cp1

    B0 = (Ts * w_cp0 * w_cp1 * (2 + Ts * w_cz1)) / (
        2 * denom * w_cz1
    )

    B1 = (Ts**2 * w_cp0 * w_cp1) / denom

    B2 = (Ts * w_cp0 * w_cp1 * (-2 + Ts * w_cz1)) / (
        2 * denom * w_cz1
    )

    A1 = 4 / denom

    A2 = (-2 + Ts * w_cp1) / denom

    return A1, A2, B0, B1, B2


# Example
Ts = 10000e-6                     # 10 ms
f_cp0 = 20.0
f_cp1 = 40.0
f_cz1 = 10.0
w_cp0 = 2 * math.pi * f_cp0     # rad/s
w_cp1 = 2 * math.pi * f_cp1     # rad/s
w_cz1 = 2 * math.pi * f_cz1     # rad/s

A1, A2, B0, B1, B2 = calc_biquad_coeffs(
    Ts, w_cp0, w_cp1, w_cz1
)

print(f"A1 = {A1:.8f}")
print(f"A2 = {A2:.8f}")
print(f"B0 = {B0:.8f}")
print(f"B1 = {B1:.8f}")
print(f"B2 = {B2:.8f}")

# ============================================================
# Frequency response
# ============================================================
#
# Difference equation:
# y[n] = B0*x[n] + B1*x[n-1] + B2*x[n-2]
#      + A1*y[n-1] + A2*y[n-2]
#
# Transfer function:
#
#             B0 + B1*z^-1 + B2*z^-2
# H(z) = --------------------------------
#        1 - A1*z^-1 - A2*z^-2
#
# Therefore:
#

b = [B0, B1, B2]
a = [1.0, -A1, -A2]

freq, response = freqz(
    b,
    a,
    worN=8192,
    fs=1/Ts
)

magnitude_db = 20 * np.log10(
    np.maximum(np.abs(response), 1e-20)
)

phase_deg = np.unwrap(np.angle(response)) * 180 / np.pi

# ============================================================
# Bode plot
# ============================================================

fig, (ax1, ax2) = plt.subplots(
    2,
    1,
    figsize=(10, 8),
    sharex=True
)

# Magnitude
ax1.semilogx(freq, magnitude_db, linewidth=2)
ax1.axhline(0, color="red", linestyle="--")
ax1.set_ylabel("Magnitude [dB]")
ax1.set_title("Digital Controller Bode Plot")
ax1.grid(True, which="both")

# Phase (-180 ... +180 deg)
phase_deg = np.angle(response, deg=True)

ax2.semilogx(freq, phase_deg, linewidth=2)
ax2.axhline(0, color="red", linestyle="--")
ax2.set_ylim(-180, 180)
ax2.set_yticks(np.arange(-180, 181, 45))
ax2.set_ylabel("Phase [deg]")
ax2.set_xlabel("Frequency [Hz]")
ax2.grid(True, which="both")

markers = [
    ("fz1", f_cz1, "green"),
    ("fp0", f_cp0, "red"),
    ("fp1", f_cp1, "red"),
]

for label, freq_mark, color in markers:
    ax1.axvline(freq_mark, color=color, linestyle="--", alpha=0.7)
    ax2.axvline(freq_mark, color=color, linestyle="--", alpha=0.7)

    ax1.text(
        freq_mark,
        ax1.get_ylim()[1],
        label,
        color=color,
        rotation=90,
        va="top",
        ha="right",
    )

plt.tight_layout()
plt.show()