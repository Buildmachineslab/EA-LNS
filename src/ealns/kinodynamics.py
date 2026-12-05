"""Kinodynamic duration model for the SMART foot-bot executor.

Calibrated against direct SMART foot-bot micro-probes under the
SMART-default config (ToArgos.py:123): velocity=2.0 m/s, acceleration=0.5 m/s^2,
omega=1.57 rad/s (=90 deg/s). Grid cell = 1 m. sim_dt = 0.1 s.

White-box: every formula is the executor's own physics
(client/controllers/footbot_diffusion/footbot_diffusion.cpp::Move/Turn/getReferenceSpeed),
validated against measured single-robot SMART finish times (residual < ~5%).

Authoritative SMART time = JSON 'simulated makespan seconds' (sim-steps * dt).
Robot spawns facing -y (map coords): a -y move incurs zero rotation (measured #Rotate=0).
"""
from __future__ import annotations
import math

# --- frozen kinodynamic constants (SMART defaults, source-confirmed) ---
V_MAX = 2.0          # m/s   linear speed cap
ACC = 0.5            # m/s^2 linear accel/decel
OMEGA_DEG = 90.0     # deg/s body angular rate (1.57 rad/s)
CELL = 1.0           # m per grid cell
SIM_DT = 0.1         # s simulation tick

_D_ACC = V_MAX * V_MAX / (2.0 * ACC)   # = 4.0 m to reach V_MAX
_T_ACC = V_MAX / ACC                   # = 4.0 s to reach V_MAX


def move_time(n_cells: float) -> float:
    """Rest-to-rest duration of a merged straight run of `n_cells` cells (meters).

    Accel-cruise-decel profile (the executor merges consecutive moves into one
    motion via updateQueue). Triangle if short (never reaches V_MAX), else trapezoid.
    Calibrated points (measured s): M(1)=2.7, M(2)=3.9, M(3)=4.8, M(4)=5.6,
    M(8)=8.1, M(12)=10.1, M(20)=14.1, M(24)=16.2.
    """
    L = float(n_cells) * CELL
    if L <= 0:
        return 0.0
    if L <= 2.0 * _D_ACC:           # triangular profile
        return 2.0 * math.sqrt(L / ACC)
    return 2.0 * _T_ACC + (L - 2.0 * _D_ACC) / V_MAX   # trapezoidal


def turn_time(angle_deg: float) -> float:
    """In-place rotation action duration for |angle_deg| (0/90/180).

    Measured: R(90)=2.0 s, R(180)=3.0 s, R(0)=0. The body rotates at OMEGA_DEG
    (=> angle/90 s of pure rotation) plus a ~1.0 s fixed angular-PID settle per
    non-zero turn action (kp_turn=0.008 is low-gain -> slow convergence to <0.1 deg).
    """
    a = abs(float(angle_deg))
    if a < 1e-6:
        return 0.0
    return 1.0 + a / OMEGA_DEG


def dist_time(d: float, L: float) -> float:
    """Time to reach cumulative distance d (m) within a rest-to-rest move of length L (m).

    Used to time individual half-cell nodes inside a merged segment (for Type-2
    precedence). tau(L,L) == move_time(L).
    """
    L = float(L); d = max(0.0, min(float(d), L))
    if L <= 0:
        return 0.0
    if L <= 2.0 * _D_ACC:                      # triangle, symmetric peak at L/2
        half = L / 2.0
        if d <= half:
            return math.sqrt(2.0 * d / ACC)
        return move_time(L) - math.sqrt(2.0 * (L - d) / ACC)
    # trapezoid
    if d <= _D_ACC:                            # accel phase
        return math.sqrt(2.0 * d / ACC)
    if d <= L - _D_ACC:                        # cruise phase
        return _T_ACC + (d - _D_ACC) / V_MAX
    return move_time(L) - math.sqrt(2.0 * (L - d) / ACC)   # decel phase


# orientation enum used by SMART parser: 0=West,1=North,2=East,3=South
def angle_between(o1: int, o2: int) -> float:
    """Smallest rotation in degrees between two orientation enum values."""
    d = abs(o1 - o2) % 4
    d = min(d, 4 - d)
    return 90.0 * d


if __name__ == "__main__":
    # self-test vs measured single-robot SMART finish times (spawn faces -y).
    # straight run starting +x => spawn(-y)->+x is a 90 deg turn (R=2.0) then move_time(k).
    meas_x = {1: 4.7, 2: 5.9, 3: 6.8, 4: 7.6, 5: 8.3, 6: 9.0, 8: 10.1, 12: 12.1,
              15: 13.6, 20: 16.1, 24: 18.2}
    print("k  meas_+x  model(R90+M)  resid")
    for k, t in sorted(meas_x.items()):
        model = turn_time(90) + move_time(k)
        print(f"{k:2d}  {t:6.2f}  {model:8.2f}  {model - t:+.2f}")
    # -y run (no rotation): one_-y measured 2.7, straight_-y_k4 measured 5.6
    print("-y k1 model", move_time(1), "meas 2.7")
    print("-y k4 model", move_time(4), "meas 5.6")
