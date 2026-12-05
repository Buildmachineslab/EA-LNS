// kinodynamics.h ÃƒÂ¢Ã¢â€šÂ¬Ã¢â‚¬Â B1 kinodynamic duration model for the SMART foot-bot executor.
//
// C++ port of exec_repair/b2_surrogate/kinodynamics.py (the surrogate's duration
// model). THE C3 LOW-LEVEL COST MODEL MUST STAY BIT-CONSISTENT WITH THIS ÃƒÂ¢Ã¢â€šÂ¬Ã¢â‚¬Â the LNS
// accept gate scores plans with adg_surrogate.py, so if OrientationSIPP minimizes a
// different duration model than the surrogate computes, it will return plans the
// surrogate does not score well. Any change here must be mirrored in kinodynamics.py
// and re-checked by the M0 surrogate audit + the kino_selftest below.
//
// Constants are SMART defaults, source-confirmed (ToArgos.py:123 / footbot_diffusion.cpp),
// Calibrated for SMART defaults: v=2.0 m/s, a=0.5 m/s^2,
// omega=90 deg/s, cell=1 m. Robot spawns facing -y (South): a -y move incurs 0 rotation.
//
// Orientation enum (SMART parser, server/src/parser.cpp::getOrientation):
//   0 = West, 1 = North, 2 = East, 3 = South.
#pragma once
#include <cmath>
#include <algorithm>

namespace kino {

// --- frozen kinodynamic constants ---
constexpr double V_MAX     = 2.0;   // m/s   linear speed cap
constexpr double ACC       = 0.5;   // m/s^2 linear accel/decel
constexpr double OMEGA_DEG = 90.0;  // deg/s body angular rate
constexpr double CELL      = 1.0;   // m per grid cell
constexpr double SIM_DT    = 0.1;   // s simulation tick

constexpr double D_ACC = V_MAX * V_MAX / (2.0 * ACC);  // = 4.0 m to reach V_MAX
constexpr double T_ACC = V_MAX / ACC;                  // = 4.0 s to reach V_MAX

// Rest-to-rest duration of a merged straight run of n_cells (the executor merges
// consecutive moves into one accel-cruise-decel motion). Triangle if short, else trapezoid.
// Calibrated: M(1)=2.7, M(2)=3.9, M(3)=4.8, M(4)=5.6, M(8)=8.1, M(12)=10.1, M(20)=14.1.
inline double move_time(double n_cells) {
    const double L = n_cells * CELL;
    if (L <= 0.0) return 0.0;
    if (L <= 2.0 * D_ACC) return 2.0 * std::sqrt(L / ACC);          // triangular
    return 2.0 * T_ACC + (L - 2.0 * D_ACC) / V_MAX;                 // trapezoidal
}

// In-place rotation action duration for |angle_deg| (0/90/180). Body rotates at
// OMEGA_DEG (=> angle/90 s) plus a ~1.0 s fixed angular-PID settle per non-zero turn.
// Measured: R(90)=2.0 s, R(180)=3.0 s, R(0)=0.
inline double turn_time(double angle_deg) {
    const double a = std::fabs(angle_deg);
    if (a < 1e-6) return 0.0;
    return 1.0 + a / OMEGA_DEG;
}

// Time to reach cumulative distance d (m) within a rest-to-rest move of length L (m).
// Used to cost a mid-run interruption (a forced stop at distance d breaks the merge:
// the run becomes move_time(d) + wait + move_time(L-d) instead of move_time(L)).
// dist_time(L, L) == move_time(L).
inline double dist_time(double d, double L) {
    if (L <= 0.0) return 0.0;
    d = std::max(0.0, std::min(d, L));
    if (L <= 2.0 * D_ACC) {                         // triangle, symmetric peak at L/2
        const double half = L / 2.0;
        if (d <= half) return std::sqrt(2.0 * d / ACC);
        return move_time(L) - std::sqrt(2.0 * (L - d) / ACC);
    }
    if (d <= D_ACC)        return std::sqrt(2.0 * d / ACC);             // accel
    if (d <= L - D_ACC)    return T_ACC + (d - D_ACC) / V_MAX;         // cruise
    return move_time(L) - std::sqrt(2.0 * (L - d) / ACC);             // decel
}

// Smallest rotation in degrees between two orientation enum values (0=W,1=N,2=E,3=S).
inline double angle_between(int o1, int o2) {
    int d = std::abs(o1 - o2) % 4;
    d = std::min(d, 4 - d);
    return 90.0 * static_cast<double>(d);
}

}  // namespace kino
