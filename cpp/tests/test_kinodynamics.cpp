// kino_selftest.cpp Ã¢â‚¬â€ verify kinodynamics.h reproduces kinodynamics.py's FORMULA
// values exactly (port fidelity), and demonstrate the mid-run interruption penalty.
// Build: g++ -std=c++17 -O2 kino_selftest.cpp -o kino_selftest && ./kino_selftest
#include "kinodynamics.h"
#include <cstdio>
#include <cmath>
using namespace kino;

static int fails = 0;
static void chk(const char* name, double got, double exp) {
    double e = std::fabs(got - exp);
    std::printf("%-18s got=%9.4f  exp=%9.4f  %s\n", name, got, exp, e < 1e-3 ? "ok" : "FAIL");
    if (e >= 1e-3) ++fails;
}

int main() {
    // move_time: rest-to-rest merged straight run (formula, not the measured calibration)
    chk("move(1)",  move_time(1),  2.8284);   // 2*sqrt(1/0.5)
    chk("move(2)",  move_time(2),  4.0000);
    chk("move(4)",  move_time(4),  5.6569);
    chk("move(8)",  move_time(8),  8.0000);    // boundary L == 2*D_ACC
    chk("move(12)", move_time(12), 10.0000);   // trapezoid: 8 + (12-8)/2
    chk("move(20)", move_time(20), 14.0000);
    // turn_time
    chk("turn(0)",   turn_time(0),   0.0);
    chk("turn(90)",  turn_time(90),  2.0);
    chk("turn(180)", turn_time(180), 3.0);
    // angle_between (enum 0=W,1=N,2=E,3=S)
    chk("angle(3,2)", angle_between(3, 2), 90.0);    // S->E
    chk("angle(1,3)", angle_between(1, 3), 180.0);   // N->S
    chk("angle(2,2)", angle_between(2, 2), 0.0);
    // dist_time consistency
    chk("dist(8,8)=M(8)", dist_time(8, 8), move_time(8));
    chk("dist(4,8)mid",   dist_time(4, 8), 4.0);     // symmetric midpoint of an 8-run

    // The interruption penalty (ruling #2): a forced stop mid straight-run breaks the
    // accel-cruise-decel merge -> two rest-to-rest moves. This extra is exactly the
    // Mid-run interruption timing check.
    double merged = move_time(8);
    double broken = move_time(4) + move_time(4);
    std::printf("\nmerged M(8)=%.4f   broken M(4)+M(4)=%.4f   interruption penalty=+%.4f s\n",
                merged, broken, broken - merged);

    std::printf(fails ? "\nSELFTEST FAILED (%d)\n" : "\nSELFTEST OK\n", fails);
    return fails ? 1 : 0;
}
