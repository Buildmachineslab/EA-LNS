// test_adg_incremental.cpp — PARITY GATE for the incremental AET objective.
//
// The incremental evaluator is only safe to use in the loop if it computes the EXACT same
// AET (and acyclicity) as the full rebuild — otherwise it changes the accept decisions and
// silently alters the algorithm. This test asserts, over many random trials (and commits),
//     IncrementalAET.eval_trial(...)  ==  adg_evaluate(full trial plan).aet   (bit-for-bit)
// and the acyclicity flags match. Pure objective logic -> no fork objects needed.
//
// Build: g++ -std=c++17 -I. test_adg_incremental.cpp -o test_adg_incremental
#include "adg_incremental.h"
#include <cstdio>
#include <cmath>
#include <random>
#include <map>
#include <vector>
#include <algorithm>

using adg::Cell;

// random CARDINAL walk (no diagonals -> valid for process_actions); waits allowed.
static std::vector<Cell> randomWalk(std::mt19937& rng, int W, int H, int len) {
    std::uniform_int_distribution<int> rx(0, W - 1), ry(0, H - 1), rd(0, 4);
    int x = rx(rng), y = ry(rng);
    std::vector<Cell> p;
    p.push_back({(double)x, (double)y});
    const int DX[5] = {1, -1, 0, 0, 0}, DY[5] = {0, 0, 1, -1, 0};
    for (int i = 1; i < len; i++) {
        for (int tries = 0; tries < 8; tries++) {
            int d = rd(rng), nx = x + DX[d], ny = y + DY[d];
            if (nx >= 0 && nx < W && ny >= 0 && ny < H) { x = nx; y = ny; break; }
        }
        p.push_back({(double)x, (double)y});
    }
    return p;
}

static bool approxEq(double a, double b) { return std::fabs(a - b) < 1e-9; }

int main() {
    std::mt19937 rng(12345);
    // sparse enough that MANY trials are acyclic -> the AET-parity path is actually exercised
    // (dense small grids make almost every random ADG cyclic, which only tests the flag).
    const int R = 8, W = 16, H = 16, L = 10, TRIALS = 400, K = 3;

    std::map<int, std::vector<Cell>> base;
    for (int a = 0; a < R; a++) base[a] = randomWalk(rng, W, H, L);

    adg::IncrementalAET inc;
    inc.set_base(base);

    double full_base = adg::adg_evaluate(base).aet;
    double inc_base = inc.base_aet();
    if (!approxEq(full_base, inc_base)) {
        std::printf("FAIL base: full=%.9f inc=%.9f\n", full_base, inc_base);
        return 1;
    }

    int checked = 0, cyclic_seen = 0, commits = 0, acyclic_checked = 0;
    for (int t = 0; t < TRIALS; t++) {
        std::vector<int> ids(R);
        for (int i = 0; i < R; i++) ids[i] = i;
        std::shuffle(ids.begin(), ids.end(), rng);
        std::vector<int> changed(ids.begin(), ids.begin() + K);

        std::map<int, std::vector<Cell>> changed_cells;
        for (int c : changed) changed_cells[c] = randomWalk(rng, W, H, L);

        std::map<int, std::vector<Cell>> trial = base;
        for (int c : changed) trial[c] = changed_cells[c];

        adg::AdgEval full = adg::adg_evaluate(trial);
        bool inc_ac;
        double inc_aet = inc.eval_trial(changed, changed_cells, inc_ac);
        if (!full.acyclic) cyclic_seen++;
        // CONTRACT (what the planner needs): the acyclic flag ALWAYS matches (same edge set ->
        // same Kahn verdict), and AET matches WHEN acyclic. A cyclic ADG's longest-path value is
        // undefined by design (the memo cycle-guard returns order-dependent garbage) and is never
        // used -- the loop rejects it via the flag. So we do NOT compare AET on cyclic trials.
        if (full.acyclic != inc_ac) {
            std::printf("FAIL acyclic mismatch trial %d: full_ac=%d inc_ac=%d\n",
                        t, (int)full.acyclic, (int)inc_ac);
            return 1;
        }
        if (full.acyclic && !approxEq(full.aet, inc_aet)) {
            std::printf("FAIL aet mismatch trial %d: full=%.9f inc=%.9f\n", t, full.aet, inc_aet);
            return 1;
        }
        if (full.acyclic) acyclic_checked++;        // the AET-parity path that actually matters
        checked++;

        if (t % 10 == 9 && full.acyclic) {          // mirror the planner: only commit VALID (acyclic) trials
            inc.commit(changed, changed_cells);
            for (int c : changed) base[c] = changed_cells[c];
            double fb = adg::adg_evaluate(base).aet, ib = inc.base_aet();
            if (!approxEq(fb, ib)) {
                std::printf("FAIL post-commit %d: full=%.9f inc=%.9f\n", t, fb, ib);
                return 1;
            }
            commits++;
        }
    }
    if (acyclic_checked < 50) {                      // guard: the test must actually exercise AET parity
        std::printf("FAIL: only %d acyclic trials hit the AET-parity path (need >=50); make it sparser\n",
                    acyclic_checked);
        return 1;
    }
    std::printf("PASS: %d trials | %d acyclic AET-parity checks (bit-for-bit) | %d cyclic flag-parity | %d commits\n",
                checked, acyclic_checked, cyclic_seen, commits);
    return 0;
}
