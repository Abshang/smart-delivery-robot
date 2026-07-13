#pragma once
#include "grid.h"
#include <vector>
#include <tuple>

using namespace std;

// ===== State value stored in DP table ====== //

// each DP cell stores the best result reachable from (r,c) with exactly e energy left
// primary objective  : maximize customers served (higher = better)
// secondary objective: minimize energy consumed  (lower  = better)
// an INVALID/unreachable state is represented by customers = -1
struct DPVal
{
    int customers;   // max customers reachable from this state (-1 = unreachable)
    int energy_used; // min energy consumed to achieve 'customers' above

    DPVal() : customers(-1), energy_used(0) {}
    DPVal(int c, int e) : customers(c), energy_used(e) {}

    // returns true if this state is reachable
    bool valid() const { return customers >= 0; }

    // retruns true if 'other' is strictly better than this value
    // better = more customers, or same customrs with less energy used
    bool worseThan(const DPVal &other) const
    {
        if (!other.valid())
            return false;
        if (!valid())
            return true;
        if (other.customers != customers)
            return other.customers > customers;
        return other.energy_used < energy_used;
    }
};

// ===== parent tracking for path reconstruction ===== //

// records which (r,c,e) state we came FROM to reach the current state
// special flag 'via_teleport' marks that this step was a teleport jump
struct Parent
{
    int r, c, e;       // previous state coordinates
    bool via_teleport; // true if the move to current state was a teleport

    Parent() : r(-1), c(-1), e(-1), via_teleport(false) {}
    Parent(int r, int c, int e, bool tp = false)
        : r(r), c(c), e(e), via_teleport(tp) {}

    bool valid() const { return r >= 0; }
};

// ===== DP result ===== //

struct Step
{
    int r, c;          // grid position
    bool via_teleport; // true if robot arrived here through a teleport
};

struct DPResult
{
    int max_customers; // best number of customers served
    int energy_used;   // energy consumed on the optimal path
    vector<Step> path; // sequence of (r,c) positions from start to end
    bool reachable;    // false if no valid path exists at all
};

// ===== Main solver ===== //

// runs the 3D DP over the grid
// state space: dp[r][c][e] for r in [0,n), c in [0,m), e in [0,k]
// fills the table bottom-up (from bottom-right to top-left)
// Time complexity : O(n * m * k)
// Space complexity: O(n * m * k)
DPResult solveDP(const Grid &g);

// ===== Utilities ===== //

// prints the DP table slice at a fixed energy level (for debugging)
void printDPSlice(const vector<vector<vector<DPVal>>> &dp, int energy_level, int n, int m);

// prints the result to stdout in the format required by the problem statement
void printResult(const DPResult &res);