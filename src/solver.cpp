#include "solver.h"
#include <iostream>
#include <queue>
#include <climits>
#include <algorithm>

using namespace std;

// =============================================================================
// GREEDY SOLVER
// =============================================================================
//
// precompute suffix_goals[r][c] = number of GOAL cells in the recatngle
// from (r,c) to (N-1, M-1). acts as a heuristic for "how promising is
// this direction?"
//
// at each step the robot is at (r,c) with e energy:
//   - collect score if current cell is GOAL
//   - if on a teleport cell: warp to destination immediately
//   - otherwise try RIGHT and DOWN:
//       score_right = suffix_goals[r][c+1]  (if passable)
//       score_down  = suffix_goals[r+1][c]  (if passable)
//     pick the direction with the higher suffix score
//     ties broken by: right preferred (arbitrary but deterministic)
//   - stop when energy runs out or no valid move exists
//
// limitation: greedy can miss globally better paths when a locally worse
// direction leads to a cluster of goals further ahead

DPResult solveGreedy(const Grid &g)
{
    const int N = g.n;
    const int M = g.m;

    // precompute 2D sufix goal count
    // suffix[r][c] = goals in rectangle (r,c)..(N-1,M-1)
    vector<vector<int>> suffix(N + 1, vector<int>(M + 1, 0));
    for (int r = N - 1; r >= 0; --r)
    {
        for (int c = M - 1; c >= 0; --c)
        {
            int here = g.isGoal(r, c) ? 1 : 0;
            suffix[r][c] = here + suffix[r + 1][c] + suffix[r][c + 1] - suffix[r + 1][c + 1]; // inclusion-exclusion
        }
    }

    // greedy walk
    DPResult res;
    res.reachable = true;
    res.max_customers = 0;
    res.energy_used = 0;

    int r = g.start_r, c = g.start_c, e = g.k;

    while (true)
    {
        // collect score at current cell
        if (g.isGoal(r, c))
            res.max_customers++;

        res.path.push_back({r, c, false});

        // teleport
        const Teleport *tp = g.getTeleport(r, c);
        if (tp != nullptr)
        {
            res.path.back().via_teleport = true;
            r = tp->dst_r;
            c = tp->dst_c;
            continue;
        }

        // no energy left
        if (e == 0)
            break;

        // evalaute neighbours
        bool can_right = (c + 1 < M) && g.isPassable(r, c + 1);
        bool can_down = (r + 1 < N) && g.isPassable(r + 1, c);

        if (!can_right && !can_down)
            break; // trapped

        int score_right = can_right ? suffix[r][c + 1] : -1;
        int score_down = can_down ? suffix[r + 1][c] : -1;

        // choose direciton with higher suffix score; ties go right
        if (can_right && (!can_down || score_right >= score_down))
        {
            ++c;
        }
        else
        {
            ++r;
        }
        --e;
        res.energy_used++;
    }

    return res;
}

// =============================================================================
// BFS SOLVER
// =============================================================================
//
// state: (r,c, e) - robot at cell (r,c) with e energy remaining
// Encoded as a single integer for O(1) lookup
//
// For each state we track:
//   best_cust[state] - max customers collected when reaching this state
//   best_e[state]    - energy remaining when best_cust was achieved (tie-break)
//
// a state is re-enqueued only when we find a strictly better result
// is_terminal[state] - true if the robot stopped here (no further move taken)
//
// time  complexity: O(n * m * k)
// space complexity: O(n * m * k)

struct BFSState
{
    int r, c, e;   // position and energy remaining
    int customers; // customers collected so far
};

DPResult solveBFS(const Grid &g)
{
    const int N = g.n;
    const int M = g.m;
    const int K = g.k;

    // encode (r,c,e) -> single flat index
    auto idx = [&](int r, int c, int e)
    {
        return (r * M + c) * (K + 1) + e;
    };
    int total = N * M * (K + 1);

    vector<int> best_cust(total, -1); // -1 = never visited
    vector<int> best_e(total, -1);
    vector<int> came_from(total, -1);       // parent state index (-1 = no parent)
    vector<bool> came_tp(total, false);     // arrived via teleport?
    vector<bool> is_terminal(total, false); // robot stoped here

    queue<BFSState> q;

    int sr = g.start_r, sc = g.start_c;
    int start_cust = g.isGoal(sr, sc) ? 1 : 0;
    int si = idx(sr, sc, K);
    best_cust[si] = start_cust;
    best_e[si] = K;
    q.push({sr, sc, K, start_cust});

    while (!q.empty())
    {
        BFSState cur = q.front();
        q.pop();
        int ci = idx(cur.r, cur.c, cur.e);

        // discard stale entries - both fields must match current best
        if (best_cust[ci] != cur.customers || best_e[ci] != cur.e)
            continue;

        // ===== Teleport ===== //
        const Teleport *tp = g.getTeleport(cur.r, cur.c);
        if (tp != nullptr && g.isPassable(tp->dst_r, tp->dst_c))
        {
            int dr = tp->dst_r, dc = tp->dst_c;
            // warp is free - energy stays the same
            int nc = cur.customers + (g.isGoal(dr, dc) ? 1 : 0);
            int ni = idx(dr, dc, cur.e);
            if (nc > best_cust[ni] || (nc == best_cust[ni] && cur.e > best_e[ni]))
            {
                best_cust[ni] = nc;
                best_e[ni] = cur.e;
                came_from[ni] = ci;
                came_tp[ni] = true;
                q.push({dr, dc, cur.e, nc});
            }
            continue; // teleport cell: skip normal move logic
        }

        // ===== Normal moves: RIGHT and DOWN ===== //
        if (cur.e > 0)
        {
            const int ddr[] = {0, 1};
            const int ddc[] = {1, 0};
            for (int d = 0; d < 2; ++d)
            {
                int nr = cur.r + ddr[d];
                int nc_r = cur.c + ddc[d];
                if (!g.isPassable(nr, nc_r))
                    continue;

                int ne = cur.e - 1;
                int ncust = cur.customers + (g.isGoal(nr, nc_r) ? 1 : 0);
                int ni = idx(nr, nc_r, ne);

                // accept if more customers or same customers with more energy left
                if (ncust > best_cust[ni] ||
                    (ncust == best_cust[ni] && ne > best_e[ni]))
                {
                    best_cust[ni] = ncust;
                    best_e[ni] = ne;
                    came_from[ni] = ci;
                    came_tp[ni] = false;
                    q.push({nr, nc_r, ne, ncust});
                }
            }
        }

        // robot can always choose to stop  every visited state is terminal
        is_terminal[ci] = true;
    }

    // ===== Find best terminal state ====== //
    // only states where the robot actually stopped are valid answer
    DPResult res;
    res.reachable = false;

    int best_total = -1, best_energy_used = INT_MAX;
    int best_idx = -1;

    for (int r = 0; r < N; ++r)
    {
        for (int c = 0; c < M; ++c)
        {
            if (!g.isPassable(r, c))
                continue;
            for (int e = 0; e <= K; ++e)
            {
                int i = idx(r, c, e);
                if (!is_terminal[i] || best_cust[i] < 0)
                    continue;
                int used = K - e;
                if (best_cust[i] > best_total ||
                    (best_cust[i] == best_total && used < best_energy_used))
                {
                    best_total = best_cust[i];
                    best_energy_used = used;
                    best_idx = i;
                }
            }
        }
    }

    if (best_idx < 0)
    {
        res.max_customers = 0;
        res.energy_used = 0;
        return res;
    }

    res.reachable = true;
    res.max_customers = best_total;
    res.energy_used = best_energy_used;

    // ===== Path reconstruction ===== //
    // trace came from backwards then reverse
    vector<pair<int, bool>> trace;
    int cur_i = best_idx;
    while (cur_i != -1)
    {
        trace.push_back({cur_i, came_tp[cur_i]});
        cur_i = came_from[cur_i];
    }
    reverse(trace.begin(), trace.end());

    for (auto &[si2, tp_flag] : trace)
    {
        int r2 = si2 / (M * (K + 1));
        int rem = si2 % (M * (K + 1));
        int c2 = rem / (K + 1);
        res.path.push_back({r2, c2, tp_flag});
    }

    return res;
}

// ===== COMPARISON PRINTER ===== //

void printComparison(const DPResult &dp,
                     const DPResult &greedy,
                     const DPResult &bfs)
{
    auto cell = [&](const DPResult &r) -> string
    {
        if (!r.reachable)
            return "N/A";
        return to_string(r.max_customers) + " cust / " +
               to_string(r.energy_used) + " energy";
    };

    cout << "\n";
    cout << "+-----------------------------------------------------+\n";
    cout << "|              Algorithm Comparison                   |\n";
    cout << "+--------------+--------------------------------------+\n";
    cout << "| Algorithm    | Customers served / Energy used       |\n";
    cout << "+--------------+--------------------------------------+\n";
    cout << "| DP (optimal) | " << cell(dp) << "                    |"
                                               "\n";
    cout << "| BFS          | " << cell(bfs) << "                    |"
                                                "\n";
    cout << "| Greedy       | " << cell(greedy) << "                    |"
                                                   "\n";
    cout << "+--------------+--------------------------------------+\n";

    if (greedy.reachable && dp.reachable)
    {
        if (greedy.max_customers < dp.max_customers)
            cout << "[!] Greedy missed "
                 << (dp.max_customers - greedy.max_customers)
                 << " customer(s) vs optimal.\n";
        else if (greedy.energy_used > dp.energy_used)
            cout << "[!] Greedy used "
                 << (greedy.energy_used - dp.energy_used)
                 << " extra energy vs optimal.\n";
        else
            cout << "[OK] Greedy matched optimal on this input.\n";
    }
}