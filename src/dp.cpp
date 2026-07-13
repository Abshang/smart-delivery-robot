#include "dp.h"
#include <iostream>
#include <climits>

using namespace std;

// =============================================================================
// DP
// =============================================================================
//
// state : (r, c, e) — robot at cell (r,c) with e energy remaining
//
// dp[r][c][e]    = max cusotmers reachable FROM this state
// steps[r][c][e] = min moves on the optimal  path from this staet
//
// tranistion:
//   teleport cell T at (r,c):
//     dp[r][c][e]    = score(r,c) + dp[dst_r][dst_c][e]     (warp is free)
//     steps[r][c][e] = 1 + steps[dst_r][dst_c][e]             (entering T = 1 move)
//
//   normal cell, e > 0:
//     candidtaes: move RIGHT (r,c+1,e-1) and move DOWN (r+1,c,e-1)
//     pick: more customers first, then fewer total steps (= less energy used)
//
//   terminal (e == 0 or no valid neighbuor):
//     dp[r][c][e]    = score(r,c)
//     steps[r][c][e] = 0
//
// teleport destiantions always have (dst_r >= src_r, dst_c >= src_c), so they
// are always filed before the source  the fill order is safe

DPResult solveDP(const Grid &g)
{
    const int N = g.n;
    const int M = g.m;
    const int K = g.k;

    // dp[r][c][e]: max customers from state (r,c,e)
    vector<vector<vector<int>>> dp(N,
                                   vector<vector<int>>(M, vector<int>(K + 1, -1)));

    // steps[r][c][e]: min moves on the best path from (r,c,e)
    vector<vector<vector<int>>> steps(N,
                                      vector<vector<int>>(M, vector<int>(K + 1, 0)));

    // nxt[r][c][e]: next state chosen on the optimal path
    vector<vector<vector<Parent>>> nxt(N,
                                       vector<vector<Parent>>(M, vector<Parent>(K + 1)));

    // ===== Bottom-up fill ===== //
    for (int r = N - 1; r >= 0; --r)
    {
        for (int c = M - 1; c >= 0; --c)
        {

            if (!g.isPassable(r, c))
                continue;

            int score = g.isGoal(r, c) ? 1 : 0;

            for (int e = 0; e <= K; ++e)
            {

                // ===== Teleport cell ===== //
                const Teleport *tp = g.getTeleport(r, c);
                if (tp != nullptr)
                {
                    int dr = tp->dst_r, dc = tp->dst_c;
                    if (g.isPassable(dr, dc) && dp[dr][dc][e] >= 0)
                    {
                        dp[r][c][e] = score + dp[dr][dc][e];
                        steps[r][c][e] = steps[dr][dc][e];
                        nxt[r][c][e] = Parent(dr, dc, e, /*via_teleport=*/true);
                    }
                    else
                    {
                        // destination unreachable or obstacle  robot stops at dst
                        int dst_score = g.isGoal(dr, dc) ? 1 : 0;
                        dp[r][c][e] = score + dst_score;
                        steps[r][c][e] = 0;
                        nxt[r][c][e] = Parent(dr, dc, e, true);
                    }
                    continue; // teleport: skip normal move evaluation
                }

                // ===== Terminal: out of energy ===== //
                if (e == 0)
                {
                    dp[r][c][e] = score;
                    steps[r][c][e] = 0;
                    continue;
                }

                //  ===== Evaluate RIGHT and DOWN, also consider stopping here ===== //

                // "stopping" means collecting score and making no further move
                // it is always a valid option and may save energy vs continuing

                int best_cust = score; // baseline: stop here, collect score
                int best_steps = 0;    // 0 addiitonal moves if we stop
                Parent best_p;         // inavlid parent = leaf (stopped)

                auto tryMove = [&](int nr, int nc, bool tp_flag = false)
                {
                    if (!g.isPassable(nr, nc))
                        return;
                    int nval = dp[nr][nc][e - 1];
                    if (nval < 0)
                        return;
                    int total = score + nval;
                    int s = 1 + steps[nr][nc][e - 1];
                    if (total > best_cust || (total == best_cust && s < best_steps))
                    {
                        best_cust = total;
                        best_steps = s;
                        best_p = Parent(nr, nc, e - 1, tp_flag);
                    }
                };

                tryMove(r, c + 1); // right
                tryMove(r + 1, c); // down

                dp[r][c][e] = best_cust;
                steps[r][c][e] = best_steps;
                nxt[r][c][e] = best_p;
            }
        }
    }

    // ===== extract answer ===== //
    DPResult result;
    result.reachable = false;

    int sr = g.start_r, sc = g.start_c;
    int ans_cust = dp[sr][sc][K];

    if (ans_cust < 0)
    {
        result.max_customers = 0;
        result.energy_used = 0;
        return result;
    }

    result.reachable = true;
    result.max_customers = ans_cust;
    result.energy_used = steps[sr][sc][K];

    // ===== path reconsturctoin ===== //
    int cr = sr, cc = sc, ce = K;
    while (true)
    {
        result.path.push_back({cr, cc, false});
        Parent p = nxt[cr][cc][ce];
        if (!p.valid())
            break;

        if (p.via_teleport)
            result.path.back().via_teleport = true;

        cr = p.r;
        cc = p.c;
        ce = p.e;
    }

    return result;
}

// ===== debug ===== //

void printDPSlice(const vector<vector<vector<DPVal>>> &dp, int e, int n, int m)
{
    cout << "DP slice at energy=" << e << "  (customers):\n";
    for (int r = 0; r < n; ++r)
    {
        for (int c = 0; c < m; ++c)
        {
            const DPVal &v = dp[r][c][e];
            if (!v.valid())
                cout << " -- ";
            else
                cout << "  " << v.customers;
        }
        cout << "\n";
    }
}

// ===== output formatter ===== //

void printResult(const DPResult &res)
{
    if (!res.reachable)
    {
        cout << "No reachable path found.\n";
        return;
    }

    cout << "Max customers served: " << res.max_customers << "\n";
    cout << "Energy used: " << res.energy_used << "\n";

    if (res.path.empty())
        return;

    cout << "Path:\n";
    for (int i = 0; i < (int)res.path.size(); ++i)
    {
        const Step &s = res.path[i];
        if (i > 0)
            cout << " -> ";
        cout << "(" << s.r << "," << s.c << ")";
        if (s.via_teleport)
            cout << " -> T";
    }
    cout << "\n";
}