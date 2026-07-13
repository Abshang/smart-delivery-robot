#pragma once
#include "grid.h"
#include "dp.h"

using namespace std;

// ===== Shared result type ===== //
// both solvers return the same DP result struct for easy comparison with DP
// 'reachable' is false when the start cell itself is blocked

// ===== Greedy solver ===== //
// strategy: at each step choose the neighbour that has the
// highest immediate goal count in a local window. if equal, prefer the
// direction with more goals in the remaining raechable arae (greedy score)
// this is not guarantead to find the global optimum , used for comparison
//
// time complexity : O(n * m)  — single forward pass
// space complexity: O(n * m)  — score precomputation table

DPResult solveGreedy(const Grid &g);

// ===== BFS solver ===== //

// explores all raechable states (r,c,e) using BFS
// finds the path that maximises customers; among equal paths picks
// the one raeched with the most energy left
// this is opitmal but has the same O(n*m*k) complexity as DP
// included to demonstrate BFS vs DP trade offs in the report

// time complexity : O(n* m *k)
// space complexity: O(n* m *k)
DPResult solveBFS(const Grid &g);

// ===== comparison printer ===== //
// prints a side by side comparison table of all three solvers

void printComparison(const DPResult &dp,
                     const DPResult &greedy,
                     const DPResult &bfs);