#include "grid.h"
#include "dp.h"
#include "solver.h"
#include <iostream>
#include <chrono>
#include <string>

using namespace std;
using namespace chrono;

// ===== timer ===== //
static long long elapsed_us(steady_clock::time_point t0)
{
    return duration_cast<microseconds>(steady_clock::now() - t0).count();
}

// ===== usage ===== //
static void usage(const char *prog)
{
    cerr << "\nUsage: " << prog << " [options] [input_file]\n"
         << "  (reads stdin if no file given)\n\n"
         << "--- Base mode -------------------------------------------\n"
         << "  --dp          Base DP only            (default)\n"
         << "  --bfs         BFS only\n"
         << "  --greedy      Greedy only\n"
         << "  --all         DP + BFS + Greedy + comparison table\n"
         << "\n--- Level-up extensions ---------------------------------\n"
         << "  --extended    DP with variable teleport costs\n"
         << "  --fourdir     4-direction Dijkstra\n"
         << "  --multi       Two-robot shared-energy DP\n"
         << "  --levelup     All three extensions together\n"
         << "\n--- Comparison ------------------------------------------\n"
         << "  --compare     Base DP vs Extended DP\n"
         << "  --compare4    Base DP vs 4-direction\n"
         << "\n--- Display ---------------------------------------------\n"
         << "  --no-grid     Suppress grid printout\n"
         << "  --no-path     Suppress path in output\n"
         << "  --time        Show runtime of each algorithm\n"
         << "  --help        Show this message\n\n";
}

// ===== print helper ===== //
static void printRes(const DPResult &res, bool show_path)
{
    if (!show_path)
    {
        cout << "Max customers served: " << res.max_customers << "\n";
        cout << "Energy used: " << res.energy_used << "\n";
    }
    else
    {
        printResult(res);
    }
}

// ===== comparison table: base DP vs another solver ===== //
static void compareTwo(const string &label_a, const DPResult &a,
                       const string &label_b, const DPResult &b)
{
    cout << "+------------------------------------------------------------+\n";
    cout << "|  " << label_a << "  vs  " << label_b << "\n";
    cout << "+----------------------+-------------------------------------+\n";
    cout << "| " << label_a << " | "
         << a.max_customers << " cust / " << a.energy_used << " energy\n";
    cout << "| " << label_b << " | "
         << b.max_customers << " cust / " << b.energy_used << " energy\n";
    cout << "+----------------------+-------------------------------------+\n";

    if (b.max_customers > a.max_customers)
        cout << "[*] " << label_b << " found MORE customers ("
             << b.max_customers - a.max_customers << " extra).\n";
    else if (b.energy_used < a.energy_used)
        cout << "[*] " << label_b << " used LESS energy ("
             << a.energy_used - b.energy_used << " saved).\n";
    else if (b.max_customers < a.max_customers)
        cout << "[!] " << label_b << " found FEWER customers.\n";
    else
        cout << "[OK] Both algorithms found the same optimal result.\n";
    cout << "\n";
}

// ===== main ===== //
int main(int argc, char *argv[])
{
    // parse flags 
    bool run_dp = false;
    bool run_bfs = false;
    bool run_greedy = false;
    bool run_all = false;
    bool run_extended = false;
    bool run_fourdir = false;
    bool run_multi = false;
    bool run_levelup = false;
    bool run_compare = false;
    bool run_compare4 = false;
    bool show_grid = true;
    bool show_path = true;
    bool show_time = false;
    string filename;

    for (int i = 1; i < argc; ++i)
    {
        string a = argv[i];
        if (a == "--dp")
            run_dp = true;
        else if (a == "--bfs")
            run_bfs = true;
        else if (a == "--greedy")
            run_greedy = true;
        else if (a == "--all")
            run_all = true;
        else if (a == "--extended")
            run_extended = true;
        else if (a == "--fourdir")
            run_fourdir = true;
        else if (a == "--multi")
            run_multi = true;
        else if (a == "--levelup")
            run_levelup = true;
        else if (a == "--compare")
            run_compare = true;
        else if (a == "--compare4")
            run_compare4 = true;
        else if (a == "--no-grid")
            show_grid = false;
        else if (a == "--no-path")
            show_path = false;
        else if (a == "--time")
            show_time = true;
        else if (a == "--help")
        {
            usage(argv[0]);
            return 0;
        }
        else if (a[0] != '-')
            filename = a;
        else
        {
            cerr << "Unknown option: " << a << "\n";
            usage(argv[0]);
            return 1;
        }
    }

    // expand shortcuts
    if (run_all)
    {
        run_dp = run_bfs = run_greedy = true;
    }
    if (run_levelup)
    {
        run_extended = run_fourdir = run_multi = true;
    }
    if (run_compare)
    {
        run_dp = run_extended = true;
    }
    if (run_compare4)
    {
        run_dp = run_fourdir = true;
    }

    // default: base DP
    bool any = run_dp || run_bfs || run_greedy ||
               run_extended || run_fourdir || run_multi;
    if (!any)
        run_dp = true;

    // load grid 
    Grid g;
    try
    {
        g = filename.empty() ? readGridFromStdin() : readGrid(filename);
    }
    catch (const exception &ex)
    {
        cerr << "ERROR: " << ex.what() << "\n";
        return 1;
    }

    if (show_grid)
    {
        printGrid(g);
        cout << "\n";
    }

    //  results storage 
    DPResult dp_res, bfs_res, greedy_res, ext_res, fd_res;

    //  base DP 
    if (run_dp)
    {
        auto t0 = steady_clock::now();
        dp_res = solveDP(g);
        long long us = elapsed_us(t0);
        cout << "=== Dynamic Programming (base) ===\n";
        printRes(dp_res, show_path);
        if (show_time)
            cout << "Runtime: " << us << " us\n";
        cout << "\n";
    }

    //  BFS 
    if (run_bfs)
    {
        auto t0 = steady_clock::now();
        bfs_res = solveBFS(g);
        long long us = elapsed_us(t0);
        cout << "=== BFS ===\n";
        printRes(bfs_res, show_path);
        if (show_time)
            cout << "Runtime: " << us << " us\n";
        cout << "\n";
    }

    //  greedy 
    if (run_greedy)
    {
        auto t0 = steady_clock::now();
        greedy_res = solveGreedy(g);
        long long us = elapsed_us(t0);
        cout << "=== Greedy ===\n";
        printRes(greedy_res, show_path);
        if (show_time)
            cout << "Runtime: " << us << " us\n";
        cout << "\n";
    }

    //  base comparison table 
    if (run_all)
    {
        printComparison(dp_res, greedy_res, bfs_res);
        cout << "\n";
    }

    //  comparison: base DP vs Extended 
    if (run_compare && dp_res.reachable && ext_res.reachable)
        compareTwo("Base DP   ", dp_res, "Extended  ", ext_res);

    //  comparison: base DP vs 4-direction 
    if (run_compare4 && dp_res.reachable && fd_res.reachable)
        compareTwo("Base DP   ", dp_res, "4-Dir     ", fd_res);

    return 0;
}