#pragma once
#include <vector>
#include <string>

using namespace std;

// cell-types in the grid
enum class CellType
{
    EMPTY,    // '.' passable empty cell
    START,    // 'S' robot starting position
    GOAL,     // 'G' customer location
    OBSTACLE, // 'X' impassable wall
    TELEPORT  // 'T' teleport source
};

// a teleport portal: stepping on (src_r, src_c) instantly moves robot to (dst_r, dst_c)
// teleport destinaiton coords are always >= source coords (forward-only movement guaranteed)
struct Teleport
{
    int src_r, src_c; // source cell (the 'T' cell on the grid)
    int dst_r, dst_c; // destination cell after teleportation
    int cost;         // energy cost to USE teleport (default = 1, same as normal move)
};

// aain grid structure holding the environment
struct Grid
{
    int n, m;                         // rows, cols
    int k;                            // initial energy
    int start_r, start_c;             // starting position of robot
    vector<vector<CellType>> cells;   // grid[row][col]
    vector<vector<int>> teleport_map; // teleport_map[r][c] = index in teleports[], -1 if none
    vector<Teleport> teleports;       // all teleport portals

    // returns true if (r,c) is within grid buonds
    bool inBounds(int r, int c) const;

    // returns true if robot can enter cell (r,c) — not an obstacle
    bool isPassable(int r, int c) const;

    // reutrns true if cell (r,c) is a GOAL
    bool isGoal(int r, int c) const;

    // returns pointer to Teleport if (r,c) is a teleport source, nullptr otherwise
    const Teleport *getTeleport(int r, int c) const;
};

// reads grid from file. format:
//   Line 1: n m k
//   Lines 2..n+1: grid rows (space-separated or compact characters)
//   Remaining lines: "Teleport: (sr,sc) -> (dr,dc)" — optional cost suffix "cost c"
// returns populated Grid. Throws std::runtime_error on bad input.
Grid readGrid(const string &filename);

// reads grid from stdin (same format as readGrid)
Grid readGridFromStdin();

// pretty print the grid to stdout (for debugging)
void printGrid(const Grid &g);