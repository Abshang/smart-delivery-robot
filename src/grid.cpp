#include "grid.h"
#include <fstream>
#include <sstream>
#include <iostream>
#include <stdexcept>

using namespace std;

// ===== grid member functoins ===== //

bool Grid::inBounds(int r, int c) const
{
    return r >= 0 && r < n && c >= 0 && c < m;
}

bool Grid::isPassable(int r, int c) const
{
    if (!inBounds(r, c))
        return false;
    return cells[r][c] != CellType::OBSTACLE;
}

bool Grid::isGoal(int r, int c) const
{
    return inBounds(r, c) && cells[r][c] == CellType::GOAL;
}

const Teleport *Grid::getTeleport(int r, int c) const
{
    if (!inBounds(r, c))
        return nullptr;
    int idx = teleport_map[r][c];
    if (idx < 0)
        return nullptr;
    return &teleports[idx];
}

// ===== helpers ===== //

// maps a single character from input to cell-type
static CellType charToCell(char ch)
{
    switch (ch)
    {
    case 'S':
        return CellType::START;
    case 'G':
        return CellType::GOAL;
    case 'X':
        return CellType::OBSTACLE;
    case 'T':
        return CellType::TELEPORT;
    case '.':
        return CellType::EMPTY;
    default:
        throw runtime_error(string("Unknown cell character: ") + ch);
    }
}

// maps cell-type back to display character
static char cellToChar(CellType ct)
{
    switch (ct)
    {
    case CellType::START:
        return 'S';
    case CellType::GOAL:
        return 'G';
    case CellType::OBSTACLE:
        return 'X';
    case CellType::TELEPORT:
        return 'T';
    case CellType::EMPTY:
        return '.';
    }
    return '?';
}

// parses a single teleport line. expected formats:
//   "Teleport: (sr,sc) -> (dr,dc)"
//   "Teleport: (sr,sc) -> (dr,dc) cost c"
// row/col values in the file are 0-indexed.
static Teleport parseTeleportLine(const string &line)
{
    Teleport tp;
    tp.cost = 1;

    vector<int> nums;
    size_t i = 0;
    while (i < line.size())
    {
        if (isdigit(line[i]))
        {
            size_t j = i;
            while (j < line.size() && isdigit(line[j]))
                ++j;
            nums.push_back(stoi(line.substr(i, j - i)));
            i = j;
        }
        else
        {
            ++i;
        }
    }

    if (nums.size() < 4)
    {
        throw runtime_error("Malformed teleport line: " + line);
    }

    tp.src_r = nums[0];
    tp.src_c = nums[1];
    tp.dst_r = nums[2];
    tp.dst_c = nums[3];

    size_t costPos = line.find("cost");
    if (costPos != string::npos && nums.size() >= 5)
    {
        tp.cost = nums[4];
    }

    return tp;
}

// ===== core reader ===== //

static Grid parseGrid(istream &in)
{
    Grid g;
    g.start_r = g.start_c = -1;

    if (!(in >> g.n >> g.m >> g.k))
    {
        throw runtime_error("Failed to read n m k");
    }
    in.ignore();

    g.cells.assign(g.n, vector<CellType>(g.m, CellType::EMPTY));
    g.teleport_map.assign(g.n, vector<int>(g.m, -1));

    for (int r = 0; r < g.n; ++r)
    {
        string line;
        if (!getline(in, line))
        {
            throw runtime_error("Not enough grid rows in input");
        }

        int col = 0;
        for (char ch : line)
        {
            if (ch == ' ' || ch == '\t' || ch == '\r')
                continue;
            if (col >= g.m)
                break;

            CellType ct = charToCell(ch);
            g.cells[r][col] = ct;

            if (ct == CellType::START)
            {
                if (g.start_r != -1)
                {
                    throw runtime_error("Multiple START cells found");
                }
                g.start_r = r;
                g.start_c = col;
            }
            ++col;
        }

        if (col != g.m)
        {
            throw runtime_error(
                "Row " + to_string(r) + " has " + to_string(col) +
                " cells, expected " + to_string(g.m));
        }
    }

    if (g.start_r == -1)
    {
        throw runtime_error("No START cell 'S' found in grid");
    }

    string line;
    while (getline(in, line))
    {
        if (line.empty() || line.find_first_not_of(" \t\r\n") == string::npos)
            continue;
        if (line.rfind("Teleport", 0) != 0)
            continue;

        Teleport tp = parseTeleportLine(line);

        if (!g.inBounds(tp.src_r, tp.src_c))
        {
            throw runtime_error("Teleport source out of bounds: " + line);
        }
        if (!g.inBounds(tp.dst_r, tp.dst_c))
        {
            throw runtime_error("Teleport destination out of bounds: " + line);
        }
        if (g.cells[tp.dst_r][tp.dst_c] == CellType::OBSTACLE)
        {
            throw runtime_error(
                "Teleport destination is an obstacle (X) at (" +
                to_string(tp.dst_r) + "," + to_string(tp.dst_c) + ")");
        }
        if (g.cells[tp.src_r][tp.src_c] != CellType::TELEPORT)
        {
            throw runtime_error(
                "Teleport source cell is not 'T' in grid at (" +
                to_string(tp.src_r) + "," + to_string(tp.src_c) + ")");
        }
        if (tp.dst_r < tp.src_r || (tp.dst_r == tp.src_r && tp.dst_c < tp.src_c))
        {
            throw runtime_error("Teleport destination must be >= source (forward-only)");
        }

        int idx = static_cast<int>(g.teleports.size());
        g.teleport_map[tp.src_r][tp.src_c] = idx;
        g.teleports.push_back(tp);
    }

    return g;
}

// ===== public API ===== //

Grid readGrid(const string &filename)
{
    ifstream fin(filename);
    if (!fin.is_open())
    {
        throw runtime_error("Cannot open file: " + filename);
    }
    return parseGrid(fin);
}

Grid readGridFromStdin()
{
    return parseGrid(cin);
}

void printGrid(const Grid &g)
{
    cout << "Grid " << g.n << "x" << g.m << "  energy=" << g.k << "\n";
    cout << "Start: (" << g.start_r << "," << g.start_c << ")\n";

    cout << "   ";
    for (int c = 0; c < g.m; ++c)
        cout << c % 10 << " ";
    cout << "\n";

    for (int r = 0; r < g.n; ++r)
    {
        cout << r % 10 << "  ";
        for (int c = 0; c < g.m; ++c)
        {
            cout << cellToChar(g.cells[r][c]) << " ";
        }
        cout << "\n";
    }

    if (!g.teleports.empty())
    {
        cout << "Teleports:\n";
        for (const auto &tp : g.teleports)
        {
            cout << "  (" << tp.src_r << "," << tp.src_c << ") -> ("
                 << tp.dst_r << "," << tp.dst_c << ")  cost=" << tp.cost << "\n";
        }
    }
}