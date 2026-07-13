# Smart Delivery Robot

An intelligent order-delivery robot simulator implemented in **C++17** using Dynamic Programming, Breadth-First Search, and a Greedy heuristic.

The robot operates in a two-dimensional restaurant grid, starting from a fixed location and attempting to serve the maximum number of customers before exhausting its available energy.

---

## Overview

Modern automated restaurants can use delivery robots to transport orders between preparation areas and customer tables.

This project models the restaurant floor as an `n × m` grid. The robot must navigate through the environment while respecting obstacles, movement restrictions, teleport portals, and a limited energy budget.

The primary objective is to:

1. Maximize the number of customers served.
2. Minimize the amount of energy used among all solutions serving the same number of customers.

The project implements and compares three different algorithms:

* Dynamic Programming
* Breadth-First Search
* Greedy Search

Both Dynamic Programming and BFS produce an optimal result. The Greedy solver is faster but is not guaranteed to find the globally optimal path.

---

## Features

* Energy-constrained robot navigation
* Right and downward movement
* Impassable obstacle cells
* Instant teleport portals
* Maximum-customer optimization
* Minimum-energy tie-breaking
* Complete optimal path reconstruction
* Dynamic Programming solver
* BFS-based optimal solver
* Greedy heuristic solver
* Input validation and descriptive error messages
* Runtime measurement
* Command-line interface
* Algorithm comparison mode
* Support for custom grid test cases

---

## Grid Symbols

| Symbol | Cell type | Description                                  |
| ------ | --------- | -------------------------------------------- |
| `S`    | Start     | Initial position of the robot                |
| `G`    | Goal      | Customer location; serving it adds one point |
| `X`    | Obstacle  | Impassable cell                              |
| `T`    | Teleport  | Instantly moves the robot to another cell    |
| `.`    | Empty     | Normal passable cell                         |

---

## Movement Rules

The robot follows these rules:

1. It may only move to the **right** or **down**.
2. Every normal movement consumes one energy unit.
3. Entering a teleport cell consumes one energy unit.
4. The teleport jump itself does not consume additional energy.
5. Obstacles cannot be entered.
6. Teleport destinations must be forward-directed.
7. The robot stops when it has no energy or when continuing does not improve the result.

A teleport destination `(dr, dc)` must satisfy:

```text
dr >= sr
dc >= sc
```

where `(sr, sc)` is the teleport source.

This condition preserves the forward-directed structure of the grid and prevents movement cycles.

---

## Optimization Objective

The project uses two hierarchical objectives.

### Primary objective

Maximize the number of customer cells visited.

### Secondary objective

Among all paths that serve the maximum number of customers, select the path that uses the least energy.

Therefore, a result serving two customers in six steps is preferred over another result serving two customers in eight steps.

---

## Dynamic Programming Model

The main algorithm uses the following three-dimensional state:

```text
dp[row][column][remaining_energy]
```

Each state represents the maximum number of customers that can be served when the robot is located at a specific cell with a specific amount of energy remaining.

Additional tables are maintained for:

```text
steps[row][column][remaining_energy]
```

which stores the minimum number of moves for an optimal solution, and:

```text
next[row][column][remaining_energy]
```

which stores the next state required for path reconstruction.

The complete state is:

```text
(row, column, remaining_energy)
```

Including the energy value in the state is necessary because two paths may reach the same cell with different amounts of remaining energy.

---

## Implemented Algorithms

### Dynamic Programming

The Dynamic Programming solver computes the optimal continuation from every valid state.

It supports:

* Maximum-customer optimization
* Minimum-energy tie-breaking
* Teleport handling
* Optimal path reconstruction

Complexity:

```text
Time:  O(n × m × k)
Space: O(n × m × k)
```

where:

* `n` is the number of grid rows
* `m` is the number of grid columns
* `k` is the initial energy budget

### Breadth-First Search

The BFS solver explores the state space using states of the form:

```text
(row, column, remaining_energy)
```

A state is updated when the algorithm finds:

* A path serving more customers, or
* A path serving the same number of customers with more remaining energy

Complexity:

```text
Time:  O(n × m × k)
Space: O(n × m × k)
```

BFS is also optimal for the defined problem.

### Greedy Solver

The Greedy solver uses a two-dimensional suffix score to estimate which direction contains more future customers.

At every step, it selects the right or downward move with the better heuristic score.

Complexity:

```text
Time:  O(n × m)
Space: O(n × m)
```

The Greedy solver is faster than DP and BFS, but it may return a suboptimal result because it does not fully account for obstacles, energy limitations, and future path constraints.

---

## Algorithm Comparison

| Algorithm           | Optimal | Path reconstruction | Time complexity | Space complexity |
| ------------------- | ------: | ------------------: | --------------: | ---------------: |
| Dynamic Programming |     Yes |                 Yes |        `O(nmk)` |         `O(nmk)` |
| BFS                 |     Yes |                 Yes |        `O(nmk)` |         `O(nmk)` |
| Greedy              |      No |                 Yes |         `O(nm)` |          `O(nm)` |

---

## Suggested Project Structure

```text
smart-delivery-robot/
├── main.cpp
├── grid.h
├── grid.cpp
├── dp.h
├── dp.cpp
├── solver.h
├── solver.cpp
├── tests/
│   ├── sample.txt
│   ├── zero-energy.txt
│   ├── blocked-start.txt
│   ├── greedy-failure.txt
│   └── large.txt
├── docs/
│   └── project-report.pdf
├── .gitignore
└── README.md
```

### Source file responsibilities

| File                     | Responsibility                                                                        |
| ------------------------ | ------------------------------------------------------------------------------------- |
| `grid.h`, `grid.cpp`     | Grid representation, input parsing, cell definitions, teleport lookup, and validation |
| `dp.h`, `dp.cpp`         | Dynamic Programming solver and path reconstruction                                    |
| `solver.h`, `solver.cpp` | BFS solver, Greedy solver, and algorithm comparison                                   |
| `main.cpp`               | Program entry point, command-line arguments, execution timing, and output             |

---

## Requirements

* A compiler supporting C++17
* GCC 7 or newer, Clang 5 or newer, or an equivalent compiler
* A terminal or command prompt

No external libraries are required.

---

## Compilation

Compile the project using `g++`:

```bash
g++ -std=c++17 -O2 -o robot \
    main.cpp grid.cpp dp.cpp solver.cpp
```

On Windows with MinGW:

```bash
g++ -std=c++17 -O2 -o robot.exe main.cpp grid.cpp dp.cpp solver.cpp
```

---

## Usage

Run the default Dynamic Programming solver:

```bash
./robot tests/sample.txt
```

Run the Dynamic Programming solver explicitly:

```bash
./robot --dp tests/sample.txt
```

Run the BFS solver:

```bash
./robot --bfs tests/sample.txt
```

Run the Greedy solver:

```bash
./robot --greedy tests/sample.txt
```

Run and compare all algorithms:

```bash
./robot --all tests/sample.txt
```

Run all algorithms and display execution time:

```bash
./robot --all --time tests/sample.txt
```

Run without printing the grid:

```bash
./robot --all --no-grid tests/sample.txt
```

Run without printing the reconstructed path:

```bash
./robot --all --no-path tests/sample.txt
```

Read the input from standard input:

```bash
./robot --dp
```

---

## Command-Line Options

| Option      | Description                                          |
| ----------- | ---------------------------------------------------- |
| `--dp`      | Run the Dynamic Programming solver                   |
| `--bfs`     | Run the BFS solver                                   |
| `--greedy`  | Run the Greedy solver                                |
| `--all`     | Run all three algorithms and display a comparison    |
| `--time`    | Display algorithm execution time                     |
| `--no-grid` | Do not print the input grid                          |
| `--no-path` | Do not print the reconstructed path                  |
| `[file]`    | Read the input from a file instead of standard input |

The Dynamic Programming solver is used by default when no algorithm flag is provided.

---

## Input Format

The first line contains:

```text
n m k
```

where:

* `n` is the number of rows
* `m` is the number of columns
* `k` is the initial energy budget

The following `n` lines contain the grid.

After the grid, each teleport is defined using:

```text
Teleport: (source_row,source_column) -> (destination_row,destination_column)
```

Coordinates are zero-based.

### Example input

```text
6 6 11
S . . X . G
. X . X . .
. . T . X .
X . . . . .
. X . X . G
. . . . . G
Teleport: (2,2) -> (4,4)
```

---

## Example Output

```text
Max customers served: 2
Energy used: 6
Path: (0,0) -> (0,1) -> (0,2) -> (1,2) -> (2,2) -> T -> (4,4) -> (4,5) -> (5,5)
```

In this example, the robot:

1. Starts at `(0,0)`.
2. Moves toward the teleport located at `(2,2)`.
3. Teleports to `(4,4)`.
4. Serves the customers at `(4,5)` and `(5,5)`.
5. Uses six units of energy.

---

## Input Validation

The input parser validates the following conditions:

* Exactly one start cell must exist.
* Every teleport source must correspond to a `T` cell.
* Teleport destinations must be inside the grid.
* A teleport destination cannot be an obstacle.
* Teleports must be forward-directed.
* Grid dimensions and energy values must be valid.

Invalid input causes the program to terminate with a descriptive error message.

---

## Handled Edge Cases

The implementation handles several special cases:

* Zero initial energy
* Start position surrounded by obstacles
* No reachable customers
* Multiple paths serving the same number of customers
* Chained teleports
* Invalid teleport destinations
* Teleport destinations containing obstacles
* Extra unused energy
* Multiple equally optimal paths

When multiple paths serve the same number of customers, the solution using fewer moves is selected.

---

## Testing

Run the sample test:

```bash
./robot --all tests/sample.txt
```

Test zero energy:

```bash
./robot --dp tests/zero-energy.txt
```

Test an isolated starting position:

```bash
./robot --dp tests/blocked-start.txt
```

Compare the optimal and Greedy algorithms on an adversarial case:

```bash
./robot --all tests/greedy-failure.txt
```

Measure runtime on a larger input:

```bash
./robot --all --time --no-path tests/large.txt
```

---

## Key Results

For the sample `6 × 6` grid with an energy budget of `11`:

| Algorithm           | Customers served | Energy used |        Optimal |
| ------------------- | ---------------: | ----------: | -------------: |
| Dynamic Programming |                2 |           6 |            Yes |
| BFS                 |                2 |           6 |            Yes |
| Greedy              |                2 |           6 | Not guaranteed |

Although the Greedy solver finds the same result on the sample input, this agreement is input-dependent and does not establish optimality.

---

## Possible Extensions

Potential future improvements include:

* Four-directional movement
* Variable movement costs
* Variable teleport costs
* Multiple robots
* Shared robot energy
* Dynamic customer locations
* Time-dependent obstacles
* Customer priority levels
* Graphical grid visualization
* Random test-case generation
* Memory-optimized Dynamic Programming
* Dijkstra or A* search
* Goal-state bitmasking
* Benchmark generation and visualization

---

## Academic Context

This project was developed as part of the **Algorithm Design and Analysis** course at the Faculty of Mathematical Sciences, Ferdowsi University of Mashhad.

**Instructor:** Dr. Reza Ghanbari

**Team members:**

* Fatemeh Abshang
* Parsa Daroudi

**Semester:** Spring 1404

The project demonstrates the application of Dynamic Programming, state-space search, correctness proofs, path reconstruction, complexity analysis, and empirical algorithm comparison to a practical optimization problem.

---

## Authors

### Fatemeh Abshang

Algorithm design, implementation, testing, analysis, and documentation.

### Parsa Daroudi

Algorithm design, implementation, testing, analysis, and documentation.

---

## Repository Purpose

This repository is published for educational, academic, and portfolio purposes.

When using or referencing this project, please provide appropriate attribution to the original authors.
