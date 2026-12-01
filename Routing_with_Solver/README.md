# Routing with Solver

This project implements a grid-based detailed router for two-pin nets in C++17. It generates a weighted MaxSAT formulation, runs Open-WBO, and converts the solver output into routing paths across multiple layers. Python tools run test cases and visualize the paths.

The routing formulation follows the detailed-routing method in [MCell: Multi-Row Cell Layout Synthesis with Resource Constrained MAX-SAT Based Detailed Routing](https://ieeexplore.ieee.org/document/9256556), particularly Sections 3.2.1, 3.2.2.1, and 3.2.2.2. A local copy of the paper is available in [docs/MCell.pdf](docs/MCell.pdf).

The project specification is available as a [PDF](spec.pdf) and on [HackMD](https://hackmd.io/@kpXY7wd4S22745J0JNeO_A/HJm0ijVkzg).

## Requirements

The project runs on Linux and requires GNU Make, CMake, a C++17-compatible `g++`, GNU coreutils, Python 3, and the Python packages `numpy` and `matplotlib`. The bundled Open-WBO executable requires an x86-64 system, GMP with its C++ bindings, and zlib.

## Project Structure

```text
Routing_with_Solver/
├── Makefile
├── CMakeLists.txt
├── README.md
├── spec.pdf         # Project specification
├── src/             # Router implementation and C++ headers
├── tools/
│   ├── run_case.py  # Test execution and solver working directories
│   └── plotter.py   # Routing visualization
├── docs/            # MCell paper, file formats, and Open-WBO options
├── tescases/        # Input test cases (.txt)
├── results/         # Routing outputs (.out), logs, and solver files
├── images/          # Routing diagrams (.png)
├── external/        # Open-WBO executable and launcher
├── bin/             # Lab3 executable
└── build/           # CMake build files, objects, and static library
```

## Build

Run the following commands from the repository root. The router executable is generated at `bin/Lab3`, and intermediate build files are stored in `build/`.

```bash
cd Routing_with_Solver
make
```

## Test Cases and Results

All commands below run from `Routing_with_Solver/`. Each Make target uses the input filename without its `.txt` extension as `<name>`. Inputs are read from `tescases/<name>.txt`, routing outputs are written to `results/<name>.out`, and diagrams are saved to `images/<name>.png`. Adding another `.txt` file to `tescases/` makes it available through the same targets.

Use `test_<name>` to compile and run a case:

```bash
make test_case1
```

The run prints routing statistics and saves a copy of the console output to `results/<name>.log`. Solver files, including `clause.sat`, `sat_result.txt`, `clause.edge`, and `clause.var`, are stored in `results/<name>/`. The router uses Open-WBO algorithm 1 and retries with different grid constraints when a formulation is unsatisfiable. Its default time budget is 580 seconds, configured in `src/configuration.hpp`; the remaining budget is passed to Open-WBO as its CPU time limit.

Use `make show_<name>` to save the routing diagram to `images/<name>.png` and display it. For example, the following command produces `images/case1.png`:

```bash
make show_case1
```

The input and output formats are described in [spec.pdf](spec.pdf). Additional formulation notes are in [docs/formats.md](docs/formats.md), and solver options are listed in [docs/OpenWBO.md](docs/OpenWBO.md).

## Clean

Remove the router executable and intermediate build files with:

```bash
make clean
```
