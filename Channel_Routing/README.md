# Channel Routing

This project implements a two-layer greedy channel router in C++17. It connects pins belonging to the same net while considering track count, wire length, vias, spill-over, and coupling. The router searches for routing parameters and saves the best completed solution. Python tools provide result statistics and routing diagrams.

The routing method is based on Ronald L. Rivest and Charles M. Fiduccia's [A "Greedy" Channel Router](https://ieeexplore.ieee.org/document/1585533), presented at the 19th Design Automation Conference in 1982. It routes the channel column by column, using vertical jogs to connect pins, merge tracks belonging to the same net, and move nets toward future pins. This implementation adds parameter search and evaluates solutions using the project's routing cost.

The project specification is available as a [PDF](spec.pdf) and on [HackMD](https://hackmd.io/@kpXY7wd4S22745J0JNeO_A/H11UV41F-g).

## Requirements

The project runs on Linux and requires GNU Make, a C++17-compatible `g++`, Python 3, and the Python packages `numpy` and `matplotlib`.

## Project Structure

```text
Channel_Routing/
├── Makefile
├── README.md
├── spec.pdf         # Project specification
├── src/             # C++ router source code
├── tools/
│   ├── plotter.py   # Routing visualization
│   └── verifier.py  # Result statistics
├── tescases/        # Input test cases
├── results/         # Routing output files
├── images/          # Routing diagrams
├── bin/             # Lab1 executable
└── obj/             # Object and dependency files
```

## Build

Run the following commands from the repository root. The executable is generated at `bin/Lab1`, and intermediate build files are stored in `obj/`.

```bash
cd Channel_Routing
make -j2
```

## Test Cases and Results

All commands below run from `Channel_Routing/`. Each Make target uses the input filename without its `.txt` extension as `<name>`. Inputs are read from `tescases/<name>.txt`, routing solutions are written to `results/<name>.txt`, and diagrams are saved to `images/<name>.png`. The included cases are `testcase1` and `testcase2`; adding another `.txt` file to `tescases/` makes it available through the same targets.

Use `test_<name>` to run a case with the default time budget of 295 seconds:

```bash
make test_testcase1
```

Use `test_30s_<name>` for a 30-second run. This target passes `--time 30` to the router, which saves the best completed solution found within the budget.

```bash
make test_30s_testcase1
```

A custom time budget can be supplied directly to the executable:

```bash
./bin/Lab1 tescases/testcase1.txt results/testcase1.txt --time 10
```

The router prints track count, via count, spill-over, coupling ratio, wire length, and total cost. After routing, use `verify_<name>` to run `tools/verifier.py` and report its wire length, via count, spill-over, channel width, and cost statistics:

```bash
make verify_testcase1
```

Use `make show_<name>` to save the routing diagram to `images/<name>.png` and display it. For example, the following command produces `images/testcase1.png`:

```bash
make show_testcase1
```

## Clean

Remove the executable and intermediate build files with:

```bash
make clean
```
