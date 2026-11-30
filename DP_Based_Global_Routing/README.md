# DP Based Global Routing

This project implements a global router for ISPD 2008 benchmarks. It uses FLUTE to construct routing trees, applies dynamic programming and maze routing to improve paths, and performs layer assignment to produce a three-dimensional routing solution. The router aims to reduce total overflow, maximum overflow, and wire length.

The routing approach takes inspiration from Yen-Jung Chang, Yu-Ting Lee, and Ting-Chi Wang's [NTHU-Route 2.0: A Fast and Stable Global Router](https://ieeexplore.ieee.org/stamp/stamp.jsp?tp=&arnumber=4681595), presented at ICCAD 2008, pp. 338–343. The paper uses a history-based cost function and congestion-driven rip-up and reroute to improve routing quality and runtime.

The project specification is available as a [PDF](spec.pdf) and on [HackMD](https://hackmd.io/@kpXY7wd4S22745J0JNeO_A/BJZlOGmsWx).

## Requirements

The project runs on Linux and requires GNU Make, CMake, a C++20-compatible `g++` with OpenMP support, Tcl for generating the FLUTE lookup tables, Python 3, and the Python packages `numpy` and `matplotlib`. The optional GUI and benchmark generator use `PyQt5`.

## Project Structure

```text
DP_Based_Global_Routing/
├── Makefile
├── CMakeLists.txt
├── README.md
├── spec.pdf         # Project specification
├── src/             # Router, parser, and layer assignment
│   └── flute3/      # FLUTE library and lookup data
├── tools/
│   ├── plotter.py   # Routing congestion diagrams
│   ├── verifier.py  # Route evaluation
│   ├── gui.py       # Interactive viewer
│   └── generator.py # Benchmark editor
├── tescases/        # Input benchmarks (.gr)
├── results/         # Routing solutions (.out)
├── images/          # Congestion diagrams (.png)
├── bin/             # router executable
└── build/           # CMake build files and compiled objects
```

## Build

Run the following commands from the repository root. The executable is generated at `bin/router`, and intermediate build files are stored in `build/`.

```bash
cd DP_Based_Global_Routing
make
```

## Test Cases and Results

All commands below run from `DP_Based_Global_Routing/`. Each Make target uses the input filename without its `.gr` extension as `<name>`. Inputs are read from `tescases/<name>.gr`, routing solutions are written to `results/<name>.out`, and diagrams are saved to `images/<name>.png`. Adding another `.gr` file to `tescases/` makes it available through the same targets.

Use `test_<name>` to compile and run a benchmark:

```bash
make test_adaptec1
```

Multiple benchmarks can be run in sequence:

```bash
make test_adaptec1 test_adaptec2
```

The executable also accepts input and output paths directly:

```bash
./bin/router tescases/adaptec1.gr results/adaptec1.out
```

After routing, use `verify_<name>` to run `tools/verifier.py`. It checks the routing solution and reports total overflow (TOF), maximum overflow (MOF), and wire length (WL).

```bash
make verify_adaptec1
```

Use `make show_<name>` to save the congestion diagram to `images/<name>.png` and display it. The image includes each routing layer and a combined view of maximum edge utilization across layers. For example, the following command produces `images/adaptec1.png`:

```bash
make show_adaptec1
```

For a small example, run the same workflow with `generated_sample`:

```bash
make test_generated_sample
make verify_generated_sample
make show_generated_sample
```

## Clean

Remove the executable and intermediate build files with:

```bash
make clean
```
