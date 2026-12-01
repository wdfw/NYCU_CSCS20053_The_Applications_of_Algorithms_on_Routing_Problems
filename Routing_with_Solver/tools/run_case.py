#!/usr/bin/env python3
"""Run Lab3 with a separate solver working directory for each output file."""
import argparse
import os
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parent.parent


def prepare_run(input_path, output_path, executable=None):
    input_path = Path(input_path).resolve()
    output_path = Path(output_path).resolve()
    executable = Path(executable or ROOT / "bin/Lab3").resolve()
    workdir = output_path.with_suffix("")
    workdir.mkdir(parents=True, exist_ok=True)
    solver_link = workdir / "open-wbo"
    if solver_link.is_symlink() and solver_link.resolve() != ROOT / "external/open-wbo":
        solver_link.unlink()
    if not solver_link.exists():
        solver_link.symlink_to(ROOT / "external/open-wbo")
    env = os.environ.copy()
    env["MCELL_SOLVER"] = str(ROOT / "external/open-wbo")
    return [str(executable), str(input_path), str(output_path)], workdir, env


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    command, workdir, env = prepare_run(args.input, args.output)
    log_path = args.output.resolve().with_suffix(".log")
    with log_path.open("w", buffering=1) as log:
        process = subprocess.Popen(["stdbuf", "-oL", "-eL", *command], cwd=workdir, env=env,
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True)
        for line in process.stdout:
            print(line, end="", flush=True)
            log.write(line)
        return process.wait()


if __name__ == "__main__":
    raise SystemExit(main())
