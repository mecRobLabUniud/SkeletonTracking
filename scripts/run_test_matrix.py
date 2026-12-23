#!/usr/bin/env python3

"""
░█▀▄░█░█░█▄░█░░░░░▀█▀░█▀▀░█▀▀░▀█▀░░░█▄█░█▀█░▀█▀░█▀▄░▀█▀░─┐
░█▀▄░█░█░█░▀█░───░░█░░█▀▀░▀▀█░░█░░░░░█░█░█▀█░░█░░█▀▄░░█░░─┘
░▀░▀░▀▀▀░▀░░▀░───░░▀░░▀▀▀░▀▀▀░░▀░░░░░▀░▀░▀░▀░░▀░░▀░▀░░▀░░─┘

run_test_matrix.py - Run every (core, test, trajectory) combination through
./run.sh --stream --robot --traj T --core CORE --gui --test N, save only the
four task metrics (T-TIME, R-IDLE, C-ACT-WS, R-STOPS) and split the outputs in
one results folder per metric.

Each metric folder contains one CSV per test/trajectory combination (with one
row per core), an aggregate summary.csv, a LaTeX table and a 3D surface plot
whose cells/list the value of that metric for every core:

    results/T-TIME/
        summary.csv
        csv/test<test>_traj<traj>.csv
        results_table.tex
        results_3d.png
    results/R-IDLE/
        ...
    results/C-ACT-WS/
        ...
    results/R-STOPS/
        ...
    results/logs/test<test>_traj<traj>_<core>.log

Usage:
    python3 scripts/run_test_matrix.py
    python3 scripts/run_test_matrix.py --core SSM SSMPFL --tests 1 2 --trajs 1 2
    python3 scripts/run_test_matrix.py --latex-only
"""

import argparse
import csv
import math
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path


# ── Parameters ───────────────────────────────────────────────────────────────
ROOT = Path(__file__).resolve().parent.parent
DEFAULT_OUTPUT = ROOT / "results"
VALID_CORES = ("SSM", "SSMPFL", "SSMPFLescape")
METRICS = (
    # "T-TIME (s)",
    "R-IDLE (%)",
    "C-ACT (%)",
    # "C-ACT-WS (%)",
    # "R-STOPS (count)",
)
# Folder names used below results/ for each metric.
METRIC_FOLDERS = {
    # "T-TIME (s)": "T-TIME",
    "R-IDLE (%)": "R-IDLE",
    "C-ACT (%)": "C-ACT",
    # "C-ACT-WS (%)": "C-ACT-WS",
    # "R-STOPS (count)": "R-STOPS",
}
CORE_COLORS = {
    "SSM": "#1f77b4",
    "SSMPFL": "#d62728",
    "SSMPFLescape": "#2ca02c",
}
SURFACE_FIGURE = "results_3d.png"
POLL_INTERVAL_S = 0.2
STOP_GRACE_S = 5.0


# ─────────────────────────────────────────────────────────────────────────────
# Discover the available test recordings and trajectories
# ─────────────────────────────────────────────────────────────────────────────
def discover_tests(root):
    """Return sorted test numbers with recorded skeleton data."""
    base = root / "data" / "skeleton_data"
    tests = []
    if base.is_dir():
        for path in base.iterdir():
            match = re.fullmatch(r"test(\d+)", path.name)
            if match and path.is_dir() and any(path.glob("skeleton_*.txt")):
                tests.append(int(match.group(1)))
    return sorted(tests)


def discover_trajs(root):
    """Return sorted trajectory numbers with a loadable trajectory set."""
    base = root / "data" / "trajectories"
    trajs = []
    if base.is_dir():
        for path in base.iterdir():
            match = re.fullmatch(r"test(\d+)", path.name)
            if not match or not path.is_dir():
                continue
            has_times = (path / "t_ref.csv").is_file()
            has_points = (path / "p_ref.csv").is_file() or (path / "q_ref.csv").is_file()
            if has_times and has_points:
                trajs.append(int(match.group(1)))
    return sorted(trajs)


# ─────────────────────────────────────────────────────────────────────────────
# CSV helpers
# ─────────────────────────────────────────────────────────────────────────────
def metric_fields(metric):
    return ["test", "traj", "core", metric]


def write_csv(path, rows, metric):
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = metric_fields(metric)
    with open(path, "w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({field: row.get(field, "") for field in fields})


def load_metric_summary(path, metric):
    rows = {}
    if not path.exists():
        return rows
    with open(path, newline="") as file:
        for row in csv.DictReader(file):
            try:
                key = (int(row["test"]), int(row["traj"]), row["core"])
            except (KeyError, TypeError, ValueError):
                continue
            rows[key] = row
    return rows


def load_results(out_dir):
    """Merge the per-metric summaries back into one row per (test, traj, core)."""
    rows = {}
    for metric in METRICS:
        path = out_dir / METRIC_FOLDERS[metric] / "summary.csv"
        for key, metric_row in load_metric_summary(path, metric).items():
            row = rows.setdefault(
                key,
                {"test": str(key[0]), "traj": str(key[1]), "core": key[2]},
            )
            row[metric] = metric_row.get(metric, "")
    return rows


def row_has_results(row):
    """True when the four result metrics are present (NaN values included)."""
    if not row:
        return False
    for metric in METRICS:
        raw = str(row.get(metric, "")).strip()
        if raw == "":
            return False
        try:
            float(raw)
        except ValueError:
            return False
    return True


# ─────────────────────────────────────────────────────────────────────────────
# Process-group inspection and cleanup
# ─────────────────────────────────────────────────────────────────────────────
def _group_processes(pgid):
    """Return live (non-zombie) PIDs belonging to process group *pgid*."""
    pids = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            if os.getpgid(pid) != pgid:
                continue
        except OSError:
            continue
        try:
            with open("/proc/{}/stat".format(pid), "r") as file:
                stat = file.read()
            after = stat.rfind(")")
            state = stat[after + 2:after + 3]
            if state in ("Z", "X"):
                continue
        except OSError:
            continue
        pids.append(pid)
    return pids


def _read_cmdline(pid):
    try:
        with open("/proc/{}/cmdline".format(pid), "rb") as file:
            raw = file.read()
    except OSError:
        return []
    return [part.decode("utf-8", "replace") for part in raw.split(b"\0") if part]


def _core_is_running(pgid, core):
    """True while a build/main_<core> process is alive in the run's group."""
    binary = "main_{}".format(core)
    for pid in _group_processes(pgid):
        argv = _read_cmdline(pid)
        if not argv:
            continue
        if Path(argv[0]).name == binary:
            return True
    return False


def _stop_process_group(proc):
    """Terminate the whole session created for run.sh and wait for it."""
    pgid = proc.pid
    try:
        os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError:
        pass

    deadline = time.monotonic() + STOP_GRACE_S
    while time.monotonic() < deadline:
        proc.poll()
        if proc.returncode is not None and not _group_processes(pgid):
            break
        time.sleep(0.1)

    if _group_processes(pgid):
        try:
            os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        time.sleep(0.1)

    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        try:
            proc.kill()
        except OSError:
            pass
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass

    # The next run.sh cleans these too, but removing them now keeps the
    # simulator ready while the batch is running.
    for path in Path("/dev/shm").glob("shared_image*"):
        try:
            path.unlink()
        except OSError:
            pass


# ─────────────────────────────────────────────────────────────────────────────
# Metrics parsing
# ─────────────────────────────────────────────────────────────────────────────
def parse_metrics(path):
    values = {}
    with open(path, "r") as file:
        for line in file:
            if ":" not in line:
                continue
            key, raw = line.split(":", 1)
            key = key.strip()
            if key not in METRICS:
                continue
            try:
                number = float(raw.strip())
            except ValueError:
                continue
            if math.isnan(number):
                values[key] = "nan"
            elif key == "R-STOPS (count)":
                values[key] = str(int(round(number)))
            else:
                values[key] = "{:.4f}".format(number)
    return values


# ─────────────────────────────────────────────────────────────────────────────
# Run one (core, test, trajectory) combination
# ─────────────────────────────────────────────────────────────────────────────
def run_combination(root, out_dir, test, traj, core, timeout):
    command = [
        "./run.sh",
        "--stream",
        "--robot",
        "--traj", str(traj),
        "--core", core,
        "--gui",
        "--test", str(test),
    ]

    log_path = out_dir / "logs" / "test{}_traj{}_{}.log".format(test, traj, core)
    log_path.parent.mkdir(parents=True, exist_ok=True)

    metrics_path = root / "logs" / core / "metrics.txt"
    metrics_before = None
    if metrics_path.exists():
        stat = metrics_path.stat()
        metrics_before = (stat.st_mtime_ns, stat.st_size)

    env = os.environ.copy()
    # Keep the exact ./run.sh command (including --gui) while avoiding one
    # browser tab per combination during an automated batch.
    env.setdefault("BROWSER", "true")
    env["PYTHONUNBUFFERED"] = "1"

    started = time.monotonic()
    seen_core = False
    timed_out = False

    with open(log_path, "wb") as log_file:
        proc = subprocess.Popen(
            command,
            cwd=str(root),
            stdout=log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            env=env,
        )
        try:
            while True:
                if proc.poll() is not None:
                    break

                if _core_is_running(proc.pid, core):
                    seen_core = True
                elif seen_core:
                    # main_<core> wrote metrics.txt and exited; run.sh stays
                    # alive only because web_interface.py serves the GUI.
                    break

                if time.monotonic() - started > timeout:
                    timed_out = True
                    break
                time.sleep(POLL_INTERVAL_S)
        finally:
            _stop_process_group(proc)

    elapsed = time.monotonic() - started

    metrics_fresh = False
    if metrics_path.exists():
        stat = metrics_path.stat()
        current = (stat.st_mtime_ns, stat.st_size)
        metrics_fresh = (metrics_before is None) or (current != metrics_before)

    values = {}
    if timed_out:
        status = "timeout"
    elif seen_core and metrics_fresh:
        values = parse_metrics(metrics_path)
        status = "ok" if len(values) == len(METRICS) else "error (incomplete metrics)"
    elif seen_core:
        status = "error (no fresh metrics)"
    elif proc.returncode not in (0, None):
        status = "error (run.sh exit {})".format(proc.returncode)
    else:
        status = "error (core did not start)"

    row = {
        "test": str(test),
        "traj": str(traj),
        "core": core,
    }
    for metric in METRICS:
        row[metric] = values.get(metric, "")
    # Diagnostic fields used only by the console output (not written to CSV).
    row["_status"] = status
    row["_elapsed_s"] = "{:.2f}".format(elapsed)
    return row


# ─────────────────────────────────────────────────────────────────────────────
# LaTeX table generation
# ─────────────────────────────────────────────────────────────────────────────
def _latex_escape(text):
    mapping = {
        "\\": r"\textbackslash{}",
        "&": r"\&",
        "%": r"\%",
        "$": r"\$",
        "#": r"\#",
        "_": r"\_",
        "{": r"\{",
        "}": r"\}",
        "~": r"\textasciitilde{}",
        "^": r"\textasciicircum{}",
    }
    return "".join(mapping.get(char, char) for char in str(text))


def _format_number(raw, fmt):
    if raw is None or str(raw).strip() == "":
        return "--"
    try:
        number = float(raw)
    except (TypeError, ValueError):
        return _latex_escape(raw)
    if math.isnan(number):
        return "--"
    if fmt == "d":
        return str(int(round(number)))
    return format(number, fmt)


def _metric_format(metric):
    return "d" if metric == "R-STOPS (count)" else ".1f"


def write_latex_table(path, rows, tests, trajs, cores, metric):
    path.parent.mkdir(parents=True, exist_ok=True)
    folder = METRIC_FOLDERS[metric]
    fmt = _metric_format(metric)

    lines = [
        "% Auto-generated by scripts/run_test_matrix.py from results/{}/summary.csv".format(folder),
        "% Each cell lists {} for every core ({}).".format(metric, ", ".join(cores)),
        r"\begin{table}[htbp]",
        r"\centering",
        r"\caption{" + _latex_escape(metric) +
        r" across recorded tests (rows) and trajectories (columns). "
        r"Each cell lists the value for every core (" + _latex_escape(", ".join(cores)) +
        r"). ``--'' marks missing values.}",
        r"\label{tab:results_" + _latex_escape(folder) + "}",
        r"\scriptsize",
        r"\setlength{\tabcolsep}{3pt}",
        r"\renewcommand{\arraystretch}{1.15}",
        r"\begin{tabular}{c|" + "c" * len(trajs) + "}",
        r"\hline",
        " & ".join([r"\textbf{Test}"] + [r"\textbf{Traj " + str(traj) + "}" for traj in trajs]) + r" \\",
        r"\hline",
    ]

    for test in tests:
        cells = [r"\textbf{" + str(test) + "}"]
        for traj in trajs:
            core_lines = []
            has_value = False
            for core in cores:
                row = rows.get((int(test), int(traj), core))
                value = _format_number((row or {}).get(metric, ""), fmt)
                if value != "--":
                    has_value = True
                core_lines.append("{} {}".format(core, value))
            if not has_value:
                cells.append("--")
            else:
                cells.append(r"\shortstack{" + r"\\".join(core_lines) + "}")
        lines.append(" & ".join(cells) + r" \\")
        lines.append(r"\hline")

    lines.append(r"\end{tabular}")
    lines.append(r"\end{table}")
    lines.append("")

    with open(path, "w") as file:
        file.write("\n".join(lines))


# ─────────────────────────────────────────────────────────────────────────────
# 3D surface mesh plot generation
# ─────────────────────────────────────────────────────────────────────────────
def _metric_value(row, metric):
    if not row:
        return math.nan
    raw = str(row.get(metric, "")).strip()
    if raw == "":
        return math.nan
    try:
        number = float(raw)
    except ValueError:
        return math.nan
    return number if math.isfinite(number) else math.nan


def write_surface_plot(path, rows, tests, trajs, cores, metric):
    """Show a 3D surface-mesh plot with one surface per core, then save it."""
    import matplotlib
    # Keep the default interactive backend when a display is available so the
    # figure can be shown; only force the headless Agg backend without a GUI.
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    import numpy as np

    path.parent.mkdir(parents=True, exist_ok=True)
    n_tests = len(tests)
    n_trajs = len(trajs)

    x_idx = np.arange(n_trajs)
    y_idx = np.arange(n_tests)
    X, Y = np.meshgrid(x_idx, y_idx)

    fig = plt.figure(
        figsize=(
            max(8.0, 1.15 * n_trajs + 4.0),
            max(6.0, 0.55 * n_tests + 3.5),
        )
    )
    ax = fig.add_subplot(111, projection="3d")

    legend_handles = []
    for core in cores:
        color = CORE_COLORS.get(core, "#1f77b4")
        Z = np.full((n_tests, n_trajs), np.nan, dtype=float)
        for i, test in enumerate(tests):
            for j, traj in enumerate(trajs):
                row = rows.get((int(test), int(traj), core))
                Z[i, j] = _metric_value(row, metric)

        if not np.isfinite(Z).any():
            legend_handles.append(Patch(
                facecolor=color, edgecolor="black", alpha=1.0,
                label="{} (no data)".format(core)))
            continue

        ax.plot_surface(
            X,
            Y,
            np.ma.masked_invalid(Z),
            color=color,
            alpha=1.0,
            edgecolor="black",
            linewidth=0.3,
            antialiased=True,
            shade=True,
        )
        legend_handles.append(Patch(
            facecolor=color, edgecolor="black", alpha=0.72, label=core))

    ax.set_xticks(x_idx)
    ax.set_xticklabels([str(traj) for traj in trajs])
    ax.set_yticks(y_idx)
    ax.set_yticklabels([str(test) for test in tests])
    ax.set_xlabel("Trajectory")
    ax.set_ylabel("Test")
    ax.set_zlabel(metric)
    ax.set_title("{} - core comparison".format(metric))
    ax.view_init(elev=25, azim=-55)
    if legend_handles:
        ax.legend(handles=legend_handles, loc="upper left", bbox_to_anchor=(1.02, 1.0))

    # Show the figure before saving it. On an interactive backend plt.show()
    # blocks until the window is closed; on Agg (headless) it is skipped.
    non_interactive = {
        "agg", "cairo", "pdf", "pgf", "ps", "svg", "template",
    }
    if matplotlib.get_backend().lower() not in non_interactive:
        plt.show()

    fig.savefig(str(path), dpi=150, bbox_inches="tight")
    plt.close(fig)


# ─────────────────────────────────────────────────────────────────────────────
# Save the per-metric CSV files, LaTeX tables and 3D figures
# ─────────────────────────────────────────────────────────────────────────────
def write_metric_outputs(out_dir, rows, tests, trajs, cores, combo=None):
    print(trajs)
    ordered = [rows[key] for key in sorted(rows)]
    for metric in METRICS:
        metric_dir = out_dir / METRIC_FOLDERS[metric]
        write_csv(metric_dir / "summary.csv", ordered, metric)
        write_latex_table(
            metric_dir / "results_table.tex", rows, tests, trajs, cores, metric)
        write_surface_plot(
            metric_dir / SURFACE_FIGURE, rows, tests, trajs, cores, metric)


# ─────────────────────────────────────────────────────────────────────────────
# CLI
# ─────────────────────────────────────────────────────────────────────────────
def parse_int_list(values):
    items = []
    for value in values:
        for part in str(value).split(","):
            part = part.strip()
            if part:
                items.append(int(part))
    # Preserve the caller's order while dropping duplicates.
    return list(dict.fromkeys(items))


def main():
    parser = argparse.ArgumentParser(
        description="Run every core x test x trajectory combination through "
                    "./run.sh with the robot simulation, save the four task "
                    "metrics split by metric folder and generate one LaTeX "
                    "table and one 3D surface-mesh figure per metric.")
    parser.add_argument(
        "--tests", nargs="+", default=None,
        help="Test numbers to replay (default: auto-detect data/skeleton_data/test*)")
    parser.add_argument(
        "--trajs", nargs="+", default=None,
        help="Trajectory numbers to execute (default: auto-detect data/trajectories/test*)")
    parser.add_argument(
        "--core", "--cores", dest="cores", nargs="+", choices=VALID_CORES,
        default=list(VALID_CORES),
        help="Robot control core(s) passed to run.sh (default: all: {})".format(
            ", ".join(VALID_CORES)))
    parser.add_argument(
        "--timeout", type=float, default=600.0,
        help="Maximum seconds per combination before it is stopped (default: 600)")
    parser.add_argument(
        "--output-dir", type=Path, default=DEFAULT_OUTPUT,
        help="Directory for the per-metric CSV, log, LaTeX and plot outputs "
             "(default: results/)")
    parser.add_argument(
        "--skip-existing", action="store_true",
        help="Skip combinations whose summary row already has all four metrics")
    parser.add_argument(
        "--latex-only", action="store_true",
        help="Regenerate the per-metric results_table.tex files and 3D "
             "surface figures from summary.csv")
    args = parser.parse_args()

    out_dir = args.output_dir
    cores = list(dict.fromkeys(args.cores))

    tests = parse_int_list(args.tests) if args.tests else discover_tests(ROOT)
    trajs = parse_int_list(args.trajs) if args.trajs else discover_trajs(ROOT)

    if args.latex_only:
        rows = load_results(out_dir)
        rows = {key: row for key, row in rows.items() if key[2] in cores}
        if not rows:
            parser.error("No existing results found in {}".format(out_dir))
        # tests = sorted({key[0] for key in rows})
        # trajs = sorted({key[1] for key in rows})
        for metric in METRICS:
            metric_dir = out_dir / METRIC_FOLDERS[metric]
            table_path = metric_dir / "results_table.tex"
            figure_path = metric_dir / SURFACE_FIGURE
            write_latex_table(table_path, rows, tests, trajs, cores, metric)
            write_surface_plot(figure_path, rows, tests, trajs, cores, metric)
            print("LaTeX table written to {}".format(table_path))
            print("3D figure written to {}".format(figure_path))
        return 0

    
    if not tests:
        parser.error("No tests found/selected (looked in data/skeleton_data/test*)")
    if not trajs:
        parser.error("No trajectories found/selected (looked in data/trajectories/test*)")

    rows = load_results(out_dir)
    total = len(cores) * len(tests) * len(trajs)
    print("Cores: {} | tests: {} | trajectories: {} | combinations: {}".format(
        cores, tests, trajs, total))

    index = 0
    try:
        for core in cores:
            print("\n=== Core {} ===".format(core), flush=True)
            for test in tests:
                for traj in trajs:
                    index += 1
                    key = (int(test), int(traj), core)
                    if args.skip_existing and row_has_results(rows.get(key)):
                        print("[{}/{}] skip {} test {} traj {} (already done)".format(
                            index, total, core, test, traj), flush=True)
                        continue

                    print("[{}/{}] {} test {} traj {} ...".format(
                        index, total, core, test, traj), flush=True)
                    row = run_combination(
                        ROOT, out_dir, test, traj, core, args.timeout)
                    rows[key] = row

                    write_metric_outputs(
                        out_dir, rows, tests, trajs, cores,
                        combo=(int(test), int(traj)))

                    status = row.get("_status", "")
                    if status == "ok":
                        print("    ok in {}s | T={} s, I={}%, C={}%, S={}".format(
                            row.get("_elapsed_s", "?"),
                            row[METRICS[0]], row[METRICS[1]],
                            row[METRICS[2]], row[METRICS[3]]), flush=True)
                    else:
                        print("    {} in {}s".format(
                            status, row.get("_elapsed_s", "?")), flush=True)
    except KeyboardInterrupt:
        print("\nInterrupted: keeping completed results in {}".format(out_dir),
              flush=True)
        if rows:
            write_metric_outputs(out_dir, rows, tests, trajs, cores)
        return 130

    print("\nAll combinations done.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
