#!/usr/bin/env python3

"""
░█▀▄░█░█░█▄░█░░░░░▀█▀░█▀▀░█▀▀░▀█▀░░░█▄█░█▀█░▀█▀░█▀▄░▀█▀░─┐
░█▀▄░█░█░█░▀█░───░░█░░█▀▀░▀▀█░░█░░░░░█░█░█▀█░░█░░█▀▄░░█░░─┘
░▀░▀░▀▀▀░▀░░▀░───░░▀░░▀▀▀░▀▀▀░░▀░░░░░▀░▀░▀░▀░░▀░░▀░▀░░▀░░─┘

run_test_matrix.py - Run every (core, test, trajectory) combination through
./run.sh --stream --robot --traj T --core CORE --gui --test N, save only the
four task metrics (T-TIME, R-IDLE, C-ACT-WS, R-STOPS) in one CSV per pair plus
an aggregate summary.csv, and generate a LaTeX matrix table for every core.

Results are split by robot core under:

    results/<core>/csv/test<test>_traj<traj>.csv   one summary row per combination
    results/<core>/summary.csv                     all combinations of that core
    results/<core>/logs/test<test>_traj<traj>.log  combined stdout/stderr
    results/<core>/results_table.tex               LaTeX cross-table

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
    "T-TIME (s)",
    "R-IDLE (%)",
    "C-ACT (%)",
    "C-ACT-WS (%)",
    "R-STOPS (count)",
)
CSV_FIELDS = (
    "test",
    "traj",
    "core",
    "T-TIME (s)",
    "R-IDLE (%)",
    "C-ACT (%)",
    "C-ACT-WS (%)",
    "R-STOPS (count)",
)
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
    base = root / "src" / "trajectories"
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
def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for row in rows:
            writer.writerow({field: row.get(field, "") for field in CSV_FIELDS})


def load_summary(path):
    rows = {}
    if not path.exists():
        return rows
    with open(path, newline="") as file:
        for row in csv.DictReader(file):
            try:
                key = (int(row["test"]), int(row["traj"]))
            except (KeyError, TypeError, ValueError):
                continue
            rows[key] = row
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
# Run one (test, trajectory) combination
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

    log_path = out_dir / "logs" / "test{}_traj{}.log".format(test, traj)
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


def write_latex_table(path, rows, tests, trajs, core):
    path.parent.mkdir(parents=True, exist_ok=True)

    lines = [
        "% Auto-generated by scripts/run_test_matrix.py from results/{}/summary.csv".format(core),
        "% Each cell: T = T-TIME [s], I = R-IDLE [\\%], C = C-ACT-WS [\\%], S = R-STOPS [count]",
        r"\begin{table}[htbp]",
        r"\centering",
        r"\caption{Task results for core \texttt{" + _latex_escape(core) + r"} across recorded tests (rows) and trajectories (columns). "
        r"Each cell reports T: T-TIME [s], I: R-IDLE [\%], C: C-ACT-WS [\%], S: R-STOPS (count). "
        r"``--'' marks unavailable results.}",
        r"\label{tab:results_" + _latex_escape(core) + "}",
        r"\scriptsize",
        r"\setlength{\tabcolsep}{3pt}",
        r"\renewcommand{\arraystretch}{1.15}",
        r"\begin{tabular}{c|" + "c" * len(trajs) + "}",
        r"\hline",
        " & ".join([r"\textbf{Test}"] + [r"\textbf{Traj " + str(traj) + "}" for traj in trajs]) + r" \\",
        r"\hline",
    ]

    missing = []
    for test in tests:
        cells = [r"\textbf{" + str(test) + "}"]
        for traj in trajs:
            row = rows.get((int(test), int(traj)))
            if not row_has_results(row):
                cells.append("--")
                reason = (row or {}).get("_status", "missing results")
                missing.append("test {} / traj {} ({})".format(test, traj, reason))
                continue
            cell_lines = [
                "T " + _format_number(row.get(METRICS[0]), ".1f"),
                "I " + _format_number(row.get(METRICS[1]), ".1f"),
                "C " + _format_number(row.get(METRICS[2]), ".1f"),
                "S " + _format_number(row.get(METRICS[3]), "d"),
            ]
            cells.append(r"\shortstack{" + r"\\".join(cell_lines) + "}")
        lines.append(" & ".join(cells) + r" \\")
        lines.append(r"\hline")

    lines.append(r"\end{tabular}")
    if missing:
        lines.append(r"\par\smallskip")
        lines.append(r"\footnotesize " + _latex_escape("Unavailable: " + "; ".join(missing) +
                                                       "."))
    lines.append(r"\end{table}")
    lines.append("")

    with open(path, "w") as file:
        file.write("\n".join(lines))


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
                    "./run.sh with the robot simulation, save only the four "
                    "task metrics per combination and generate one LaTeX "
                    "summary table per core.")
    parser.add_argument(
        "--tests", nargs="+", default=None,
        help="Test numbers to replay (default: auto-detect data/skeleton_data/test*)")
    parser.add_argument(
        "--trajs", nargs="+", default=None,
        help="Trajectory numbers to execute (default: auto-detect src/trajectories/test*)")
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
        help="Directory for the per-core CSV, log and LaTeX outputs (default: results/)")
    parser.add_argument(
        "--skip-existing", action="store_true",
        help="Skip combinations whose summary row already has all four metrics")
    parser.add_argument(
        "--latex-only", action="store_true",
        help="Regenerate the per-core results_table.tex files from summary.csv")
    args = parser.parse_args()

    out_dir = args.output_dir
    cores = list(dict.fromkeys(args.cores))

    if args.latex_only:
        found = False
        for core in cores:
            core_dir = out_dir / core
            summary_path = core_dir / "summary.csv"
            table_path = core_dir / "results_table.tex"
            rows = load_summary(summary_path)
            if not rows:
                print("No results for core {} in {}".format(core, summary_path))
                continue
            tests = sorted({key[0] for key in rows})
            trajs = sorted({key[1] for key in rows})
            write_latex_table(table_path, rows, tests, trajs, core)
            print("LaTeX table written to {}".format(table_path))
            found = True
        if not found:
            parser.error("No existing per-core results found in {}".format(out_dir))
        return 0

    tests = parse_int_list(args.tests) if args.tests else discover_tests(ROOT)
    trajs = parse_int_list(args.trajs) if args.trajs else discover_trajs(ROOT)
    if not tests:
        parser.error("No tests found/selected (looked in data/skeleton_data/test*)")
    if not trajs:
        parser.error("No trajectories found/selected (looked in src/trajectories/test*)")

    total = len(cores) * len(tests) * len(trajs)
    print("Cores: {} | tests: {} | trajectories: {} | combinations: {}".format(
        cores, tests, trajs, total))

    index = 0
    rows = {}
    summary_path = None
    table_path = None
    try:
        for core in cores:
            core_dir = out_dir / core
            summary_path = core_dir / "summary.csv"
            table_path = core_dir / "results_table.tex"
            rows = load_summary(summary_path)

            print("\n=== Core {} ===".format(core), flush=True)
            for test in tests:
                for traj in trajs:
                    index += 1
                    key = (int(test), int(traj))
                    if args.skip_existing and row_has_results(rows.get(key)):
                        print("[{}/{}] skip {} test {} traj {} (already done)".format(
                            index, total, core, test, traj), flush=True)
                        continue

                    print("[{}/{}] {} test {} traj {} ...".format(
                        index, total, core, test, traj), flush=True)
                    row = run_combination(
                        ROOT, core_dir, test, traj, core, args.timeout)
                    rows[key] = row

                    per_run_path = core_dir / "csv" / "test{}_traj{}.csv".format(
                        test, traj)
                    write_csv(per_run_path, [row])
                    write_csv(summary_path,
                              [rows[k] for k in sorted(rows)])
                    write_latex_table(table_path, rows, tests, trajs, core)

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
        print("\nInterrupted: keeping completed results in {} and {}".format(
            summary_path, table_path), flush=True)
        if rows and summary_path is not None and table_path is not None:
            write_csv(summary_path, [rows[k] for k in sorted(rows)])
            write_latex_table(table_path, rows, tests, trajs, core)
        return 130

    print("\nAll combinations done.")
    for core in cores:
        core_dir = out_dir / core
        print("  {}: {}".format(core, core_dir))
        print("    summary CSV: {}".format(core_dir / "summary.csv"))
        print("    per-run CSVs: {}".format(core_dir / "csv"))
        print("    LaTeX table: {}".format(core_dir / "results_table.tex"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
