"""Experimental complete-corpus reference collection. No geometric success claim.

Every pinned source is attempted. Containment is external, never kernel exhaustion.
Runs use the original source directory so relative includes/imports keep meaning.
"""
import concurrent.futures
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import time

HERE = Path(__file__).resolve().parent
MANIFEST = None
MANIFEST_PATH = None
OUT = None
BACKEND = None
CASE_SECONDS = 300
WORKERS = 2
ADDRESS_SPACE_BYTES = 4 * 1024 * 1024 * 1024
ENVIRONMENT = {}
ACTIVE = set()
LOCK = threading.Lock()
STOP = threading.Event()


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_record(path):
    """Read evidence without overwriting duplicate fields or importing infinities."""
    def unique_object(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError(f"duplicate JSON field: {key}")
            result[key] = value
        return result

    def finite_number(token):
        number = float(token)
        if not math.isfinite(number):
            raise ValueError(f"nonfinite JSON number: {token}")
        return number

    return json.loads(path.read_text(), object_pairs_hook=unique_object,
                      parse_constant=finite_number, parse_float=finite_number)


def save(path, value):
    path.write_text(json.dumps(value, indent=2) + "\n")


def timing_tool():
    """Resolve the external timer before the child changes working directory."""
    timer = shutil.which("time")
    if timer is None:
        raise FileNotFoundError("GNU time must be available on PATH")
    return str(Path(timer).resolve())


def process_command(command):
    # Exec-side setup is safe when collectors launch from worker threads.
    # The hard limit is inherited by descendants, independently per process.
    limit = ADDRESS_SPACE_BYTES
    if not isinstance(limit, int) or isinstance(limit, bool) or limit <= 0:
        raise ValueError("a positive external address-space limit is required")
    return ["/usr/bin/prlimit", f"--as={limit}:{limit}", "--",
            timing_tool(), "-v", *command]


def terminate(proc):
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
        except ProcessLookupError:
            proc.wait()


def attempt(source, folder, suffix, remaining):
    output = folder / ("reference." + suffix)
    summary = folder / (suffix + "-summary.json")
    log = folder / (suffix + ".log")
    command = [str(BACKEND), "--backend=Manifold", "--summary", "all",
               "--summary-file", str(summary), "-o", str(output), str(source)]
    env = dict(os.environ, QT_QPA_PLATFORM="offscreen", **ENVIRONMENT)
    launch_command = process_command(command)
    started = time.time()
    bounded = False
    with log.open("wb") as stream:
        proc = subprocess.Popen(launch_command,
                                cwd=source.parent, env=env, stdout=stream,
                                stderr=subprocess.STDOUT, start_new_session=True)
        with LOCK:
            ACTIVE.add(proc)
        save(folder / (suffix + "-process.json"), {"pid": proc.pid, "started": started,
             "command": command, "launch_command": launch_command,
             "external_address_space_bytes": ADDRESS_SPACE_BYTES, "cwd": str(source.parent)})
        try:
            proc.wait(timeout=max(0.01, remaining))
        except subprocess.TimeoutExpired:
            bounded = True
            terminate(proc)
        finally:
            with LOCK:
                ACTIVE.discard(proc)
    text = log.read_text(errors="replace")
    result = {"command": command, "exit_code": proc.returncode,
              "external_address_space_bytes": ADDRESS_SPACE_BYTES,
              "elapsed_seconds": time.time() - started,
              "external_containment_reached": bounded, "log_sha256": digest(log),
              "output": str(output) if output.exists() else None,
              "output_sha256": digest(output) if output.exists() else None,
              "summary": str(summary) if summary.exists() else None,
              "diagnostics_present": any(marker in text for marker in
                                         ("WARNING:", "ERROR:", "DEPRECATED:"))}
    save(folder / (suffix + "-result.json"), result)
    return result, text


def attempt_status(record):
    """Return a terminal process or export status, or None to inspect diagnostics.

    Only ordinary exits 0 and 1 can support an empty or dimension marker.
    Exit 1 may leave a partial output, which cannot be adopted as a model.
    """
    if (not isinstance(record, dict) or type(record.get("external_containment_reached")) is not bool
            or type(record.get("exit_code")) is not int or "output" not in record):
        raise ValueError("invalid reference attempt")
    output = record["output"]
    if output is not None and (not isinstance(output, str) or not output):
        raise ValueError("invalid reference output path")
    if record["external_containment_reached"]:
        return "reference_external_containment"
    if record["exit_code"] not in (0, 1):
        return "reference_process_failed"
    if record["exit_code"] == 0 and output is not None:
        return "reference_emitted_model"
    return None


def case(item):
    """Try OBJ first and request SVG only on the producer's explicit dimension marker."""
    source = Path(MANIFEST["root"]) / item["path"]
    folder = OUT / item["path"]
    folder.mkdir(parents=True, exist_ok=False)
    start = time.monotonic()
    row = dict(item, attempts=[])
    try:
        if digest(source) != item["sha256"]:
            raise ValueError("source hash differs from pinned manifest")
        if STOP.is_set():
            raise RuntimeError("campaign cancelled before attempt")
        result, text = attempt(source, folder, "obj", CASE_SECONDS)
        row["attempts"].append(result)
        status = attempt_status(result)
        dimension = 3
        if status is None and "Current top level object is not a 3D object." in text.splitlines():
            result, text = attempt(source, folder, "svg", CASE_SECONDS - (time.monotonic() - start))
            row["attempts"].append(result)
            status = attempt_status(result)
            dimension = 2
        if status == "reference_emitted_model":
            row.update(status=status, reference=result["output"], dimension=dimension)
        elif status is not None:
            row["status"] = status
        elif "Current top level object is empty." in text.splitlines():
            # This is a pinned-producer observation, NOT independent proof that
            # the source denotes empty geometry. Diagnostics remain attached.
            row["status"] = "reference_reported_empty"
        else:
            row["status"] = "reference_export_failed"
        row["source_unchanged"] = digest(source) == item["sha256"]
        if not row["source_unchanged"]:
            row["observed_status"] = row["status"]
            row["status"] = "source_changed"
        row["diagnostics_present"] = any(x["diagnostics_present"] for x in row["attempts"])
    except Exception as error:
        row.update(status="collector_failure", error=repr(error))
    row["elapsed_seconds"] = time.monotonic() - start
    save(folder / "result.json", row)
    return row


def cleanup():
    with LOCK:
        processes = list(ACTIVE)
    for proc in processes:
        terminate(proc)


def stop(_signum, _frame):
    STOP.set()
    cleanup()


def main():
    OUT.mkdir(exist_ok=False)

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    save(OUT / "start.json", {"pid": os.getpid(), "started": time.time(),
         "manifest_sha256": digest(MANIFEST_PATH), "workers": WORKERS,
         "external_case_wall_seconds": CASE_SECONDS,
         "external_address_space_bytes_per_process": ADDRESS_SPACE_BYTES,
         "heap_or_total_work_bound": None,
         "qualification": "Collection only; every reference export is a qualified emitted model. No source-equivalence or geometric-completion claim."})
    rows = []
    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=WORKERS) as pool:
            pending = [pool.submit(case, item) for item in MANIFEST["files"]]
            for future in concurrent.futures.as_completed(pending):
                row = future.result()
                rows.append(row)
                with (OUT / "progress.jsonl").open("a") as stream:
                    stream.write(json.dumps(row) + "\n")
                print(json.dumps({"completed": len(rows), "path": row["path"],
                                  "status": row["status"]}), flush=True)
        rows.sort(key=lambda item: item["path"])
        save(OUT / "results.json", {"count": len(rows), "rows": rows, "cancelled": STOP.is_set()})
    finally:
        cleanup()


if __name__ == "__main__":
    raise SystemExit("Use run.py to configure the pinned corpus and tool paths")
