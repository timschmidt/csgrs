"""Experimental native corpus runner; all source-fidelity claims remain open."""
import concurrent.futures
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import time

HERE = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location("reference_collector", HERE / "reference.py")
COLLECTOR = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(COLLECTOR)
MANIFEST = None
MANIFEST_PATH = None
REFERENCE_RESULTS = None
BUILD_RECEIPT = None
WORKER = None
OUT = None
CASE_SECONDS = 300
WORKERS = 2


digest = COLLECTOR.digest
save = COLLECTOR.save


def validate_comparison(result, comparison, reference):
    """Check that a set comparison follows a successful scene resolution and import."""
    if result.get("status") != "native_and_reference_observed" or reference is None:
        raise ValueError("comparison without a completed observation and reference")
    native = result["native"]
    parts = native.get("parts")
    if not isinstance(parts, list) or native.get("failures") != []:
        raise ValueError("incomplete or failed native resolution")
    dimension = comparison.get("dimension")
    if type(dimension) is not int or dimension not in (2, 3):
        raise ValueError("missing comparison dimension")
    for index, part in enumerate(parts, start=1):
        if (not isinstance(part, dict) or type(part.get("dimension")) is not int
                or part["dimension"] != dimension):
            raise ValueError("native part does not match comparison dimension")
        if type(part.get("part")) is not int or part["part"] != index:
            raise ValueError("native parts must follow one-based evaluator order")
    # No emitted parts means no scene union. The worker uses a planar identity
    # when the adopted reference is also dimensionless.
    suffix = Path(reference).suffix
    expected = {".obj": 3, ".svg": 2, ".empty": dimension if parts else 2}
    if dimension != expected.get(suffix):
        raise ValueError("comparison does not match reference format")
    # Planar operations share the enclosing curve receipt. An explicit
    # noncertified decision still contradicts a strict comparison.
    if (dimension == 3 and parts) or "scene_principal_certainty" in native:
        if native.get("scene_principal_certainty") != "Certified":
            raise ValueError("missing or noncertified mesh union receipt")
    for key in ("principal_certainty", "continuation_certainty", "continuation_identity_certainty"):
        if (dimension == 3 or key in comparison) and comparison.get(key) != "Certified":
            raise ValueError(f"missing or noncertified {key}")
    if suffix == ".obj" or "reference_import_certainty" in comparison:
        if comparison.get("reference_import_certainty") != "Certified":
            raise ValueError("missing or noncertified import receipt")


def classify(receipt, source, reference):
    """Validate the worker envelope before accepting any represented-set claim."""
    if not receipt.exists():
        return {"status": "native_receipt_missing"}
    try:
        value = COLLECTOR.read_record(receipt)
        if (type(value["protocol_version"]) is not int or value["protocol_version"] != 1 or value["policy"] != "STRICT"
                or value["source"] != str(source) or not isinstance(value["result"], dict)):
            raise ValueError("invalid protocol envelope")
        result = value["result"]
        if not isinstance(result.get("native", {}), dict):
            raise ValueError("invalid native observations")
        comparison = result.get("comparison")
        if isinstance(comparison, dict) and comparison.get("status") in (
                "represented_sets_equal", "represented_sets_different"):
            if value.get("curve_principal_certainty") != "Certified":
                raise ValueError("missing or noncertified operation receipt")
            validate_comparison(result, comparison, reference)
            if comparison.get("continuation_identity_empty") is not True:
                return {"status": "native_continuation_identity_failed", "receipt": value}
            status = comparison["status"]
        elif isinstance(comparison, dict) and comparison.get("status") == "failed":
            status = "comparison_failed"
        elif result.get("status") == "failed":
            status = "native_or_import_failed"
        elif result.get("status") in ("native_failed", "native_mixed_dimensions",
                                       "native_observed_without_reference"):
            status = result["status"]
        else:
            raise ValueError("unknown or incomplete result protocol")
        return {"status": status, "receipt": value,
                "native_diagnostics_present": bool(result.get("native", {}).get("diagnostics")),
                "source_conformance": "unestablished; emitted-model comparison only"}
    except (ValueError, KeyError, TypeError) as error:
        return {"status": "native_receipt_invalid", "error": repr(error)}


def invoke(source, reference, folder, seconds=None, worker=None):
    seconds = CASE_SECONDS if seconds is None else seconds
    worker = WORKER if worker is None else worker
    receipt = folder / "receipt.json"
    log = folder / "native.log"
    command = [str(worker), str(source), str(reference) if reference else "-", str(receipt)]
    launch_command = COLLECTOR.process_command(command)
    started = time.time()
    bounded = False
    with log.open("wb") as stream:
        proc = subprocess.Popen(launch_command, cwd=source.parent,
                                env=dict(os.environ, **COLLECTOR.ENVIRONMENT),
                                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        with COLLECTOR.LOCK:
            COLLECTOR.ACTIVE.add(proc)
        save(folder / "process.json", {"pid": proc.pid, "started": started,
                                       "command": command, "launch_command": launch_command,
                                       "external_address_space_bytes": COLLECTOR.ADDRESS_SPACE_BYTES,
                                       "cwd": str(source.parent)})
        try:
            proc.wait(timeout=seconds)
        except subprocess.TimeoutExpired:
            bounded = True
            COLLECTOR.terminate(proc)
        finally:
            with COLLECTOR.LOCK:
                COLLECTOR.ACTIVE.discard(proc)
    if bounded:
        result = {"status": "native_external_containment"}
    elif proc.returncode != 0:
        result = {"status": "native_process_failed"}
    else:
        result = classify(receipt, source, reference)
    result.update(exit_code=proc.returncode, external_containment_reached=bounded,
                  external_address_space_bytes=COLLECTOR.ADDRESS_SPACE_BYTES,
                  elapsed_seconds=time.time() - started, log_sha256=digest(log))
    if receipt.exists():
        result["receipt_sha256"] = digest(receipt)
    phase = receipt.with_suffix(".phase.json")
    if phase.exists():
        result["last_phase_receipt"] = phase.read_text()
    return result


def case(item, reference_row):
    folder = OUT / item["path"]
    folder.mkdir(parents=True, exist_ok=False)
    row = dict(item, reference_status=reference_row["audited_status"],
               reference_diagnostics_present=reference_row.get("diagnostics_present"))
    source = Path(MANIFEST["root"]) / item["path"]
    try:
        if digest(source) != item["sha256"]:
            raise ValueError("source differs from original pinned manifest")
        if COLLECTOR.STOP.is_set():
            raise RuntimeError("campaign cancelled before invocation")
        reference = reference_row.get("reference") if reference_row["audited_status"] == "reference_emitted_model" else None
        if reference_row["audited_status"] == "reference_reported_empty":
            reference = folder / "reference.empty"
            reference.write_text("D03_EXPLICITLY_ADOPTED_EMPTY_REFERENCE_MODEL_V1\n")
        if reference:
            reference = Path(reference).resolve()
            reference_hash = digest(reference)
            if reference_row["audited_status"] == "reference_emitted_model":
                expected = [attempt["output_sha256"] for attempt in reference_row["attempts"]
                            if attempt.get("output") == str(reference)]
                if expected != [reference_hash]:
                    raise ValueError("reference bytes differ from producer receipt")
            row.update(adopted_reference=str(reference), adopted_reference_sha256=reference_hash)
        row.update(invoke(source, reference, folder))
        if reference:
            row["reference_unchanged"] = digest(reference) == reference_hash
            if not row["reference_unchanged"]:
                row["observed_status"] = row["status"]
                row["status"] = "reference_changed"
        row["source_unchanged"] = digest(source) == item["sha256"]
        if not row["source_unchanged"]:
            row["observed_status"] = row["status"]
            row["status"] = "source_changed"
    except Exception as error:
        row.update(status="collector_failure", error=repr(error))
    save(folder / "result.json", row)
    return row


def validate_adoption(row):
    """Check the producer's OBJ then optional SVG attempts before adopting a model.

    The row records the producer's interpretation of its diagnostic text.
    Output bytes are checked separately in case() before and after the worker.
    """
    attempts = row.get("attempts")
    if (row.get("source_unchanged") is not True or not isinstance(attempts, list)
            or len(attempts) not in (1, 2)):
        raise ValueError("missing reference attempts or changed source")
    if len(attempts) == 2 and COLLECTOR.attempt_status(attempts[0]) is not None:
        raise ValueError("unexpected SVG attempt after a terminal OBJ result")
    final = attempts[-1]
    status = COLLECTOR.attempt_status(final)
    if row["status"] == "reference_reported_empty":
        if status is not None or "reference" in row or "dimension" in row:
            raise ValueError("empty reference contradicts the recorded attempts")
        return
    dimension, suffix = (3, ".obj") if len(attempts) == 1 else (2, ".svg")
    if (status != "reference_emitted_model"
            or final["output"] != row.get("reference") or Path(final["output"]).suffix != suffix
            or type(row.get("dimension")) is not int or row["dimension"] != dimension):
        raise ValueError("adopted reference does not match the final export")


def reference_outcomes(path, files):
    """Pair each pinned source with one outcome from a completed reference collection."""
    report = COLLECTOR.read_record(path)
    if (not isinstance(report, dict) or report.get("cancelled") is not False
            or type(report.get("count")) is not int or report["count"] != len(files)
            or not isinstance(report.get("rows"), list) or len(report["rows"]) != len(files)):
        raise ValueError("incomplete or cancelled reference collection")
    references = {}
    for row in report["rows"]:
        if (not isinstance(row, dict) or not isinstance(row.get("path"), str)
                or not isinstance(row.get("status"), str) or row["path"] in references):
            raise ValueError("invalid or duplicate reference outcome")
        if row["status"] in ("reference_reported_empty", "reference_emitted_model"):
            validate_adoption(row)
        references[row["path"]] = dict(row, audited_status=row["status"])
    if references.keys() != {item["path"] for item in files}:
        raise ValueError("every native case requires its original reference outcome")
    if any(references[item["path"]].get("sha256") != item["sha256"] for item in files):
        raise ValueError("native and reference source hashes differ")
    return references


def main():
    references = reference_outcomes(REFERENCE_RESULTS, MANIFEST["files"])
    OUT.mkdir(exist_ok=False)
    signal.signal(signal.SIGTERM, COLLECTOR.stop)
    signal.signal(signal.SIGINT, COLLECTOR.stop)
    save(OUT / "start.json", {"pid": os.getpid(), "started": time.time(),
         "manifest_sha256": digest(MANIFEST_PATH), "worker_sha256": digest(WORKER),
         "declared_build_receipt": str(BUILD_RECEIPT) if BUILD_RECEIPT else None,
         "declared_build_receipt_sha256": digest(BUILD_RECEIPT) if BUILD_RECEIPT else None,
         "worker_source_attribution": "Not inferred from runtime source; inspect the supplied build receipt and its validation separately",
         "workers": WORKERS, "external_case_wall_seconds": CASE_SECONDS,
         "external_address_space_bytes_per_process": COLLECTOR.ADDRESS_SPACE_BYTES,
         "heap_or_total_work_bound": None,
         "qualification": "Exact represented-model comparison only. Diagnostics and construction evidence remain qualified; source conformance is unestablished."})
    rows = []
    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=WORKERS) as pool:
            pending = [pool.submit(case, item, references[item["path"]]) for item in MANIFEST["files"]]
            for future in concurrent.futures.as_completed(pending):
                row = future.result()
                rows.append(row)
                with (OUT / "progress.jsonl").open("a") as stream:
                    stream.write(json.dumps(row) + "\n")
                print(json.dumps({"completed": len(rows), "path": row["path"],
                                  "status": row["status"]}), flush=True)
        rows.sort(key=lambda item: item["path"])
        save(OUT / "results.json", {"count": len(rows), "rows": rows,
                                   "cancelled": COLLECTOR.STOP.is_set()})
    finally:
        COLLECTOR.cleanup()


if __name__ == "__main__":
    raise SystemExit("Use run.py to configure the pinned corpus and tool paths")
