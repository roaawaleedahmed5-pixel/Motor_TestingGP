"""Versioned runs with a bounded, append-only acquisition queue."""
from dataclasses import fields
from datetime import datetime, timezone
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, Thread
from uuid import uuid4
import csv
import json
import os
import shutil
import time

from ... import matlab_export
from .analysis import calculate, run_can
from .telemetry import Sample

SCHEMA = 1
COLUMNS = [field.name for field in fields(Sample)]


def write_json(path, data):
    pending = path.with_suffix(path.suffix + ".tmp")
    pending.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    pending.replace(path)


def json_file(path):
    return json.loads(path.read_text(encoding="utf-8"))


class Recorder:
    """Single producer. Closing signals the writer independently of queue capacity."""

    saves = True

    def __init__(self, root, configuration, nominal_profile, queue_size=2048,
                 *, origin_ns=None, created_at=None):
        self.run_id = uuid4().hex
        self.created_at = created_at or datetime.now(timezone.utc).isoformat()
        self.origin_ns = time.monotonic_ns() if origin_ns is None else origin_ns
        self.path = Path(root) / self.run_id
        self.configuration = configuration
        self.profile = nominal_profile
        self.drops = dict.fromkeys(("raw", "sample", "event"), 0)
        self.sequence = 0
        self.result = None
        self.error = None
        self._closing = Event()
        self.done = Event()
        self._queue = Queue(maxsize=queue_size)
        self._thread = Thread(target=self._write, name="studio-experiment-recorder", daemon=True)
        self._thread.start()

    def offer(self, kind, value, *, wait=False):
        if self._closing.is_set() or self.done.is_set():
            return False
        if kind == "sample":
            value = value.identified(self.sequence)
            self.sequence += 1
        while wait and not self.done.is_set():
            try:
                self._queue.put((kind, value), timeout=0.1)
                return True
            except Full:
                continue
        if wait:
            raise OSError(self.error or "Offline recorder closed")
        try:
            self._queue.put_nowait((kind, value))
            return True
        except Full:
            self.drops[kind] += 1
            return False

    def finish(self, result):
        if not self._closing.is_set():
            self.result = result
            self._closing.set()

    def _manifest(self, capture_state):
        return {"schema": SCHEMA, "run_id": self.run_id, "created_at": self.created_at,
                "host_monotonic_origin_ns": self.origin_ns,
                "node": self.configuration["node"], "mode": self.configuration["mode"],
                "name": self.configuration["name"], "type": self.configuration["type"],
                "capture_state": capture_state, "queue_drops": self.drops,
                "provenance": self.configuration.get("provenance", "live recording"),
                "duration_s": self.configuration.get("duration_s"),
                "capture_duration_s": self.configuration.get("capture_duration_s"),
                "firmware_result": self.result}

    def _write(self):
        try:
            self.path.mkdir(parents=True, exist_ok=False)
            write_json(self.path / "manifest.json", self._manifest("incomplete"))
            write_json(self.path / "configuration.json", self.configuration)
            with (self.path / "profile.csv").open("x", encoding="utf-8", newline="") as output:
                csv.writer(output).writerows(self.profile)
            with ((self.path / "telemetry.csv").open("x", encoding="utf-8", newline="") as telemetry,
                  (self.path / "events.jsonl").open("x", encoding="utf-8") as events,
                  (self.path / "raw_traffic.jsonl").open("x", encoding="utf-8") as raw):
                writer = csv.DictWriter(telemetry, COLUMNS)
                writer.writeheader()
                flush_at = 0.0
                while not self._closing.is_set() or not self._queue.empty():
                    try:
                        kind, value = self._queue.get(timeout=0.1)
                    except Empty:
                        kind = None
                    if kind == "sample":
                        writer.writerow(value.row())
                    elif kind in ("event", "raw"):
                        stream = events if kind == "event" else raw
                        stream.write(json.dumps(value, allow_nan=False) + "\n")
                    now = time.monotonic()
                    if now >= flush_at:
                        for stream in (telemetry, events, raw):
                            stream.flush()
                        flush_at = now + 1.0
                for stream in (telemetry, events, raw):
                    stream.flush()
                    os.fsync(stream.fileno())
            write_json(self.path / "manifest.json", self._manifest(
                "complete" if self.result.get("authoritative") or self.result.get("capture_complete") else "incomplete"))
            metrics = analyze(self.path, self.result)
            write_json(self.path / "metrics.json", metrics)
            try:
                matlab_export.export(self.path)
            except ValueError:
                pass    # no timestamped samples, e.g. stopped before motion
            outcome = self.result["state"]
            reason = self.result["reason"]
            (self.path / "summary.md").write_text(
                f"# {self.configuration['name']}\n\n"
                f"Run {self.run_id}, node {self.configuration['node']}, Mode {self.configuration['mode']}.\n\n"
                f"Outcome **{outcome}** ({reason}).\n\n"
                f"Status observations {metrics['status_observations']}. Host queue drops {sum(self.drops.values())}.\n\n"
                f"CAN ACK errors: {run_can(metrics)}.\n",
                encoding="utf-8")
        except (OSError, ValueError, KeyError) as exc:
            self.error = str(exc)
        finally:
            self.done.set()


class LiveOnly:
    """Stands in for Recorder when recording is off: feeds the plots, writes nothing."""

    saves = False
    path = error = None

    def __init__(self, configuration):
        self.run_id = uuid4().hex
        self.origin_ns = time.monotonic_ns()
        self.configuration = configuration
        self.drops = dict.fromkeys(("raw", "sample", "event"), 0)
        self.sequence = 0
        self.done = Event()

    def offer(self, kind, value):
        self.sequence += kind == "sample"
        return True

    def finish(self, result):
        self.done.set()


def iter_samples(path):
    try:
        with (path / "telemetry.csv").open(encoding="utf-8", newline="") as stream:
            for row in csv.DictReader(stream):
                if row.get("validity") is not None:
                    yield row
    except FileNotFoundError:
        return


def iter_events(path):
    try:
        with (path / "events.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    yield json.loads(line)
                except json.JSONDecodeError:
                    continue
    except FileNotFoundError:
        return


def analyze(path, result, window=None):
    rows = iter_samples(path)
    if window is not None:
        start, end = window
        origin = json_file(path / "manifest.json")["host_monotonic_origin_ns"]
        rows = (row for row in rows if start <= (int(row["host_monotonic_ns"]) - origin) / 1e9 <= end)
    config_path = path / "configuration.json"
    config = json_file(config_path) if config_path.is_file() else {}
    metrics = calculate(rows, iter_events(path), result, config, sliced=window is not None)
    if window is not None:
        whole = calculate(iter_samples(path), iter_events(path), result, config)
        for key in ("capture_duration_s", "motion_duration_s", "start_request_to_terminal_s", "shutdown"):
            metrics[key] = whole[key]
    metrics["host_window_s"] = window
    return metrics


def history(root):
    for manifest in sorted(Path(root).glob("*/manifest.json"), key=lambda p: p.stat().st_mtime,
                           reverse=True):
        try:
            entry = json_file(manifest)
            if entry.get("schema") == SCHEMA:
                yield manifest.parent, entry
        except (OSError, ValueError):
            continue


def export_run(path, destination):
    target = Path(destination).resolve() / path.name
    if target.is_relative_to(path.resolve()):
        raise ValueError("Choose an export folder outside the run directory")
    return shutil.copytree(path, target)


def add_annotation(path, note):
    with (path / "annotations.jsonl").open("a", encoding="utf-8") as output:
        output.write(json.dumps({"created_at": datetime.now(timezone.utc).isoformat(), "note": note}) + "\n")
