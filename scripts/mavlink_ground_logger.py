"""Passive, bidirectional MAVLink session journal for the COM proxy."""

import json
from pathlib import Path
from queue import Empty, Full, Queue
import sys
import threading
import time


class MavlinkGroundLogger:
    def __init__(self, path, frame_stream_factory, queue_size=512):
        from pymavlink.dialects.v20 import ardupilotmega

        self.path = Path(path)
        self._decoder = ardupilotmega.MAVLink(None)
        self._frame_stream_factory = frame_stream_factory
        self._queue = Queue(maxsize=queue_size)
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._dropped = 0
        self._failure = None
        # Exclusive creation protects a prior flight capture in the same folder.
        self._file = self.path.open("x", encoding="utf-8", buffering=1)
        self._thread = threading.Thread(target=self._run, name="mavlink-ground-log", daemon=True)
        self._thread.start()
        self.event("capture_started")

    def _submit(self, kind, **data):
        with self._lock:
            if self._closed.is_set() or self._failure:
                return
            entry = {"kind": kind, "utc_ns": time.time_ns(), "monotonic_ns": time.monotonic_ns(), **data}
            try:
                self._queue.put_nowait((entry, self._dropped))
            except Full:
                self._dropped += 1
            else:
                self._dropped = 0

    def capture(self, direction, data):
        if data:
            self._submit("bytes", direction=direction, data=bytes(data))

    def event(self, kind, **details):
        self._submit(kind, **details)

    def close(self):
        with self._lock:
            self._closed.set()
        self._thread.join()
        return self._failure

    def _write(self, entry):
        self._file.write(json.dumps(entry, default=_json_default, allow_nan=False, separators=(",", ":")) + "\n")

    def _partial(self, direction, stream, reason, timestamps):
        if stream.pending:
            self._write({"kind": "partial_frame", "direction": direction, "reason": reason,
                         "raw_hex": stream.pending.hex(), **timestamps})

    def _gap(self, dropped, timestamps):
        self._write({"kind": "capture_gap", "dropped_chunks_or_events": dropped, **timestamps})
        print(f"MAVLink journal dropped {dropped} chunks or events.", file=sys.stderr)

    def _run(self):
        streams = {}
        previous = {}
        try:
            while True:
                try:
                    entry, dropped = self._queue.get(timeout=0.1)
                except Empty:
                    if self._closed.is_set() and self._queue.empty():
                        break
                    continue
                timestamps = {key: entry[key] for key in ("utc_ns", "monotonic_ns")}
                if dropped:
                    for direction, stream in streams.items():
                        self._partial(direction, stream, "capture_gap", timestamps)
                    streams.clear()
                    previous.clear()
                    self._gap(dropped, timestamps)
                if entry["kind"] != "bytes":
                    if entry["kind"] in ("serial_connected", "serial_disconnected"):
                        for direction, stream in streams.items():
                            self._partial(direction, stream, entry["kind"], timestamps)
                        streams.clear()
                        previous.clear()
                    elif entry["kind"] == "serial_tx_error" and "TX" in streams:
                        self._partial("TX", streams.pop("TX"), entry["kind"], timestamps)
                    self._write(entry)
                    continue
                direction = entry["direction"]
                if direction not in streams:
                    streams[direction] = self._frame_stream_factory()
                stream = streams[direction]
                observed = timestamps["monotonic_ns"] / 1e9
                if stream.fragment_expired(observed):
                    self._partial(direction, stream, "fragment_timeout", timestamps)
                    previous.clear()
                for protocol, frame in stream.feed(entry["data"], now=observed):
                    if protocol == "mavlink":
                        self._write(self._decode(frame, direction, previous, timestamps))
            end = {"utc_ns": time.time_ns(), "monotonic_ns": time.monotonic_ns()}
            if self._dropped:
                self._gap(self._dropped, end)
            for direction, stream in streams.items():
                self._partial(direction, stream, "capture_finished", end)
            self._write({"kind": "capture_finished", **end})
        except Exception as exc:
            with self._lock:
                self._failure = str(exc)
            print(f"MAVLink recorder stopped writing {self.path}: {exc}", file=sys.stderr)
        finally:
            try:
                self._file.close()
            except OSError as exc:
                with self._lock:
                    self._failure = self._failure or str(exc)

    def _decode(self, frame, direction, previous, timestamps):
        v2 = frame[0] == 0xFD
        offset = 4 if v2 else 2
        seq, system, component = frame[offset:offset + 3]
        entry = {
            "kind": "mavlink", **timestamps, "direction": direction,
            "version": 2 if v2 else 1, "system": system, "component": component,
            "sequence": seq, "message_id": int.from_bytes(frame[7:10] if v2 else frame[5:6], "little"),
            "signature_present": v2 and bool(frame[2] & 1), "raw_hex": frame.hex(),
        }
        try:
            message = self._decoder.decode(bytearray(frame))
        except Exception as exc:
            entry["decode_error"] = str(exc)
            return entry

        name = message.get_type()
        entry["message"] = name
        if not name.startswith("UNKNOWN_"):
            fields = message.to_dict()
            fields.pop("mavpackettype", None)
            entry["fields"] = _json_fields(fields)
        if direction == "RX":
            source = (system, component)
            if source in previous and seq != (previous[source] + 1) % 256:
                entry["expected_sequence"] = (previous[source] + 1) % 256
            previous[source] = seq
        return entry


def _json_default(value):
    if isinstance(value, bytes):
        return {"hex": value.hex()}
    raise TypeError(f"Unsupported MAVLink field type {type(value).__name__}")


def _json_fields(value):
    if isinstance(value, dict):
        return {key: _json_fields(field) for key, field in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_fields(field) for field in value]
    if isinstance(value, float) and not float("-inf") < value < float("inf"):
        return None
    return value
