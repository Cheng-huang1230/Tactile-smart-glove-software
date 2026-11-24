from __future__ import annotations

import argparse
from collections import deque
import csv
from dataclasses import dataclass, field
from datetime import datetime, timedelta
import math
from pathlib import Path
import sys
import tempfile
import threading
import time
import tkinter as tk
from tkinter import filedialog

import cv2
import numpy as np
import serial


MAGIC = b"\xAA\x55"
ROWS, COLS = 16, 32
ADC_WIRE_DTYPES = {8: np.dtype("u1"), 10: np.dtype("<u2")}
ADC_FRAME_BYTES = {
    bits: len(MAGIC) + ROWS * COLS * dtype.itemsize
    for bits, dtype in ADC_WIRE_DTYPES.items()
}
DETECTION_HEADERS = 4
DETECTION_BUFFER_BYTES = 8 * max(ADC_FRAME_BYTES.values())
CALIBRATION_SKIP_FRAMES = 10
CALIBRATION_SAMPLE_FRAMES = 50

PORT = "COM6"
BAUD = 2_000_000
READ_BYTES = 300
TIMEOUT_MS = 5.0
READ_POLL_SECONDS = 0.001
HISTORY_SECONDS = 10
DISPLAY_HZ = 30
HEATMAP_MAX_DELTA = 256
POINT_RECORD_SECONDS = 10
ALL_RECORD_SECONDS = 25
RECORDINGS_DIR = Path(__file__).resolve().parent / "recordings"
EXPERIMENT_DIR = Path(__file__).resolve().parents[2] / "Hardware" / "material-experiment"

HEATMAP_WINDOW = "Contact Data_left"
DIAGNOSTICS_WINDOW = "Raw ADC and serial diagnostics"
GRID_X, GRID_Y = 32, 74
CELL_WIDTH, CELL_HEIGHT = 30, 22
PANEL_WIDTH = GRID_X + COLS * CELL_WIDTH + 16
PANEL_HEIGHT = 656
RECORD_BUTTONS = (
    (False, "Start Point", (744, 12, 862, 41)),
    (True, "Start All", (870, 12, PANEL_WIDTH - 16, 41)),
)


@dataclass(frozen=True)
class FramingStats:
    boundary_errors: int
    short_one_byte: int
    short_two_bytes: int
    discarded_bytes: int
    frame_bytes: int | None

    @property
    def short_lengths(self):
        if self.frame_bytes is None:
            return "-"
        return f"{self.frame_bytes - 1}/{self.frame_bytes - 2}"


class FrameParser:
    def __init__(self, adc_bits=None):
        if adc_bits is not None and adc_bits not in ADC_FRAME_BYTES:
            raise ValueError("ADC width must be 8 or 10 bits")
        self.adc_bits = adc_bits
        self.frame_bytes = ADC_FRAME_BYTES.get(adc_bits)
        self.buffer = bytearray()
        self.boundary_errors = 0
        self.short_one_byte = 0
        self.short_two_bytes = 0
        self.discarded_bytes = 0
        self._buffer_offset = 0
        self._recovery_start = None

    @property
    def recovering(self):
        return self._recovery_start is not None

    def stats(self):
        return FramingStats(
            self.boundary_errors, self.short_one_byte, self.short_two_bytes,
            self.discarded_bytes, self.frame_bytes,
        )

    def decode_payload(self, payload):
        return np.frombuffer(payload, dtype=ADC_WIRE_DTYPES[self.adc_bits]).reshape(ROWS, COLS)

    def detect_format(self):
        candidates = {}
        header = self.buffer.find(MAGIC)
        while header >= 0:
            for bits, size in ADC_FRAME_BYTES.items():
                if bits not in candidates and all(
                    self.buffer.startswith(MAGIC, header + index * size)
                    for index in range(1, DETECTION_HEADERS)
                ):
                    # Only the lowest two bits of each high byte may be set.
                    if bits == 10 and max(self.buffer[header + len(MAGIC) + 1:header + size:2]) > 3:
                        continue
                    candidates[bits] = header
            header = self.buffer.find(MAGIC, header + 1)
        if len(candidates) != 1:
            return None
        self.adc_bits, start = candidates.popitem()
        self.frame_bytes = ADC_FRAME_BYTES[self.adc_bits]
        return start

    def feed(self, chunk):
        """Emit a frame only when the next header confirms its length."""
        self.buffer.extend(chunk)
        header_size = len(MAGIC)
        frames = []
        start = 0
        if self.frame_bytes is None:
            start = self.detect_format()
            if start is None:
                discard = max(0, len(self.buffer) - DETECTION_BUFFER_BYTES)
                self.discarded_bytes += discard
                self._buffer_offset += discard
                del self.buffer[:discard]
                return frames
        while True:
            header = self.buffer.find(MAGIC, start)
            if header < 0:
                # Only an unconsumed final 0xAA can start a split header.
                keep = start < len(self.buffer) and self.buffer[-1] == MAGIC[0]
                start = len(self.buffer) - int(keep)
                break
            end = header + self.frame_bytes
            if not self.buffer.startswith(MAGIC, end):
                short_end = self.buffer.find(MAGIC, end - 2, end + 1)
                # An early marker puts AA or 55 in the last 10-bit sample's high
                # byte. Once both marker bytes arrive, the current frame is invalid.
                early_10bit_header = self.adc_bits == 10 and short_end >= 0
                if not early_10bit_header and end + header_size > len(self.buffer):
                    start = header
                    break

                if not self.recovering:
                    self.boundary_errors += 1
                    self._recovery_start = self._buffer_offset + header

                if early_10bit_header:
                    # The next loop verifies this candidate before emitting its data.
                    start = short_end
                    continue

                # Legacy 8-bit sample bytes can contain AA 55. Confirm the candidate
                # against a further header before discarding the current frame.
                if short_end >= 0:
                    following = short_end + self.frame_bytes
                    if following + header_size > len(self.buffer):
                        start = header
                        break
                    if self.buffer.startswith(MAGIC, following):
                        start = short_end
                        continue

                # Retest subsequent candidates, including any marker within this payload.
                start = header + header_size
                continue

            if self.recovering:
                skipped = self._buffer_offset + header - self._recovery_start
                if skipped == self.frame_bytes - 1:
                    self.short_one_byte += 1
                elif skipped == self.frame_bytes - 2:
                    self.short_two_bytes += 1
                self._recovery_start = None

            payload = bytes(self.buffer[header + header_size:end])
            frame = self.decode_payload(payload)
            if self.adc_bits == 10 and frame.max() >= (1 << 10):
                self.boundary_errors += 1
            else:
                frames.append(frame)
            start = end

        self.discarded_bytes += start - len(frames) * self.frame_bytes
        self._buffer_offset += start
        del self.buffer[:start]
        return frames


@dataclass(frozen=True)
class ReadResult:
    requested: int
    received: int
    frames: int
    tail_bytes: int
    elapsed: float
    recovering: bool
    frame_bytes: int | None

    @property
    def shortfall(self):
        return self.requested - self.received

    @property
    def timed_out(self):
        # The reader publishes only full batches or batches whose deadline expired.
        return self.received < self.requested

    @property
    def tail_status(self):
        if self.frame_bytes is None:
            return "Detecting"
        if self.recovering:
            return "Resync"
        if self.tail_bytes == 1:
            return "header?"
        if self.tail_bytes >= self.frame_bytes:
            return "Next hdr"
        if self.tail_bytes:
            return f"{self.frame_bytes - self.tail_bytes} B"
        return "-"


@dataclass(frozen=True)
class View:
    raw: np.ndarray | None
    baseline: np.ndarray | None
    normalized: np.ndarray | None
    frame_number: int
    history: tuple
    recent_reads: tuple
    error: str | None
    framing: FramingStats
    adc_bits: int | None


@dataclass
class Recording:
    point: tuple[int, int] | None
    started_at: float
    adc_bits: int
    started_wall: datetime = field(default_factory=lambda: datetime.now().astimezone())
    samples: list[tuple[float, np.ndarray]] = field(default_factory=list)
    ended_at: float | None = None
    complete: bool = False

    @property
    def duration(self):
        return ALL_RECORD_SECONDS if self.point is None else POINT_RECORD_SECONDS

    @property
    def deadline(self):
        return self.started_at + self.duration

    def finish(self, now):
        self.ended_at = min(now, self.deadline)
        self.complete = now >= self.deadline


class Acquisition:
    def __init__(self, adc_bits=None):
        self.parser = FrameParser(adc_bits)
        self.lock = threading.Lock()
        self.raw = None
        self.baseline = None
        self.normalized = None
        self.frame_number = 0
        self.history = deque()
        self.recent_reads = deque(maxlen=10)
        self.calibration_frames = []
        self.interval_start = None
        self.interval_reads = []
        self.interval_frames = 0
        self.error = None
        self.recording = None
        self.last_export_dir = None

    def ingest(self, chunk, requested, received_at, elapsed):
        with self.lock:
            detecting = self.parser.adc_bits is None
            frames = self.parser.feed(chunk)
            if detecting and self.parser.adc_bits is not None:
                print(f"Detected ADC {self.parser.adc_bits}-bit, {self.parser.frame_bytes} B/frame", flush=True)
            result = ReadResult(
                requested, len(chunk), len(frames), len(self.parser.buffer), elapsed,
                self.parser.recovering, self.parser.frame_bytes,
            )
            live_frames = len(frames)
            if self.baseline is None:
                skip_count = min(max(CALIBRATION_SKIP_FRAMES - self.frame_number, 0), len(frames))
                sample_count = min(
                    CALIBRATION_SAMPLE_FRAMES - len(self.calibration_frames),
                    len(frames) - skip_count,
                )
                calibration_end = skip_count + sample_count
                self.calibration_frames.extend(frames[skip_count:calibration_end])
                live_frames -= calibration_end
                if len(self.calibration_frames) == CALIBRATION_SAMPLE_FRAMES:
                    samples = np.stack(self.calibration_frames)
                    self.baseline = np.median(samples, axis=0).astype(np.float32)
                    self.calibration_frames.clear()
                    self.interval_start = received_at - elapsed

            if frames:
                self.raw = frames[-1]
                self.history.extend((received_at, frame) for frame in frames)
                self.frame_number += len(frames)

            recording = self.recording
            if recording is not None and recording.ended_at is None:
                if received_at >= recording.deadline:
                    recording.finish(received_at)
                elif received_at >= recording.started_at:
                    recording.samples.extend((received_at, frame) for frame in frames)

            if live_frames:
                delta = self.raw - self.baseline
                self.normalized = np.clip(delta, 0, HEATMAP_MAX_DELTA) / HEATMAP_MAX_DELTA

            self.recent_reads.append(result)
            if self.interval_start is not None:
                self.interval_reads.append(result)
                self.interval_frames += live_frames

    def snapshot(self, now):
        with self.lock:
            while self.history and self.history[0][0] < now - HISTORY_SECONDS:
                self.history.popleft()
            return View(
                self.raw, self.baseline, self.normalized, self.frame_number,
                tuple(self.history), tuple(self.recent_reads), self.error, self.parser.stats(),
                self.parser.adc_bits,
            )

    def take_interval(self, now):
        with self.lock:
            if self.interval_start is None or now - self.interval_start < 1:
                return None
            interval = now - self.interval_start, self.interval_frames, self.interval_reads
            self.interval_start = now
            self.interval_frames = 0
            self.interval_reads = []
        return interval

    def start_recording(self, point, now):
        with self.lock:
            if self.parser.adc_bits is not None and self.recording is None and self.error is None:
                self.recording = Recording(point, now, self.parser.adc_bits)
                return self.recording
        return None

    def recording_to_save(self, include_partial=False):
        with self.lock:
            # Only hand off the samples once the reader has crossed the deadline,
            # failed, or joined during shutdown.
            recording = self.recording
            if recording is None:
                return None
            if recording.ended_at is None:
                if self.error is None and not include_partial:
                    return None
                recording.finish(time.perf_counter())
            return recording

    def clear_saved_recording(self):
        with self.lock:
            self.recording = None


def default_recording_path(recording):
    if recording.point is None:
        prefix = "raw_all"
    else:
        row, col = recording.point
        prefix = f"raw_r{row:02d}_c{col:02d}"
    stamp = recording.started_wall.strftime("%Y%m%d_%H%M%S_%f")
    suffix = "" if recording.complete else "_partial"
    directory = RECORDINGS_DIR / "adc10" if recording.adc_bits == 10 else RECORDINGS_DIR
    return directory / f"{prefix}_{stamp}{suffix}.csv"


def choose_recording_path(default_path, initial_dir):
    root = tk.Tk()
    try:
        root.withdraw()
        root.attributes("-topmost", True)
        filename = filedialog.asksaveasfilename(
            parent=root, title="Save FlexiTac recording", initialdir=str(initial_dir),
            initialfile=default_path.name, defaultextension=".csv",
            filetypes=[("CSV files", "*.csv")], confirmoverwrite=True,
        )
    finally:
        root.destroy()
    return Path(filename) if filename else None


def write_recording(recording, path):
    point = recording.point
    if point is None:
        columns = [f"r{row:02d}_c{col:02d}" for row in range(ROWS) for col in range(COLS)]
    else:
        columns = ["row", "col", "raw_adc"]

    elapsed = recording.ended_at - recording.started_at
    metadata = {
        "started_at": recording.started_wall.isoformat(timespec="milliseconds"),
        "ended_at": (recording.started_wall + timedelta(seconds=elapsed)).isoformat(timespec="milliseconds"),
        "mode": "all_points" if point is None else "point",
        "status": "complete" if recording.complete else "partial",
        "planned_duration_s": recording.duration,
        "duration_s": f"{elapsed:.6f}",
        "samples": len(recording.samples),
        "adc_bits": recording.adc_bits,
        "array_rows": ROWS,
        "array_cols": COLS,
        "serial_port": PORT,
        "baud": BAUD,
    }
    if point is not None:
        metadata.update(row=point[0], col=point[1])

    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", newline="", dir=path.parent, suffix=".tmp", delete=False,
        ) as file:
            temporary = Path(file.name)
            writer = csv.writer(file)
            writer.writerows((f"# {key}", value) for key, value in metadata.items())
            writer.writerow(("sample", "time_s", *columns))
            for index, (received_at, frame) in enumerate(recording.samples, start=1):
                values = frame.ravel().tolist() if point is None else (*point, int(frame[point]))
                writer.writerow((index, f"{received_at - recording.started_at:.6f}", *values))
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def save_recording(acquisition, on_exit=False):
    recording = acquisition.recording_to_save(include_partial=on_exit)
    if recording is None:
        return None
    default_path = default_recording_path(recording)
    try:
        if on_exit:
            path = default_path
            path.parent.mkdir(parents=True, exist_ok=True)
        else:
            initial_dir = acquisition.last_export_dir or EXPERIMENT_DIR
            if not initial_dir.is_dir():
                initial_dir = RECORDINGS_DIR if RECORDINGS_DIR.is_dir() else Path(__file__).resolve().parent
            path = choose_recording_path(default_path, initial_dir)
            if path is None:
                return False, "Save canceled. Click Save CSV."
            if path.suffix.lower() != ".csv":
                return False, "Use a .csv filename. Click Save CSV."
        write_recording(recording, path)
    except (OSError, tk.TclError) as error:
        print(f"Could not save recording: {error}", file=sys.stderr, flush=True)
        return False, "Save failed. Click Save CSV."
    acquisition.last_export_dir = path.parent
    acquisition.clear_saved_recording()
    kind = "recording" if recording.complete else "partial recording"
    print(f"Saved {kind} ({len(recording.samples)} samples) to {path}", flush=True)
    return True, f"Saved {len(recording.samples)} samples"


def read_serial(port, read_bytes, timeout_seconds, acquisition, stop):
    """Collect batches from a nonblocking port until full or the deadline expires."""
    try:
        while not stop.is_set():
            started = time.perf_counter()
            deadline = started + timeout_seconds
            chunk = bytearray()
            while not stop.is_set():
                # The port only returns available bytes. Python owns the batch deadline.
                chunk.extend(port.read(read_bytes - len(chunk)))
                received_at = time.perf_counter()
                remaining = deadline - received_at
                if len(chunk) == read_bytes or remaining <= 0:
                    break
                time.sleep(min(READ_POLL_SECONDS, remaining))

            if stop.is_set():
                break
            acquisition.ingest(chunk, read_bytes, received_at, received_at - started)
    except serial.SerialException as error:
        print(f"Serial error: {error}", file=sys.stderr, flush=True)
        with acquisition.lock:
            acquisition.error = str(error)


def grid_point(x, y):
    col = (x - GRID_X) // CELL_WIDTH
    row = (y - GRID_Y) // CELL_HEIGHT
    if 0 <= row < ROWS and 0 <= col < COLS:
        return row, col
    return None


def label(image, text, x, y, scale=0.42, color=(224, 229, 234)):
    cv2.putText(image, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def draw_grid(image, raw, selected, adc_bits):
    grid_color = (62, 70, 80)
    right = GRID_X + COLS * CELL_WIDTH
    bottom = GRID_Y + ROWS * CELL_HEIGHT
    selected_y, selected_x = selected
    x, y = GRID_X + selected_x * CELL_WIDTH, GRID_Y + selected_y * CELL_HEIGHT
    cv2.rectangle(image, (x, y), (x + CELL_WIDTH, y + CELL_HEIGHT), (70, 86, 43), -1)

    for col in range(COLS + 1):
        x = GRID_X + col * CELL_WIDTH
        cv2.line(image, (x, GRID_Y), (x, bottom), grid_color, 1)
        if col < COLS:
            label(image, str(col), x + 6, GRID_Y - 7, 0.36)
    for row in range(ROWS + 1):
        y = GRID_Y + row * CELL_HEIGHT
        cv2.line(image, (GRID_X, y), (right, y), grid_color, 1)
        if row < ROWS:
            label(image, str(row), 8, y + 15, 0.36)
    if raw is not None:
        width, scale = (4, 0.32) if adc_bits == 10 else (3, 0.38)
        for (row, col), value in np.ndenumerate(raw):
            label(image, f"{value:>{width}}", GRID_X + col * CELL_WIDTH + 3,
                  GRID_Y + row * CELL_HEIGHT + 15, scale)


def draw_history(image, view, selected, now):
    left, right = 42, 478
    top, bottom = 464, 627
    label(image, "Raw ADC over the last 10 s", left, 451)
    label(image, "-10 s", left, 645, 0.35)
    label(image, "Now", right - 25, 645, 0.35)
    if view.adc_bits is None:
        return
    adc_levels = 1 << view.adc_bits
    adc_max = adc_levels - 1
    for value in (*range(0, adc_levels, adc_levels // 4), adc_max):
        y = bottom - round((bottom - top) * value / adc_max)
        cv2.line(image, (left, y), (right, y), (62, 70, 80), 1)
        label(image, f"{value:>3}", 10, y + 4, 0.35)
    if view.baseline is not None:
        baseline_y = bottom - round((bottom - top) * float(view.baseline[selected]) / adc_max)
        cv2.line(image, (left, baseline_y), (right, baseline_y), (56, 160, 240), 1, cv2.LINE_AA)
        label(image, "Baseline", right - 62, 451, 0.35, (56, 160, 240))
    if view.history:
        points = np.asarray(
            [
                (left + round((right - left) * (1 - (now - stamp) / HISTORY_SECONDS)),
                 bottom - round((bottom - top) * int(frame[selected]) / adc_max))
                for stamp, frame in view.history
            ],
            dtype=np.int32,
        )
        np.clip(points[:, 0], left, right, out=points[:, 0])
        cv2.polylines(image, [points], False, (200, 222, 90), 1, cv2.LINE_AA)
        cv2.circle(image, tuple(points[-1]), 2, (200, 222, 90), -1)


def draw_reads(image, recent_reads):
    label(image, "Last 10 reads (newest first)", 512, 451)
    columns = (
        (512, "Read"),
        (557, "Received / Req"),
        (664, "Missing B"),
        (740, "Frames"),
        (793, "Tail need"),
        (865, "Read ms"),
        (936, "Timeout"),
    )
    for x, title in columns:
        label(image, title, x, 473, 0.38)
    for index, result in enumerate(reversed(recent_reads), start=1):
        values = (
            "Latest" if index == 1 else str(index),
            f"{result.received} / {result.requested}",
            str(result.shortfall),
            str(result.frames),
            result.tail_status,
            f"{result.elapsed * 1000:.2f}",
            "Yes" if result.timed_out else "No",
        )
        for (x, _), value in zip(columns, values):
            label(image, value, x, 473 + index * 16, 0.37)


def render_diagnostics(view, selected, now, rates, recording=None, save_pending=False, record_status=""):
    image = np.full((PANEL_HEIGHT, PANEL_WIDTH, 3), (30, 35, 43), dtype=np.uint8)
    if view.adc_bits is None:
        lengths = " / ".join(f"{size} B" for size in ADC_FRAME_BYTES.values())
        progress = f"Detecting {lengths} frames"
    elif view.baseline is not None:
        progress = rates
    elif view.frame_number == 0 and view.framing.boundary_errors:
        progress = f"No valid {view.framing.frame_bytes} B frames yet. Check --adc-bits."
    elif view.frame_number < CALIBRATION_SKIP_FRAMES:
        progress = f"Warm-up {view.frame_number}/{CALIBRATION_SKIP_FRAMES}"
    else:
        sampled = view.frame_number - CALIBRATION_SKIP_FRAMES
        progress = f"Calibrating {sampled}/{CALIBRATION_SAMPLE_FRAMES}"
    adc_range = "" if view.adc_bits is None else f"   0-{(1 << view.adc_bits) - 1} counts"
    label(image, f"Raw ADC{adc_range}", GRID_X, 24, 0.56)
    if view.error:
        label(image, f"Serial error: {view.error}"[:100], 290, 24, 0.45, (94, 126, 252))
    else:
        label(image, progress, 290, 24, 0.45)

    raw_text, baseline_text, delta_text = "-", "-", "-"
    if view.raw is not None:
        raw_text = str(int(view.raw[selected]))
        if view.baseline is not None:
            baseline = float(view.baseline[selected])
            baseline_text = f"{baseline:.1f}"
            delta_text = f"{int(raw_text) - baseline:+.1f}"
    label(
        image,
        f"Selected r{selected[0]} c{selected[1]}    Raw {raw_text}    "
        f"Baseline {baseline_text}    Delta {delta_text}",
        GRID_X, 48,
    )
    for all_points, title, (left, top, right, bottom) in RECORD_BUTTONS:
        active = recording is not None and (recording.point is None) == all_points
        if active:
            title = "Save CSV" if save_pending else "Recording"
        enabled = view.adc_bits is not None and (recording is None or (active and save_pending))
        color = (109, 103, 44) if enabled else (62, 70, 80)
        cv2.rectangle(image, (left, top), (right, bottom), color, -1)
        label(image, title, left + 14, top + 20)
    if record_status:
        label(image, record_status, 480, 48)
    draw_grid(image, view.raw, selected, view.adc_bits)
    draw_history(image, view, selected, now)
    draw_reads(image, view.recent_reads)
    framing = view.framing
    label(image, f"Boundary {framing.boundary_errors}   Short {framing.short_lengths} "
          f"{framing.short_one_byte}/{framing.short_two_bytes}   "
          f"Discarded {framing.discarded_bytes} B", 512, 649, 0.38)
    return image


def run_display(acquisition):
    selected = (0, 0)
    recording = None
    save_pending = False
    record_status = ""

    def handle_click(event, x, y, _flags, _param):
        nonlocal selected, recording, save_pending
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        for all_points, _, (left, top, right, bottom) in RECORD_BUTTONS:
            if left <= x <= right and top <= y <= bottom:
                if recording is None:
                    point = None if all_points else selected
                    recording = acquisition.start_recording(point, time.perf_counter())
                elif save_pending and (recording.point is None) == all_points:
                    save_pending = False
                return
        point = grid_point(x, y)
        if point is not None:
            selected = point

    cv2.namedWindow(HEATMAP_WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(HEATMAP_WINDOW, COLS * 30, ROWS * 30)
    # Native image coordinates match the clickable cells in this window.
    cv2.namedWindow(DIAGNOSTICS_WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(DIAGNOSTICS_WINDOW, handle_click)
    empty = np.zeros((ROWS, COLS), dtype=np.uint8)
    cv2.imshow(HEATMAP_WINDOW, cv2.applyColorMap(empty, cv2.COLORMAP_VIRIDIS))
    next_refresh = 0.0
    last_drawn = 0
    displayed_frames = 0
    rates = "Collecting frame-rate statistics"

    while True:
        now = time.perf_counter()
        if now >= next_refresh:
            next_refresh = now + 1 / DISPLAY_HZ
            view = acquisition.snapshot(now)
            interval = acquisition.take_interval(now)
            if interval is not None:
                seconds, frames, reads = interval
                rates = f"Parsed {frames / seconds:.1f} FPS     Displayed {displayed_frames / seconds:.1f} FPS"
                timeout_pct = 100 * sum(item.timed_out for item in reads) / len(reads) if reads else 0
                mean_bytes = sum(item.received for item in reads) / len(reads) if reads else 0
                p95_ms = np.percentile([item.elapsed for item in reads], 95) * 1000 if reads else 0
                framing = view.framing
                print(f"{rates}     Reads {len(reads)}     Timeouts {timeout_pct:.1f}%     "
                      f"Mean {mean_bytes:.1f} B     Read p95 {p95_ms:.2f} ms     "
                      f"Boundary {framing.boundary_errors}     Short {framing.short_lengths} "
                      f"{framing.short_one_byte}/{framing.short_two_bytes}     "
                      f"Discarded {framing.discarded_bytes} B", flush=True)
                displayed_frames = 0

            if view.normalized is not None and view.frame_number != last_drawn:
                pixels = (view.normalized * 255).astype(np.uint8)
                cv2.imshow(HEATMAP_WINDOW, cv2.applyColorMap(pixels, cv2.COLORMAP_VIRIDIS))
                last_drawn = view.frame_number
                displayed_frames += 1

            if recording is not None and not save_pending:
                outcome = save_recording(acquisition)
                if outcome is not None:
                    saved, record_status = outcome
                    save_pending = not saved
                    if saved:
                        recording = None
                else:
                    point = recording.point
                    target = "all points" if point is None else f"r{point[0]} c{point[1]}"
                    elapsed = min(now - recording.started_at, recording.duration)
                    record_status = f"Recording {target}   {elapsed:.1f}/{recording.duration} s"
            panel = render_diagnostics(view, selected, now, rates, recording, save_pending, record_status)
            cv2.imshow(DIAGNOSTICS_WINDOW, panel)

        key = cv2.waitKey(5) & 0xFF
        if key in (27, ord("q")):
            return
        try:
            if any(cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1
                   for window in (HEATMAP_WINDOW, DIAGNOSTICS_WINDOW)):
                return
        except cv2.error:
            # Some HighGUI backends raise when the user closes a window.
            return


def main():
    parser = argparse.ArgumentParser(description="Display FlexiTac raw ADC and serial diagnostics.")
    parser.add_argument(
        "--adc-bits", type=int, choices=tuple(ADC_FRAME_BYTES),
        help="force the firmware's ADC wire format (default: auto-detect)",
    )
    parser.add_argument(
        "--read-bytes", type=int, default=READ_BYTES,
        help="bytes requested per read (default: %(default)s)",
    )
    parser.add_argument(
        "--timeout-ms", type=float, default=TIMEOUT_MS,
        help="software deadline for each read batch in ms (default: %(default)s)",
    )
    args = parser.parse_args()
    if args.read_bytes <= 0:
        parser.error("--read-bytes must be positive")
    if not math.isfinite(args.timeout_ms) or args.timeout_ms <= 0:
        parser.error("--timeout-ms must be finite and positive")

    acquisition = Acquisition(args.adc_bits)
    stop = threading.Event()
    recording_saved = None
    try:
        with serial.Serial(PORT, BAUD, timeout=0) as port:
            port.reset_input_buffer()
            adc_format = "ADC auto (8/10-bit)" if args.adc_bits is None else (
                f"ADC {args.adc_bits}-bit  {acquisition.parser.frame_bytes} B/frame"
            )
            print(f"{PORT}  {BAUD} baud  {adc_format}  read {args.read_bytes} B  "
                  f"timeout {args.timeout_ms:g} ms (software deadline)", flush=True)
            reader = threading.Thread(
                target=read_serial,
                args=(port, args.read_bytes, args.timeout_ms / 1000, acquisition, stop),
            )
            reader.start()
            try:
                run_display(acquisition)
            finally:
                stop.set()
                while reader.is_alive():
                    port.cancel_read()
                    reader.join(0.05)
                recording_saved = save_recording(acquisition, on_exit=True)
                cv2.destroyAllWindows()
    except serial.SerialException as error:
        print(f"Serial error: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 0
    return int(acquisition.error is not None or (recording_saved is not None and not recording_saved[0]))


if __name__ == "__main__":
    sys.exit(main())
