"""Mode C Blackbox `.jsonl` Replay Controller (`M4-U3` §2.3 & `BlackboxFlightRecorder.cs`).

Reads `.jsonl` flight recordings produced by `BlackboxFlightRecorder.cs` (PascalCase keys
and empty-flush metadata records like `{"eventKind": "...", "utc": "...", "frameCount": 0}`),
and drives `PressbrakeTelemetryDriver` in `motion_source_mode="REPLAY_JSONL"` with
`play | pause | seek | step | speed | jump_to_fault` controls, `sourceMonoMs`-paced
playback stepping, and binary mesh propagation for `/ws/sim` broadcast.
"""

from __future__ import annotations

import json
import threading
from pathlib import Path
from typing import Any, Dict, List, Literal, Optional, Tuple, Union

from machine_sim.drivers.pressbrake_telemetry import (
    PressbrakeTelemetryDriver,
    TelemetryFrame,
)

ReplayAction = Literal["play", "pause", "seek", "step", "speed", "jump_to_fault"]


def _is_blackbox_metadata_record(obj: Dict[str, Any]) -> bool:
    """Detect non-telemetry blackbox header/empty-flush records from `BlackboxFlightRecorder.cs`."""
    has_axes = ("axes" in obj) or ("Axes" in obj)
    if has_axes:
        return False
    return any(
        k in obj
        for k in ("eventKind", "EventKind", "frameCount", "FrameCount", "utc", "Utc")
    )


def _is_fault_frame(tf: TelemetryFrame) -> bool:
    if tf.cyclePhase in ("FaultStopped", "Faulted"):
        return True
    if tf.safetyStoLatched:
        return True
    if tf.activeFaultCodes:
        return True
    if tf.pedal == "EmergencyStop":
        return True
    return False


class PressbrakeJsonlReplayController:
    """Thread-safe blackbox `.jsonl` replay engine for forensic Digital Twin playback."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.frames: List[TelemetryFrame] = []
        self.metadata_records: List[Dict[str, Any]] = []
        self.fault_indices: List[int] = []
        self.cursor: int = -1
        self.playing: bool = False
        self.speed: float = 1.0
        self.source_label: str = ""

    def load_jsonl_file(self, path: Union[str, Path]) -> Dict[str, Any]:
        p = Path(path)
        text = p.read_text(encoding="utf-8")
        return self.load_jsonl_text(text, source_label=p.name)

    def load_jsonl_text(self, jsonl_text: str, *, source_label: str = "inline.jsonl") -> Dict[str, Any]:
        parsed_frames: List[TelemetryFrame] = []
        parsed_meta: List[Dict[str, Any]] = []
        fault_idx: List[int] = []

        for line_no, raw_line in enumerate(jsonl_text.splitlines(), start=1):
            stripped = raw_line.strip()
            if not stripped:
                continue
            try:
                obj = json.loads(stripped)
            except json.JSONDecodeError as exc:
                raise ValueError(f"Invalid JSON at line {line_no}: {exc}") from exc
            if not isinstance(obj, dict):
                continue
            if _is_blackbox_metadata_record(obj):
                parsed_meta.append(obj)
                continue
            tf = TelemetryFrame.model_validate(obj)
            if _is_fault_frame(tf):
                fault_idx.append(len(parsed_frames))
            parsed_frames.append(tf)

        with self._lock:
            self.frames = parsed_frames
            self.metadata_records = parsed_meta
            self.fault_indices = fault_idx
            self.cursor = -1
            self.playing = False
            self.source_label = source_label
            return self._status_unlocked()

    def _status_unlocked(self) -> Dict[str, Any]:
        return {
            "source_label": self.source_label,
            "frame_count": len(self.frames),
            "metadata_count": len(self.metadata_records),
            "fault_indices": list(self.fault_indices),
            "cursor": self.cursor,
            "playing": self.playing,
            "speed": round(float(self.speed), 3),
        }

    def status(self) -> Dict[str, Any]:
        with self._lock:
            return self._status_unlocked()

    def compute_delay_after_cursor_s(self) -> Optional[float]:
        """Compute inter-frame delay in seconds from `sourceMonoMs` scaled by `speed`."""
        with self._lock:
            n = len(self.frames)
            if not self.playing or n == 0 or self.cursor < 0 or self.cursor >= n - 1:
                return None
            curr_ms = int(self.frames[self.cursor].sourceMonoMs)
            nxt_ms = int(self.frames[self.cursor + 1].sourceMonoMs)
            delta_ms = nxt_ms - curr_ms
            if delta_ms <= 0:
                delta_ms = 16  # default ~60 Hz cadence when timestamps equal/non-monotonic
            delay_s = (delta_ms / 1000.0) / max(0.05, float(self.speed))
            return max(0.002, min(1.0, delay_s))

    def step_play_tick(
        self,
        driver: PressbrakeTelemetryDriver,
    ) -> Tuple[Optional[Dict[str, Any]], Optional[bytes], Optional[float]]:
        """Advance playback by 1 frame during `play`; returns `(sim_frame, mesh_bytes, next_delay_s)`."""
        with self._lock:
            n = len(self.frames)
            if not self.playing or n == 0:
                return None, None, None
            nxt_idx = self.cursor + 1
            if nxt_idx >= n:
                self.playing = False
                return None, None, None
            self.cursor = nxt_idx
            tf = self.frames[nxt_idx]
            cur_cursor = self.cursor
            total = n
            if cur_cursor < n - 1:
                delta_ms = int(self.frames[cur_cursor + 1].sourceMonoMs) - int(tf.sourceMonoMs)
                if delta_ms <= 0:
                    delta_ms = 16
                next_delay: Optional[float] = max(
                    0.002, min(1.0, (delta_ms / 1000.0) / max(0.05, float(self.speed)))
                )
            else:
                self.playing = False
                next_delay = None

        sim_frame, mesh_bytes = driver.ingest_telemetry(tf, motion_source_mode="REPLAY_JSONL")
        sim_frame["total_frames"] = total
        sim_frame["frame_index"] = cur_cursor
        return sim_frame, mesh_bytes, next_delay

    def control_with_mesh(
        self,
        action: ReplayAction,
        *,
        driver: Optional[PressbrakeTelemetryDriver] = None,
        index: Optional[int] = None,
        delta: int = 1,
        multiplier: float = 1.0,
    ) -> Tuple[Dict[str, Any], Optional[bytes]]:
        """Execute replay transport command and also return any updated `0x01` binary mesh."""
        eval_frame: Optional[TelemetryFrame] = None
        with self._lock:
            n = len(self.frames)
            if action == "play":
                self.playing = n > 0
                if self.playing:
                    if self.cursor < 0 or self.cursor >= n - 1:
                        self.cursor = 0
                    eval_frame = self.frames[self.cursor]
            elif action == "pause":
                self.playing = False
            elif action == "speed":
                self.speed = max(0.05, min(16.0, float(multiplier)))
            elif action == "seek":
                self.playing = False
                if n > 0:
                    target = 0 if index is None else int(index)
                    self.cursor = max(0, min(n - 1, target))
                    eval_frame = self.frames[self.cursor]
            elif action == "step":
                self.playing = False
                if n > 0:
                    step_d = int(delta)
                    if self.cursor < 0:
                        self.cursor = 0 if step_d >= 0 else n - 1
                    else:
                        self.cursor = max(0, min(n - 1, self.cursor + step_d))
                    eval_frame = self.frames[self.cursor]
            elif action == "jump_to_fault":
                self.playing = False
                if self.fault_indices:
                    nxt = next((fi for fi in self.fault_indices if fi > self.cursor), None)
                    self.cursor = nxt if nxt is not None else self.fault_indices[0]
                    eval_frame = self.frames[self.cursor]
            else:
                raise ValueError(f"Unsupported replay action '{action}'")

            result = self._status_unlocked()

        mesh_bytes: Optional[bytes] = None
        if eval_frame is not None and driver is not None:
            sim_frame, mesh_bytes = driver.ingest_telemetry(
                eval_frame,
                motion_source_mode="REPLAY_JSONL",
            )
            sim_frame["total_frames"] = len(self.frames)
            sim_frame["frame_index"] = result["cursor"]
            result["sim_frame"] = sim_frame
            result["mesh_updated"] = mesh_bytes is not None

        return result, mesh_bytes

    def control(
        self,
        action: ReplayAction,
        *,
        driver: Optional[PressbrakeTelemetryDriver] = None,
        index: Optional[int] = None,
        delta: int = 1,
        multiplier: float = 1.0,
    ) -> Dict[str, Any]:
        """Execute replay transport command (`play|pause|seek|step|speed|jump_to_fault`)."""
        result, _ = self.control_with_mesh(
            action,
            driver=driver,
            index=index,
            delta=delta,
            multiplier=multiplier,
        )
        return result
