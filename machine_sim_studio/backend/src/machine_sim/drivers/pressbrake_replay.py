"""Mode C Blackbox `.jsonl` Replay Controller (`M4-U3` §2.3 & `BlackboxFlightRecorder.cs`).

Reads `.jsonl` flight recordings produced by `BlackboxFlightRecorder.cs` (PascalCase keys
and empty-flush metadata records like `{"eventKind": "...", "utc": "...", "frameCount": 0}`),
and drives `PressbrakeTelemetryDriver` in `motion_source_mode="REPLAY_JSONL"` with
`play | pause | seek | step | speed | jump_to_fault` controls.
"""

from __future__ import annotations

import json
import threading
from pathlib import Path
from typing import Any, Dict, List, Literal, Optional, Union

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
        eval_frame: Optional[TelemetryFrame] = None
        with self._lock:
            n = len(self.frames)
            if action == "play":
                self.playing = n > 0
                if self.cursor < 0 and n > 0:
                    self.cursor = 0
                    eval_frame = self.frames[0]
            elif action == "pause":
                self.playing = False
            elif action == "speed":
                self.speed = max(0.05, min(16.0, float(multiplier)))
            elif action == "seek":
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

        if eval_frame is not None and driver is not None:
            sim_frame, mesh_bytes = driver.ingest_telemetry(
                eval_frame,
                motion_source_mode="REPLAY_JSONL",
            )
            sim_frame["total_frames"] = len(self.frames)
            sim_frame["frame_index"] = result["cursor"]
            result["sim_frame"] = sim_frame
            result["mesh_updated"] = mesh_bytes is not None

        return result
