"""UI-V2 Sidecar Endpoints for `.STEP` Unfold (`UP-01`), Sequence Collision (`UP-02`), & Ghost Tool (`UP-03`)."""

from __future__ import annotations

import base64
import binascii
import math
from typing import Any, Dict, List, Literal, Optional

from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, ConfigDict, Field

from machine_sim.builder.step_sheet_unfolder import unfold_step_sheet_metal


class StepUnfoldRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    filename: str = "U_Channel_100x50x3mm.step"
    data_base64: Optional[str] = None
    step_text: Optional[str] = None
    k_factor: float = Field(default=0.44, gt=0.05, lt=0.95)
    v_opening_mm: float = Field(default=24.0, gt=1.0)
    use_din6935: bool = False


class SequenceStepInput(BaseModel):
    model_config = ConfigDict(extra="ignore")

    bend_id: int = Field(ge=1)
    flange_length_mm: float = Field(gt=1.0)
    target_angle_deg: float = Field(default=90.0, gt=15.0, lt=180.0)
    bend_length_mm: float = Field(default=500.0, gt=5.0)
    station_number: int = Field(default=1, ge=1)
    flip_part: bool = False
    side: Literal["front", "rear"] = "rear"


class StationCoverageInput(BaseModel):
    model_config = ConfigDict(extra="ignore")

    station_number: int = Field(ge=1)
    punch_id: str = "BIU-013"
    die_id: str = "OZU-013"
    z_start_mm: float = 0.0
    length_mm: float = Field(default=835.0, gt=5.0)
    horn_clearance_mm: float = Field(default=0.0, ge=0.0)


class SequenceEvaluateRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    part_id: str = "P-BOX-01"
    web_width_mm: float = Field(default=120.0, gt=5.0)
    thickness_mm: float = Field(default=3.0, gt=0.2)
    upper_beam_clearance_mm: float = Field(default=95.0, gt=20.0)
    steps: List[SequenceStepInput] = Field(min_length=1)
    stations: List[StationCoverageInput] = Field(default_factory=list)
    operation: Optional[Literal["SWAP", "MOVE", "FLIP_PART"]] = None
    from_step: Optional[int] = None
    to_step: Optional[int] = None


class ViewportFocusRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    ghost_upper_tool: bool = True
    crease_highlight: bool = True
    camera_preset: str = "TOOLING_FOCUS"


def _apply_reorder(
    steps: List[SequenceStepInput],
    op: Optional[str],
    from_step: Optional[int],
    to_step: Optional[int],
) -> List[SequenceStepInput]:
    ordered = [s.model_copy(deep=True) for s in steps]
    if not op or from_step is None:
        return ordered
    i = from_step - 1
    if i < 0 or i >= len(ordered):
        raise ValueError(f"from_step {from_step} out of range 1..{len(ordered)}")
    if op == "FLIP_PART":
        ordered[i].flip_part = not ordered[i].flip_part
        ordered[i].side = "front" if ordered[i].side == "rear" else "rear"
        return ordered
    if to_step is None:
        raise ValueError("to_step is required for SWAP/MOVE")
    j = to_step - 1
    if j < 0 or j >= len(ordered):
        raise ValueError(f"to_step {to_step} out of range 1..{len(ordered)}")
    if op == "SWAP":
        ordered[i], ordered[j] = ordered[j], ordered[i]
    elif op == "MOVE":
        item = ordered.pop(i)
        ordered.insert(j, item)
    return ordered


def evaluate_multistation_sequence(req: SequenceEvaluateRequest) -> Dict[str, Any]:
    ordered = _apply_reorder(req.steps, req.operation, req.from_step, req.to_step)
    stations_by_num = {st.station_number: st for st in req.stations}
    done_rear_up_mm = 0.0
    done_front_up_mm = 0.0
    done_box_walls = 0
    results: List[Dict[str, Any]] = []
    first_collision = 0

    for idx, stp in enumerate(ordered, start=1):
        station = stations_by_num.get(stp.station_number)
        turn_rad = math.radians(180.0 - stp.target_angle_deg)
        rise_mm = stp.flange_length_mm * math.sin(turn_rad)
        inward_mm = stp.flange_length_mm * max(0.0, -math.cos(turn_rad))
        eff_side = ("front" if stp.side == "rear" else "rear") if stp.flip_part else stp.side

        collision_code: Optional[str] = None
        colliding_el: Optional[str] = None
        if station is not None and stp.bend_length_mm > station.length_mm + 1e-3:
            collision_code = "COLLISION_STATION_TOO_SHORT"
            colliding_el = f"Station#{station.station_number}"
        elif eff_side == "rear" and done_rear_up_mm > req.upper_beam_clearance_mm:
            collision_code = "COLLISION_FLANGE_UPPER_BEAM"
            colliding_el = "E09_upper_ram"
        elif (
            done_box_walls >= 2
            and station is not None
            and station.horn_clearance_mm < 15.0
            and stp.flange_length_mm >= 45.0
        ):
            collision_code = "COLLISION_BOX_EAR_PUNCH_BODY"
            colliding_el = "E14_upper_punch"
        elif inward_mm > 0.5 * req.web_width_mm:
            collision_code = "COLLISION_SELF_OVERLAP"
            colliding_el = "E22_sheet_metal"

        has_col = collision_code is not None
        if has_col and first_collision == 0:
            first_collision = idx

        bg_x = round(
            stp.flange_length_mm + (0.35 * done_front_up_mm if stp.flip_part else 0.0),
            2,
        )
        z_mid = (station.z_start_mm + 0.5 * station.length_mm) if station else 1250.0
        half_b = 0.4 * stp.bend_length_mm
        badge = "ERR" if has_col else "OK"
        results.append(
            {
                "stepNumber": idx,
                "bendId": stp.bend_id,
                "stationNumber": stp.station_number,
                "hasCollision": has_col,
                "collisionCode": collision_code,
                "collidingElement": colliding_el,
                "backgaugeX1Mm": bg_x,
                "backgaugeX2Mm": bg_x,
                "backgaugeRMm": round(12.0 + (4.0 if stp.flip_part else 0.0), 2),
                "fingerZ1Mm": round(max(40.0, z_mid - half_b), 1),
                "fingerZ2Mm": round(z_mid + half_b, 1),
                "partFlipped": stp.flip_part,
                "thumbnailKey": f"STEP_{idx}_B{stp.bend_id}_{badge}",
            }
        )

        if eff_side == "rear":
            done_rear_up_mm = max(done_rear_up_mm, rise_mm)
        else:
            done_front_up_mm = max(done_front_up_mm, rise_mm)
        if stp.bend_length_mm < req.web_width_mm * 1.1:
            done_box_walls += 1

    all_clear = first_collision == 0
    return {
        "ok": True,
        "partId": req.part_id,
        "allStepsClear": all_clear,
        "autoStartPermitted": all_clear,
        "firstCollisionStep": first_collision,
        "steps": results,
    }


def register_pressbrake_v2_routes(
    app: FastAPI,
    *,
    pb_manager: Any,
    sim_subscribers: Any,
) -> None:
    """Attach UI-V2 `G2-U2` and `G2-U3` endpoints to the Pressbrake sidecar app."""

    @app.post("/api/pressbrake/step/unfold")
    def post_step_unfold(req: StepUnfoldRequest) -> Dict[str, Any]:
        raw: bytes
        if req.data_base64:
            try:
                raw = base64.b64decode(req.data_base64, validate=True)
            except (ValueError, binascii.Error) as exc:
                raise HTTPException(status_code=400, detail=f"Invalid base64 STEP: {exc}") from exc
        elif req.step_text:
            raw = req.step_text.encode("latin-1", errors="ignore")
        else:
            raise HTTPException(status_code=400, detail="Missing data_base64 or step_text")
        return unfold_step_sheet_metal(
            raw,
            filename=req.filename,
            k_factor=req.k_factor,
            v_opening_mm=req.v_opening_mm,
            use_din6935=req.use_din6935,
        )

    @app.post("/api/pressbrake/sequence/evaluate")
    def post_sequence_evaluate(req: SequenceEvaluateRequest) -> Dict[str, Any]:
        try:
            return evaluate_multistation_sequence(req)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/pressbrake/machines/{machine_id}/viewport-focus")
    async def post_viewport_focus(machine_id: str, req: ViewportFocusRequest) -> Dict[str, Any]:
        drv = pb_manager.get_driver(machine_id)
        drv.ghost_upper_tool = bool(req.ghost_upper_tool)
        drv.crease_highlight = bool(req.crease_highlight)
        return {
            "ok": True,
            "machineId": machine_id,
            "ghostUpperTool": drv.ghost_upper_tool,
            "creaseHighlight": drv.crease_highlight,
            "cameraPreset": req.camera_preset,
            "activeCreaseHex": "#FF6D00",
            "completedCreaseHex": "#00BFA5",
        }
