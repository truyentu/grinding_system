"""Chặng G2 Sidecar Tests — `GB-02` (.STEP Unfold), `GB-03` (Sequence Collision), `GB-04` (HUD/E22)."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import List, Tuple

import pytest
from fastapi.testclient import TestClient

from machine_sim.pressbrake_sidecar_app import create_pressbrake_sidecar_app

_LOCAL_MACHINES = Path(__file__).resolve().parents[2] / "machines"
MACHINES_DIR = _LOCAL_MACHINES if _LOCAL_MACHINES.is_dir() else Path(__file__).resolve().parents[3] / "artifacts" / "sim-engine" / "machines"


def _build_extruded_poly_step(
    poly_xy: List[Tuple[float, float]],
    extrude_z_mm: float,
    cyl_radii_hint: Tuple[float, ...] = (),
) -> str:
    """Emit a valid ISO-10303-21 AP214 extruded `MANIFOLD_SOLID_BREP` STEP document in mm."""
    lines: List[str] = [
        "ISO-10303-21;",
        "HEADER;",
        "FILE_DESCRIPTION(('Pressbrake Sheet Metal Test'),'2;1');",
        "FILE_NAME('U_Channel_100x50x3mm.step','2026-12-06T00:00:00',('PB'),('PB'),'PB','PB','');",
        "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));",
        "ENDSEC;",
        "DATA;",
        "#1 = APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#2);",
        "#2 = APPLICATION_CONTEXT('core data for automotive mechanical design processes');",
        "#3 = SHAPE_DEFINITION_REPRESENTATION(#4,#10);",
        "#4 = PRODUCT_DEFINITION_SHAPE('','',#5);",
        "#5 = PRODUCT_DEFINITION('design','',#6,#9);",
        "#6 = PRODUCT_DEFINITION_FORMATION('','',#7);",
        "#7 = PRODUCT('Part','Part','',(#8));",
        "#8 = PRODUCT_CONTEXT('',#2,'mechanical');",
        "#9 = PRODUCT_DEFINITION_CONTEXT('part definition',#2,'design');",
        "#10 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#20),#11);",
        "#11 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#15)) "
        "GLOBAL_UNIT_ASSIGNED_CONTEXT((#12,#13,#14)) REPRESENTATION_CONTEXT('Context3D','3D') );",
        "#12 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );",
        "#13 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );",
        "#14 = ( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );",
        "#15 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-05),#12,'distance_accuracy_value','');",
    ]
    eid = 30

    def add(expr: str) -> int:
        nonlocal eid
        eid += 1
        lines.append(f"#{eid} = {expr};")
        return eid

    n = len(poly_xy)
    bot_pts = [add(f"CARTESIAN_POINT('',({x:.6f},{y:.6f},0.0))") for x, y in poly_xy]
    top_pts = [add(f"CARTESIAN_POINT('',({x:.6f},{y:.6f},{extrude_z_mm:.6f}))") for x, y in poly_xy]
    bot_v = [add(f"VERTEX_POINT('',#{p})") for p in bot_pts]
    top_v = [add(f"VERTEX_POINT('',#{p})") for p in top_pts]
    dir_z = add("DIRECTION('',(0.,0.,1.))")
    dir_nz = add("DIRECTION('',(0.,0.,-1.))")
    dir_x = add("DIRECTION('',(1.,0.,0.))")

    def make_edge(v1: int, v2: int, p1: Tuple[float, float, float], d: Tuple[float, float, float]) -> int:
        cp = add(f"CARTESIAN_POINT('',({p1[0]:.6f},{p1[1]:.6f},{p1[2]:.6f}))")
        dr = add(f"DIRECTION('',({d[0]:.6f},{d[1]:.6f},{d[2]:.6f}))")
        vc = add(f"VECTOR('',#{dr},1.)")
        ln = add(f"LINE('',#{cp},#{vc})")
        return add(f"EDGE_CURVE('',#{v1},#{v2},#{ln},.T.)")

    bot_edges, top_edges, vert_edges = [], [], []
    for i in range(n):
        x0, y0 = poly_xy[i]
        x1, y1 = poly_xy[(i + 1) % n]
        dx, dy = x1 - x0, y1 - y0
        seg_l = math.hypot(dx, dy)
        ux, uy = dx / seg_l, dy / seg_l
        bot_edges.append(make_edge(bot_v[i], bot_v[(i + 1) % n], (x0, y0, 0.0), (ux, uy, 0.0)))
        top_edges.append(make_edge(top_v[i], top_v[(i + 1) % n], (x0, y0, extrude_z_mm), (ux, uy, 0.0)))
        vert_edges.append(make_edge(bot_v[i], top_v[i], (x0, y0, 0.0), (0.0, 0.0, 1.0)))

    faces: List[int] = []
    for i in range(n):
        j = (i + 1) % n
        x0, y0 = poly_xy[i]
        dx, dy = poly_xy[j][0] - x0, poly_xy[j][1] - y0
        seg_l = math.hypot(dx, dy)
        oe1 = add(f"ORIENTED_EDGE('',*,*,#{bot_edges[i]},.T.)")
        oe2 = add(f"ORIENTED_EDGE('',*,*,#{vert_edges[j]},.T.)")
        oe3 = add(f"ORIENTED_EDGE('',*,*,#{top_edges[i]},.F.)")
        oe4 = add(f"ORIENTED_EDGE('',*,*,#{vert_edges[i]},.F.)")
        el_id = add(f"EDGE_LOOP('',(#{oe1},#{oe2},#{oe3},#{oe4}))")
        fb = add(f"FACE_OUTER_BOUND('',#{el_id},.T.)")
        p_org = add(f"CARTESIAN_POINT('',({x0:.6f},{y0:.6f},0.0))")
        d_n = add(f"DIRECTION('',({dy / seg_l:.6f},{-dx / seg_l:.6f},0.0))")
        ax = add(f"AXIS2_PLACEMENT_3D('',#{p_org},#{d_n},#{dir_z})")
        pl_id = add(f"PLANE('',#{ax})")
        faces.append(add(f"ADVANCED_FACE('',(#{fb}),#{pl_id},.T.)"))

    bot_oes = [add(f"ORIENTED_EDGE('',*,*,#{bot_edges[i]},.F.)") for i in reversed(range(n))]
    bot_el = add(f"EDGE_LOOP('',({','.join(f'#{o}' for o in bot_oes)}))")
    bot_fb = add(f"FACE_OUTER_BOUND('',#{bot_el},.T.)")
    bot_ax = add(f"AXIS2_PLACEMENT_3D('',#{bot_pts[0]},#{dir_nz},#{dir_x})")
    bot_pl = add(f"PLANE('',#{bot_ax})")
    faces.append(add(f"ADVANCED_FACE('',(#{bot_fb}),#{bot_pl},.T.)"))

    top_oes = [add(f"ORIENTED_EDGE('',*,*,#{top_edges[i]},.T.)") for i in range(n)]
    top_el = add(f"EDGE_LOOP('',({','.join(f'#{o}' for o in top_oes)}))")
    top_fb = add(f"FACE_OUTER_BOUND('',#{top_el},.T.)")
    top_ax = add(f"AXIS2_PLACEMENT_3D('',#{top_pts[0]},#{dir_z},#{dir_x})")
    top_pl = add(f"PLANE('',#{top_ax})")
    faces.append(add(f"ADVANCED_FACE('',(#{top_fb}),#{top_pl},.T.)"))

    for r_val in cyl_radii_hint:
        c_ax = add(f"AXIS2_PLACEMENT_3D('',#{bot_pts[0]},#{dir_z},#{dir_x})")
        add(f"CYLINDRICAL_SURFACE('bend_fillet',#{c_ax},{r_val:.6f})")

    shell = add(f"CLOSED_SHELL('',({','.join(f'#{f}' for f in faces)}))")
    lines.append(f"#20 = MANIFOLD_SOLID_BREP('SheetPart',#{shell});\nENDSEC;\nEND-ISO-10303-21;\n")
    return "\n".join(lines)


def _u_channel_100x50x3_step() -> str:
    pts: List[Tuple[float, float]] = [(-50.0, 50.0)]
    for k in range(9):
        ang = math.pi + (0.5 * math.pi) * (k / 8.0)
        pts.append((-45.0 + 5.0 * math.cos(ang), 5.0 + 5.0 * math.sin(ang)))
    for k in range(9):
        ang = 1.5 * math.pi + (0.5 * math.pi) * (k / 8.0)
        pts.append((45.0 + 5.0 * math.cos(ang), 5.0 + 5.0 * math.sin(ang)))
    pts.extend([(50.0, 50.0), (47.0, 50.0)])
    for k in range(9):
        ang = 2.0 * math.pi - (0.5 * math.pi) * (k / 8.0)
        pts.append((45.0 + 2.0 * math.cos(ang), 5.0 + 2.0 * math.sin(ang)))
    for k in range(9):
        ang = 1.5 * math.pi - (0.5 * math.pi) * (k / 8.0)
        pts.append((-45.0 + 2.0 * math.cos(ang), 5.0 + 2.0 * math.sin(ang)))
    pts.append((-47.0, 50.0))
    return _build_extruded_poly_step(pts, extrude_z_mm=200.0, cyl_radii_hint=(2.0, 5.0))


def test_gb04_play_oneshot_updates_hud_subphase_and_committed_bends() -> None:
    app = create_pressbrake_sidecar_app(machines_dir=MACHINES_DIR)
    client = TestClient(app)

    smpl = MACHINES_DIR / "electric_servo_pressbrake_7axis" / "sample_program.json"
    prog = json.loads(smpl.read_text("utf-8"))
    b0 = dict(prog["part"]["bends"][0], bendIndex=1, backgaugeXMm=35.0, flipPart=True)
    prog["part"]["bends"] = [b0, dict(b0, bendIndex=2), dict(b0, bendIndex=3, backgaugeXMm=120.0, flipPart=False)]
    r = client.post("/api/machines/electric_servo_pressbrake_7axis/program", json=prog)
    assert r.status_code == 200
    total_frames = r.json()["total_frames"]

    with client.websocket_connect("/ws/sim?machine_id=electric_servo_pressbrake_7axis") as ws:
        _ = ws.receive_json()
        ws.send_json({"cmd": "play", "fps": 120})
        completed_frames = []
        for _ in range(total_frames + 40):
            msg = ws.receive()
            if "text" in msg and msg["text"]:
                fj = json.loads(msg["text"])
                if fj.get("cycle_phase") == "Completed":
                    completed_frames.append(fj)
                if fj.get("frame_index") == total_frames - 1 or fj.get("has_fatal_crash"):
                    break
        assert len(completed_frames) >= 1
        ps1 = completed_frames[0]["pressbrake_state"]
        assert ps1["sub_phase"] != "None" and ps1["active_bend_index"] == 1
        assert len(ps1["committed_bends"]) == 1
        assert len(completed_frames[-1]["pressbrake_state"]["committed_bends"]) == len(completed_frames)


def test_gb02_step_unfold_u_channel_and_reject_non_sheet_metal() -> None:
    app = create_pressbrake_sidecar_app(machines_dir=MACHINES_DIR)
    client = TestClient(app)

    resp = client.post(
        "/api/pressbrake/step/unfold",
        json={"filename": "U_Channel_100x50x3mm.step", "step_text": _u_channel_100x50x3_step(), "k_factor": 0.44},
    )
    assert resp.status_code == 200
    data = resp.json()
    assert data["ok"] is True and data["thickness_mm"] == pytest.approx(3.0, abs=0.05)
    assert len(data["bends"]) == 2
    for b in data["bends"]:
        assert b["bendAngleDeg"] == pytest.approx(90.0, abs=0.05)
        assert b["innerRadiusMm"] == pytest.approx(2.0, abs=0.02)

    expected_flat = 180.0 + 2.0 * (0.5 * math.pi) * (2.0 + 0.44 * 3.0)
    assert data["flat_length_mm"] == pytest.approx(expected_flat, abs=0.05)
    assert data["mesh_face_count"] > 20

    solid_block = _build_extruded_poly_step([(0.0, 0.0), (80.0, 0.0), (80.0, 60.0), (0.0, 60.0)], extrude_z_mm=40.0)
    bad = client.post("/api/pressbrake/step/unfold", json={"filename": "SolidBlock.step", "step_text": solid_block}).json()
    assert bad["ok"] is False and bad["error_code"] == "ERR_NON_SHEET_METAL"

    ang = math.radians(135.0)
    c, s = math.cos(ang), math.sin(ang)
    p2x, p2y = 80.0 + 60.0 * c, 60.0 * s
    poly_acute = [(0.0, -1.0), (82.414214, -1.0), (p2x + s, p2y - c), (p2x - s, p2y + c), (77.585786, 1.0), (0.0, 1.0)]
    acute = client.post(
        "/api/pressbrake/step/unfold",
        json={"filename": "Acute45_PinchGuard.step", "step_text": _build_extruded_poly_step(poly_acute, 150.0, (2.0, 4.0))},
    ).json()
    assert acute["ok"] is True and len(acute["bends"]) == 1
    assert acute["bends"][0]["bendAngleDeg"] == pytest.approx(45.0, abs=0.05)

    poly_c = [(-60, 0), (60, 0), (60, 50), (35, 50), (35, 48), (58, 48), (58, 2), (-58, 2), (-58, 48), (-35, 48), (-35, 50), (-60, 50)]
    ret_c = client.post(
        "/api/pressbrake/step/unfold",
        json={"filename": "Return_C_Channel.step", "step_text": _build_extruded_poly_step(poly_c, 200.0, (2.0, 4.0))},
    ).json()
    assert ret_c["ok"] is True and len(ret_c["bends"]) == 4
    assert all(abs(b["bendAngleDeg"] - 90.0) <= 0.05 and b["direction"] == "UP" for b in ret_c["bends"])


def test_gb03_sequence_collision_swap_and_up03_viewport_focus() -> None:
    app = create_pressbrake_sidecar_app(machines_dir=MACHINES_DIR)
    client = TestClient(app)
    payload = {
        "part_id": "P-BOX-4",
        "web_width_mm": 120.0,
        "thickness_mm": 3.0,
        "upper_beam_clearance_mm": 90.0,
        "stations": [{"station_number": 1, "z_start_mm": 400.0, "length_mm": 835.0, "horn_clearance_mm": 25.0}],
        "steps": [
            {"bend_id": 1, "flange_length_mm": 40.0, "target_angle_deg": 90.0, "bend_length_mm": 300.0, "side": "front"},
            {"bend_id": 2, "flange_length_mm": 115.0, "target_angle_deg": 90.0, "bend_length_mm": 300.0, "side": "rear"},
            {"bend_id": 3, "flange_length_mm": 45.0, "target_angle_deg": 90.0, "bend_length_mm": 300.0, "side": "rear"},
        ],
    }
    before = client.post("/api/pressbrake/sequence/evaluate", json=payload).json()
    assert before["allStepsClear"] is False and before["autoStartPermitted"] is False
    assert before["firstCollisionStep"] == 3 and before["steps"][2]["hasCollision"] is True

    after = client.post("/api/pressbrake/sequence/evaluate", json=dict(payload, operation="SWAP", from_step=2, to_step=3)).json()
    assert after["allStepsClear"] is True and after["autoStartPermitted"] is True
    assert all(not s["hasCollision"] for s in after["steps"])

    focus = client.post(
        "/api/pressbrake/machines/electric_servo_pressbrake_7axis/viewport-focus",
        json={"ghost_upper_tool": True, "crease_highlight": True, "camera_preset": "TOOLING_FOCUS"},
    ).json()
    assert focus["ok"] is True and focus["ghostUpperTool"] is True
    assert focus["activeCreaseHex"] == "#FF6D00" and focus["completedCreaseHex"] == "#00BFA5"
