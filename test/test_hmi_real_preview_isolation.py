"""Slice 3 (2026-12-26) Web HMI isolation tests: zero-motion offline 3D preview vs live-vision flow."""
from __future__ import annotations

import pathlib
import sys
import time

from starlette.testclient import TestClient

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from cs625_hmi.server import create_app  # noqa: E402


def test_real_ui_removed_ambiguous_action_toggle_and_added_explicit_motion_badges():
    app = create_app(source="sim")
    with TestClient(app) as client:
        html = client.get("/").text
        # Confusing top toggle ("3D 预演 | 确认执行") must be GONE
        assert 'id="actionGroup"' not in html
        # Explicit motion-labeled workflow buttons must exist
        assert 'id="btnRealOfflinePreview"' in html
        assert "不动真机" in html
        assert 'id="btnRealPerceivePreview"' in html
        assert "动臂拍照并预演" in html
        assert 'id="btnRealExecPreview"' in html
        assert 'id="rosAdvancedPhases"' in html
        assert 'id="btnRunSelectedPreview"' in html
        assert 'id="btnRunSelectedConfirm"' in html


def test_plan_preview_only_endpoint_never_moves_robot_and_fails_fast_offline():
    app = create_app(source="sim")
    with TestClient(app) as client:
        assert client.post("/api/mode", json={"source": "ros2"}).status_code == 200

        # Offline MoveIt -> fast HTTP 503 (< 2.5 s)
        t0 = time.perf_counter()
        r_off = client.post("/api/mission/plan_preview_only", json={"scope": "load"})
        assert r_off.status_code == 503 and (time.perf_counter() - t0) < 2.5
        assert "MoveIt" in r_off.json()["error"]

        # Verify server source for api_mission_plan_preview_only ONLY builds --plan-only, NEVER --confirm
        srv_src = (REPO_ROOT / "cs625_hmi" / "server.py").read_text(encoding="utf-8")
        start = srv_src.index("async def api_mission_plan_preview_only")
        end = srv_src.index("async def api_mission_perceive_and_preview")
        fn_body = srv_src[start:end]
        assert '"--plan-only"' in fn_body
        assert '"--confirm"' not in fn_body
        assert '"moves_robot": False' in fn_body
