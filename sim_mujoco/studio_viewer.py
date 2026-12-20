#!/usr/bin/env python3
"""Interactive MuJoCo 4.1 Studio Web Viewer for CS625 unified cell.

Launches `mujoco.studio.launch_web` (or passive viewer) so the user can inspect the
1:1 CS625 arm, stepped L-profile fingers, open D-handle 9.85 kg optical module,
444.6 mm wedge slot fixture, wrist RGB-D frustum, and live KWR75 wrench HUD directly
in the browser or Antigravity side pane.
"""

from __future__ import annotations

import argparse
import pathlib
import sys
import time

import mujoco
import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.force_control_core import KWR75WrenchProcessor, PivotAdmittanceController
from sim_mujoco.ik_trajectory import solve_site_ik


def export_cell_mjcf(out_xml: pathlib.Path) -> pathlib.Path:
    """Compile and export canonical MJCF XML snapshot of the CS625 cell for Studio/audit inspection."""
    cell = CS625MuJoCoCell()
    try:
        out_xml.parent.mkdir(parents=True, exist_ok=True)
        xml_str = cell.spec.to_xml()
        out_xml.write_text(xml_str, encoding="utf-8")
        return out_xml
    finally:
        cell.close()


def launch_studio_session(*, port: int = 8765, demo: str = "idle", duration_s: float = 0.0) -> int:
    from mujoco.studio import launch_web, viewer_protocol

    cell = CS625MuJoCoCell()
    try:
        if demo == "insert":
            setup = cell.setup_grasped_at_pre_insert(entry_tilt_deg=-10.0)
            ft = KWR75WrenchProcessor(carrying_workpiece=True)
            ft.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())
            ctrl = PivotAdmittanceController(
                slot_origin_pos=setup["slot_pos_est"],
                slot_origin_rot=setup["slot_rot_est"],
                pre_insert_tcp_pos=setup["start_tcp_pos"],
                straighten_tcp_pos=setup["straighten_tcp_pos"],
                straighten_tcp_rot=setup["straighten_tcp_rot"],
                tcp_to_pivot_m=setup["tcp_to_pivot_m"],
            )
            q_cur = cell.get_arm_joints()
        else:
            ctrl = None
            ft = None
            q_cur = cell.get_arm_joints()

        cfg = viewer_protocol.ViewerConfig(
            title="CS625 Studio Viewer",
            gfx="web",
            http_port=port,
            private=True,
            open_browser=False,
        )
        handle = launch_web.launch(cfg)
        handle.set_model(cell.model, data=cell.data)
        print(f"[studio_viewer] MuJoCo Studio Web running on http://127.0.0.1:{port} (demo={demo})", flush=True)
        t0 = time.monotonic()
        ctrl_dt = 0.02
        substeps = max(1, int(round(ctrl_dt / cell.dt)))
        try:
            while handle.is_running():
                if ctrl is not None and ft is not None:
                    R_ft = cell.get_ft_site_rot()
                    ext = ft.process(cell.read_kwr75_raw(), R_ft)
                    out = ctrl.step(ext, R_ft, ctrl_dt)
                    if not out.done:
                        ik = solve_site_ik(cell.model, out.target_tcp_pos, out.target_tcp_rot, q_init=q_cur, max_iter=20)
                        if ik.success:
                            q_cur = ik.q
                            cell.data.ctrl[cell.arm_act_idx] = q_cur
                    cell.step_physics(substeps)
                else:
                    cell.step_physics(substeps)
                handle.sync(cell.model, cell.data)
                time.sleep(ctrl_dt)
                if duration_s > 0.0 and (time.monotonic() - t0) >= duration_s:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            handle.close()
        return 0
    finally:
        cell.close()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="MuJoCo 4.1 Studio Web Viewer for CS625")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--demo", choices=("idle", "insert"), default="idle")
    ap.add_argument("--export-xml", type=str, default="", help="Export compiled MJCF XML and exit")
    ap.add_argument("--duration-s", type=float, default=0.0, help="Auto-close after N seconds (0=forever)")
    args = ap.parse_args(argv)

    if args.export_xml:
        p = export_cell_mjcf(pathlib.Path(args.export_xml))
        print(f"[studio_viewer] Exported MJCF -> {p}")
        return 0

    return launch_studio_session(port=args.port, demo=args.demo, duration_s=args.duration_s)


if __name__ == "__main__":
    raise SystemExit(main())
