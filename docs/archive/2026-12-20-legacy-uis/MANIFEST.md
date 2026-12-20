# Archive Manifest: Legacy 5 Fragmented UIs (2026-12-20)

Replaced by the unified Web Industrial HMI (`cs625_hmi/`, port `:7800`) featuring Light Industrial Instrument & Dark Slate SCADA themes, strict 4-tier typography, persistent top four-gate interlock & STOP bar, 60 fps Canvas KWR75 oscilloscopes, unloaded hand-guiding Dead-Man console, loaded 9.85 kg gripper hard interlocks, Dual-Camera NBV panel, and embedded MuJoCo 4.1 Studio digital twin.

## Archived Scripts (originally in `scripts/`)
- `cs625_panel.py` — legacy PyQt5 dual-mode panel
- `cs625_ui.py` — legacy PyQt5 six-mode dashboard
- `force_control_panel.py` — standalone read-only force control monitor
- `ft_page.py` — standalone HTTP KWR75 page (port 7810)
- `gripper_page.py` — standalone HTTP gripper page (port 7811)
- `panel_camera.py` — PyQt5 camera widget helper
- `panel_status.py` — PyQt5 status bar helper
- `ui_plots.py` — PyQt5 rolling plot helper

## Archived Legacy-UI-Only Tests (originally in `test/`)
- `tests/test_panel_camera_conversion.py`
- `tests/test_ui_plots.py`
- `tests/test_ui_plot_buffer.py`
- `tests/test_ui_command.py`
- `tests/test_ui_pages.py`
- `tests/test_force_control_panel.py`

*(Note: `src/cs625_rviz_panel` remains in `src/` unchanged to preserve the 12-package ROS 2 workspace contract.)*
