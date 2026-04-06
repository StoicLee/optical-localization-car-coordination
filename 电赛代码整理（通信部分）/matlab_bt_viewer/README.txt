Run one of the following in MATLAB R2025a or newer:
- bt_track_viewer: new single-line @T/@E protocol
- bt_track_viewer_legacy: legacy two-line protocol already used by the car
- bt_track_viewer_legacy_classic: legacy two-line protocol with classic figure/axes rendering

Protocol for bt_track_viewer:
@T,<robot_id>,<millis>,<mode>,<stage>,<valid>,<x>,<y>,<z>,<yaw>
@E,<robot_id>,<millis>,<code>,<text>

Protocol for bt_track_viewer_legacy:
  1. (<x>,<y>,<z>)
  2. <yaw>
  Status text lines can appear between packets and will be treated as events.

Use bt_track_viewer_legacy_classic if the legacy uifigure window receives telemetry but still does not render the trajectory.

Buttons:
- Connect: open the selected COM port at 115200 baud
- Disconnect: stop live serial reading
- Clear: clear the current in-memory session
- Save Log: export both .log and .csv
- Replay: replay a saved .log file
