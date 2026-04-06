Install Python 3 and the packages in requirements.txt, then run one of:
- viewer.py for the new single-line @T/@E protocol
- viewer_legacy.py for the current car legacy protocol

Expected Bluetooth line protocol:
@T,<robot_id>,<millis>,<mode>,<stage>,<valid>,<x>,<y>,<z>,<yaw>
@E,<robot_id>,<millis>,<code>,<text>

Legacy protocol for viewer_legacy.py:
1. (<x>,<y>,<z>)
2. <yaw>
Other text lines are treated as events.

The viewer mirrors the MATLAB behavior:
- live Bluetooth COM reading
- x-y trajectory with heading arrow
- status panel and stale-data detection
- .log and .csv export
- replay of saved .log files

viewer_legacy.py also provides command buttons for:
- 1 2 3 4 5 6 7
- H F B S L R
- custom single-character send
