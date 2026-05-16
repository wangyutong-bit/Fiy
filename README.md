# Fly

WiFi MAVLink flight-control demos for local waypoint path planning, GNSS-based path following, and ArUco visual tracking experiments.

## Project Layout

- `wifi/python_wifi_demo/path_planner_wifi.py`  
  Command-line path planner and waypoint executor. It sends MAVLink position targets through WiFi.
- `wifi/python_wifi_demo/path_planner_wifi_ui.py`  
  Tkinter UI for drawing obstacles, automatic routes, and manual waypoint routes.
- `wifi/python_wifi_demo/path_planner_wifi_gnss.py`  
  GNSS-backed variant of the path planner. It uses `GLOBAL_POSITION_INT` as the local position source.
- `wifi/python_wifi_demo/path_planner_wifi_gnss_ui.py`  
  UI entrypoint for the GNSS-backed planner.
- `wifi/python_wifi_demo/datalink_wifi.py`  
  WiFi MAVLink transport and command layer.
- `wifi/python_wifi_demo/datalink_wifi_gnss.py`  
  GNSS coordinate conversion and global target sending.
- `Aruco/`  
  ArUco marker detection and visual tracking experiments.

## Requirements

- Python 3
- Tkinter for the UI
- Aircraft WiFi link reachable at `192.168.4.1:333`
- A MAVLink-capable flight controller that accepts guided/auto position targets

The ArUco scripts have extra Raspberry Pi camera and OpenCV dependencies. They are separate from the WiFi path planner.

## Run The UI

Standard local-position UI:

```powershell
python wifi/python_wifi_demo/path_planner_wifi_ui.py
```

GNSS-position UI:

```powershell
python wifi/python_wifi_demo/path_planner_wifi_gnss_ui.py
```

## UI Workflow

1. Set map size, altitude, hold time, max radius, and max altitude.
2. Choose the start and goal points on the map.
3. For automatic planning, draw obstacles, select automatic route mode, then click the plan button.
4. For manual planning, select the manual-waypoint tool, click points on the map, and select manual route mode.
5. Run the dry-run check before real flight.
6. Execute flight only in a safe test area.

The UI writes temporary JSON route files and launches the command-line planner as a subprocess.

## Command-Line Examples

Plan only:

```powershell
python wifi/python_wifi_demo/path_planner_wifi.py --route route.json --max-radius 5 --max-alt 2
```

Execute with arm, takeoff, and land:

```powershell
python wifi/python_wifi_demo/path_planner_wifi.py --route route.json --execute --arm --takeoff --land --max-radius 5 --max-alt 2
```

Use the GNSS position source:

```powershell
python wifi/python_wifi_demo/path_planner_wifi_gnss.py --route route.json --execute --arm --takeoff --land
```

## Control Mode

The executor can request a control mode before sending waypoint targets:

- `--control-mode guided` default
- `--control-mode auto`
- `--control-mode none`

If the aircraft can take off and land but does not move to waypoints, check the run log for:

- `GUIDED control mode confirmed` or `AUTO control mode confirmed`
- `COMMAND_ACK: command=... result=ACCEPTED`
- `Position control blocked: ...`

Position movement uses MAVLink position-target messages, while takeoff and landing use command messages. A flight controller may accept takeoff/landing but ignore position targets if the mode or position source is not valid.

## Route JSON

Waypoint route:

```json
{
  "relative": true,
  "waypoints": [
    {"x": 1.0, "y": 0.0, "alt": 1.0, "hold": 0.5},
    {"x": 1.0, "y": 1.0, "alt": 1.0, "hold": 0.5}
  ]
}
```

Grid route:

```json
{
  "relative": true,
  "start": [0.0, 0.0],
  "goal": [1.0, 1.0],
  "bounds": [-3.0, -3.0, 3.0, 3.0],
  "resolution": 0.25,
  "clearance": 0.25,
  "alt": 1.0,
  "hold": 0.5,
  "obstacles": []
}
```

## Safety Notes

- Always run a dry-run check first.
- Keep `max-radius` and `max-alt` conservative.
- Confirm the aircraft has a fresh local position/yaw source before execution.
- Confirm the selected `Control mode` works with the flight controller.
- Keep manual override or emergency stop available during every test.
