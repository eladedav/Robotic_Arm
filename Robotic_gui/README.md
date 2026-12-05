# ESP32 Robotic Arm Control GUI

Desktop app (PySide6) for driving an ESP32 robotic arm over its HTTP API.

## Features

- Connect via mDNS hostname (`http://esp-arm.local`) or direct IP
- Rotate (`/rotate` with required rpm), Jog (`/jog_start`, `/jog_stop` for one
  or all joints), Home (`/home`, logical zero), Set Position (`/setpos` in
  deg or steps), MoveJ (`/movej` relative multi-joint move with shared rpm),
  and absolute-steps (`/cmd`) panels — all with client-side input validation
- HTTP 403 responses are shown as a safety-lock warning; 400 responses show
  the firmware's parameter error text
- Large STOP / E-STOP buttons, always enabled (Space = STOP, Esc = E-STOP)
- Live status: state, faults, moving flag, per-axis position in degrees
- Auto-refresh of `/state` every 400 ms (toggleable) with retry logic —
  connection is only declared lost after 3 consecutive failed polls
- Timestamped log of every request, response, and error
- **Sim only mode**: check **Sim only (no robot)** to drive PyBullet from the
  GUI with no ESP32 — status positions update from the simulator. Uncheck it
  to connect to the real robot again.
- Last base URL is remembered between runs
- All network calls run on worker threads with a 2 s timeout, so the UI
  never freezes
- **PyBullet 3D preview** (optional): loads your URDF in a separate window
  and mirrors GUI motion commands. When connected to the real robot,
  `/state` `pos_deg` keeps the model in sync. Toggle with **PyBullet 3D
  preview** or disable at startup with `python main.py --no-sim`.
- **Envelope map**: sweeps every joint combination in a headless PyBullet
  instance (no window, does not disturb the preview), records the tool-tip
  position and self/world collision state for each pose, and exports
  `envelope_map.json` + `envelope_map.csv` next to the app. Set min/max/step
  in the **Envelope map** panel — poses grow as `(range/step + 1)^4`, so
  step 30 over ±180° is 28 561 poses (≈1 min); step 90 is 625 (≈1 s).
  Tip coordinates are relative to the robot base mount, in meters.

## Setup

Requires Python 3.9+.

```bash
python -m venv .venv
.venv\Scripts\activate        # Windows (PowerShell: .venv\Scripts\Activate.ps1)
pip install -r requirements.txt
```

## Run

```bash
python main.py
```

1. Enter the robot base URL (default `http://esp-arm.local`, or e.g.
   `http://192.168.1.50`).
2. Click **Connect / Test** — the app calls `/uptime` and `/state`.
3. Use the panels to move the arm. STOP/E-STOP work at any time.

### PyBullet preview

On startup a second window opens with the robot URDF (default:
`PyBullet-Robo-Raybe/robot_models/.../main_assm.urdf`). Set the **URDF**
path field if your model lives elsewhere, then restart the preview
(uncheck/recheck **PyBullet 3D preview**).

The preview mocks Rotate, MoveJ, Home, SetPos (deg), Jog, STOP, and E-STOP
immediately. When connected, `/state` `pos_deg` is the authoritative
position. SetPos in **steps** and `/cmd` update the preview only after the
next state poll.

## File layout

| File | Purpose |
|------|---------|
| `api_client.py` | HTTP client for the firmware endpoints, parameter validation |
| `sim_view.py` | PyBullet URDF preview thread and motion mocking |
| `envelope_scan.py` | Headless joint-space sweep, collision map export (JSON/CSV) |
| `gui.py` | PySide6 window, worker threads, state polling |
| `main.py` | Entry point |

## Quick test checklist

- [ ] App starts with no robot on the network; Connect fails gracefully
      with a timeout/connection error in the log (UI stays responsive)
- [ ] Connect with a valid IP or `esp-arm.local`: status flips to
      CONNECTED and uptime is logged
- [ ] Status panel shows state/faults/moving/positions and updates while
      auto-refresh is on
- [ ] Rotate: joint 0, dir L, 10°, 10 rpm → arm moves
- [ ] Jog: Jog Start (joint 1, R, 20 rpm) → joint moves continuously;
      Jog Stop (joint) halts it; Jog Stop ALL halts every joint
- [ ] Home: joint 0 → position counter resets to 0 in the status panel
- [ ] Set Position: joint 0, unit deg, value 0 → software position realigned
- [ ] MoveJ: rpm 10, j0=5, j1=-3 → both joints move (j0 in R, j1 in L);
      sending with all deltas 0 is rejected before any request
- [ ] Absolute steps: axis 0, steps 0, rpm 10 → arm returns to zero
- [ ] STOP button (and Space key) logs `STOPPING`
- [ ] E-STOP button (and Esc key) logs `ESTOP`; subsequent motion commands
      show a `SAFETY LOCK: Motion not allowed (safety state)` warning
- [ ] Invalid input is rejected client-side (deg/rpm must be > 0,
      joint/axis limited to 0–3 by the spinboxes)
- [ ] Unplug the robot while connected: after 3 failed polls the app
      switches to DISCONNECTED and motion buttons are disabled
- [ ] Restart the app: last base URL is restored
- [ ] PyBullet window opens with the URDF; Rotate/MoveJ/Jog update the model
- [ ] Connected `/state` polling keeps preview joints aligned with `pos_deg`
- [ ] **Map envelope** with step 90 finishes in ~1 s and writes
      `envelope_map.json` / `envelope_map.csv` with collision info
