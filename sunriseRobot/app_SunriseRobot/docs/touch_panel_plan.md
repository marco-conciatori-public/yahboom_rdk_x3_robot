# Touch panel plan

Onboard touchscreen to monitor the robot and switch things on/off without a PC, joystick or phone.
Status: steps 1-5 done; screen arrived and works (2026-12-07), panel starts at boot; step 6 partly done (mounting open).

## Decisions

- **Screen (bought)**: 5" 720x1280 IPS, HDMI, 5-point capacitive touch over USB, optical bonding, tempered glass
  ([Amazon B0DLSP1W5S](https://www.amazon.it/dp/B0DLSP1W5S)). The specs match Waveshare's "5inch 720x1280 LCD"
  ([wiki](https://www.waveshare.com/wiki/5inch_720x1280_LCD)); not yet confirmed it is that exact board. From the wiki:
  - **native portrait** (720 wide, 1280 tall); landscape only by rotating in software;
  - HDMI timing 720x1280 @ 60 Hz, pixel clock 74.25 MHz (the same clock as standard 720p);
  - touch on a USB Type-C port, driver free (on Jetson/Ubuntu Waveshare lists single-point touch: enough, the
    panel only needs taps); 5 V Type-C power, at least 400 mA, about 2 W;
  - 350 cd/m2, 178 degree viewing angle; "software backlight adjustment" (how, on Linux, still unknown);
  - display area 62.1 x 110.4 mm, glass 68.7 x 128.0 mm, about 11.6 px per mm; no case or mounting holes
    listed (a 3D drawing is on the wiki).
- **Runs on the Jetson Nano**, not the RDK X3. Reasons: standard NVIDIA/Linux HDMI driver (the RDK X3 HDMI
  output supports few modes, a portrait 720x1280 one is unlikely), and separate hardware, so the panel keeps
  working even when the whole RDK X3 hangs and can report "RDK X3 unreachable". The Jetson is switched on
  whenever the panel is needed.
- **Rotation inside the panel app**, not in X/xrandr: the app draws on a logical surface, rotates it by a config
  value (`rotation: 0/90/180/270`) before showing it, and maps touch coordinates back the same way. Works the
  same with or without an X server (KMS/DRM has no rotation), and needs no xorg touch calibration matrix.
  The screen can then be mounted either way; the orientation is a config choice, not a code change.
- **Separate process**, own systemd service with `Restart=always`. Never a thread inside another program.
- **pygame**, drawing full screen. It runs on the Jetson's desktop X server: the Jetson has no `/dev/dri`, so
  SDL cannot draw without X (see *Display without a desktop*).
- **No driving** of wheels or arm from the panel. Only status, settings, toggles and a STOP button.
- **The panel never touches robot hardware.** Every action goes through a program on the RDK X3 that owns it.
- Still a network client: the RDK X3 address is a config value, so the panel could later run on the RDK X3
  itself (pointing at `127.0.0.1`) without code changes.

## Architecture

```
 Jetson Nano                                RDK X3  (192.168.10.11, wired link only)
┌───────────────────┐   status 2 Hz / commands   ┌───────────────────────────────┐
│ panel (pygame)    │ ◀────────────────────────▶ │ main app: panel endpoint      │ :65436
│ systemd service   │                            │ (inside main_thread.py)       │
│                   │   system stats / recovery  ├───────────────────────────────┤
│                   │ ◀────────────────────────▶ │ supervisor (own systemd svc)  │ :65437
└───────────────────┘                            └───────────────────────────────┘
```

Two connections, so each side stays simple:

1. **Panel endpoint (in the main app, port 65436)**. Pushes a status message about twice a second and
   accepts commands. The status message is also the heartbeat: no message for ~3 s means "main app down".
   Commands go through a dedicated **whitelist** of functions (reusing the `FunctionCaller` dispatch idea),
   not through the voice function list.
2. **Supervisor (separate small service, port 65437)**. Knows nothing about the robot logic, so it survives
   when the main app crashes. It reports system stats and runs recovery actions.

Both bind **only to `192.168.10.11`** (the wired link, like the audio bridge), never to wlan0, the hotspot or
tailscale: the supervisor can reboot the robot.

Message framing: `robot_link.protocol` (already shared by both repos). The status message layout and the
command names go into `robot_link` too, so both sides agree on them in one place.

## What the panel shows

**Status page**
- link state of both connections (main app / supervisor / RDK X3 unreachable)
- mode, sub-mode, target, active controller, speed coefficient
- battery voltage
- RDK X3 and Jetson: CPU, RAM, temperature, disk
- network: IPs, hotspot on/off, Tailscale
- ROS2 on/off, lidar listener on/off, Jetson command link connected, voice session active

**Controls page**: next/previous mode, sub-mode, target, vision model; speed +/-; headlight on/off and
brightness; internal lights; toggles for lidar, hotspot, ROS2.

**Threads page**: one row per main-app thread, green / yellow / red, with time since last activity and last
error message.

**System page**: last log lines of the main app; restart main app; restart ROS2; reboot RDK X3; shut down
everything cleanly (RDK X3 through the supervisor, then the Jetson itself).

**STOP**: always visible on every page. Sends a stop to the main app.

Touch targets about 10 mm minimum (about 116 px on this screen). Mounted in landscape (decided 2026-11-30):
the 110 x 62 mm area holds a narrow tab column, the page and a narrow STOP column. Layout sizes in mm (converted with the px per mm value in
the config), not in pixels, so text is not tiny on a 294 ppi panel.

## Parts to build

Each step is useful on its own, in this order.

### 1. Main app under systemd (RDK X3) - done, tested on the robot
- `robot_control.service` and `robot_fan.service` in `sunriseRobot/systemd/`, installed by
  `script_launchers/install_services.sh`. ROS2 processes are children of the main app (`ros2/ros2_processes.py`),
  no more gnome-terminal windows.
- Read logs with `journalctl -u robot_control`; the supervisor reads them the same way.

### 2. Thread health tracking (RDK X3, main app) - done, running on the robot
- Small registry: each thread loop records "last ran at" and "last exception". Exceptions caught at the
  top of each thread loop are recorded before being printed.
- Thresholds per thread (a camera loop beats often, a button listener rarely), so yellow/red is meaningful.
- Done as `thread_health.py` + `configs/thread_health.yaml`. States: ok / warning / error / stopped (a thread
  that ended on purpose calls `mark_stopped()`; one that dies without it is an error). `thread_health.snapshot()`
  returns one JSON-ready row per thread for the panel endpoint. Until the panel exists, every state change is
  printed to the journal (`[thread health] name: ok -> warning (...)`).
- Covered: the `task_*` threads in `main_thread.py`, the serial receive thread (beats on every valid packet, so
  it also shows whether the expansion board is talking), the ethernet server and audio bridge accept loops.
  Not covered: per-connection ethernet handler threads and the ROS2 node spinner threads.

### 3. Panel endpoint (RDK X3, main app) - done, tested on the robot
- New server in `ethernet_connection/`, config in `configs/panel_server.yaml` (host, port, status rate).
- Status message built from RobotHead / RobotBody state plus the thread registry.
- Command whitelist mapping names to RobotHead methods (`next_mode`, `toggle_lidar_listener`,
  `toggle_headlight`, ...).
- Done as `ethernet_connection/panel_server.py`; message names, command names and the status layout in
  `robot_link/panel.py` (ports 65436 / 65437 in `robot_link/endpoints.py`).
- Every command gets a `command_result` (ok / error), with an optional `id` echoed back, so the panel can show
  "lidar not available" instead of guessing.
- STOP is run on the receiver thread at once; every other command goes to one worker thread, because hotspot
  and ROS2 toggles block for seconds. STOP = wheels to zero (robot_head speeds and straight to the motors),
  voice moves cancelled, back to the user-controlled mode (otherwise the vision agent restarts the wheels).
  It is not latched: a joystick held at that moment keeps driving.
- Dead panel detection with TCP keepalive + `TCP_USER_TIMEOUT` (about 10 s), so a Jetson losing power does not
  leave a sender blocked for minutes.
- Not in the status (comes with the supervisor, step 4): CPU, RAM, temperature, disk, IPs, Tailscale.

### 4. Supervisor (RDK X3, separate service) - done, tested on the robot
- Own systemd unit, own config file, very small, no robot imports beyond `robot_link`.
- Reports: CPU, RAM, temperature, disk, IPs, whether the main app unit is active.
- Actions: restart main app unit, restart ROS2, reboot, shutdown, return last N log lines.
- Done as `supervisor/supervisor.py` + `configs/supervisor.yaml`, unit `robot_supervisor.service` (installed by
  `install_services.sh`, no start limit: it is the way back in). Messages in `robot_link/panel.py`.
- System status every 2 s: uptime, CPU, load, RAM, disk, SoC temperature, IPs per interface, Tailscale state,
  `robot_control` state / PID / restart count / its CPU and RAM, `robot_fan` state.
- Commands: `restart_main_app` (also `reset-failed`, so it revives a main app that hit the crash limit),
  `get_log` (last N journal lines), `reboot` and `shutdown` (both need `"confirm": true`, run 1 s after the reply).
- Dropped "restart ROS2": since step 1 the ROS2 processes are children of the main app; the panel endpoint
  toggles them, and when the main app is down they are gone anyway.
- No fan control, decided 2026-11-28: the fan stays automatic (`robot_fan` switches it on at boot), so it cannot
  be turned off by mistake and takes no space on the small screen. The panel only shows the `robot_fan` state.

### 5. Panel app (Jetson, `voice_robot_interaction` repo) - done, starts at boot
- pygame, full screen, config file with RDK X3 address, ports, page layout options.
- Reconnects forever on its own; every widget shows "unknown" rather than stale values when a link is down.
- Own systemd unit, started at boot.
- Done as `panel/panel_app.py` (pages, main loop), `panel/links.py` (the two reconnecting links, states ok /
  stale / down), `panel/ui.py` (mm sizes, rotation, buttons), `configs/panel_app.yaml`, `tests/test_panel.py`.
  pygame 2.6.1 + psutil installed in the Jetson `.venv` (Python 3.9).
- Pages: Status (robot, RDK X3, Jetson), Controls (target / model / speed steppers + toggles), Threads (worst
  first), System (restart app, reboot, shut down all, journal). Restart / reboot / shutdown need a second tap
  within 4 s. A command that succeeds turns its button green for a moment; a failure or a notice (reboot,
  shutdown) is a popup over the middle of the page, never over STOP (2026-12-07; it was a result line under the
  page, which left an empty band on the real screen).
- Landscape is the mounting (decided 2026-11-30) and the default, `rotation: 90` (270 if the screen ends up the
  other way round). Layout: link pills, battery and the tabs in a narrow left column, STOP as a narrow full
  height column on the right (14 mm), the page in between. Portrait (`rotation: 0`) still works: tabs on top,
  STOP across the bottom. A test checks that no landscape page cuts a text with ordinary values.
- PC development: on Windows the `windows:` section of the config applies (window, scaled, Esc quits, RDK X3 at
  127.0.0.1 through `ssh -N -L 65436:192.168.10.11:65436 -L 65437:192.168.10.11:65437 root@192.168.1.10`).
- Tested 2026-11-28 headless (SDL dummy driver) against the real robot, from the PC through the tunnel and on the
  Jetson over the wired link: both links, target change, STOP, log. Never shown on a real display yet.
- Start at boot (2026-12-07): systemd user service `robot_panel` of the desktop user (voice repo
  `scripts/robot_panel.service`, installed by `scripts/install_panel_service.sh`), `WantedBy` and `PartOf`
  `graphical-session.target`, so it starts with the desktop session and has its X server; `Restart=on-failure`.
  It starts the panel only when a screen is connected at login (`scripts/start_panel.sh`), so without the screen
  the VNC desktop stays free. Tried: a killed panel is back in 3 s; after a Jetson reboot it is on the screen about
  1.5 min after the reboot. Polkit allows `systemctl poweroff` to a process of a user unit (`pkcheck` on
  `org.freedesktop.login1.power-off`), the same as to the Jetson main app, so the panel can still power the
  Jetson off. Logs: `journalctl --user-unit robot_panel` (not `--user -u`: no per-user journal on this Jetson)
  and `output/panel_app.log`.
- Shutdown of the whole robot (2026-12-06): Shut down no longer only powers off the RDK X3. The supervisor's
  `power_off()` sends `MSG_POWER_OFF` to every client, then powers off the RDK X3; the panel and the Jetson main
  app (`power_off_with_rdk_x3`, it runs in the desktop session) power the Jetson off on that message. The same
  `power_off()` runs when the two body buttons are held together for 5 s (supervisor `ShutdownButtons`), so it
  works without the panel and with the main app down. On the way down the main app beeps and folds the arm.

### 6. Hardware - screen works (2026-12-07), mounting open
- Display: done. The Jetson shows `HDMI-0 connected 720x1280` at 63.26 Hz, 60 x 110 mm, from the screen's EDID.
- Touch: done. USB `0712:000a` "Waveshare -050-HD", `hid-multitouch`; taps land where the finger is with
  `rotation: 90` (the rotation mapping in `ui.py` is right on the real screen).
- Power from the Jetson's USB port: works (no flicker seen).
- Power: the Jetson's USB port must give at least 400 mA (Waveshare warns of flicker or failed start otherwise);
  if not, feed the power Type-C from the robot's 5 V rail.
- Backlight: find out how the "software backlight adjustment" works on Linux, and whether the backlight turns
  off when the HDMI signal is blanked. Decides whether the panel can have a "screen off when idle" feature.
- Mounting: no case included; design a holder from the 3D drawing on the wiki. Landscape, and detachable with a
  longer cable (plan 2026-11-30), so the holder needs a quick release and the cables a connector or slack.
- Longer cable: three cables go to the screen (HDMI, USB touch, power if the Jetson's USB is not enough). Keep
  them short enough to stay reliable: passive HDMI and USB 2.0 are fine for a couple of metres; a long thin USB
  cable that also powers the screen drops voltage, which is the flicker Waveshare warns about, so test the
  screen on the final cable, not on a short one.

## Open questions / checks

- **Motor board on crash**: if the main app dies while the robot moves, does the motor board keep the last
  speed? If yes, the supervisor could send a stop on the serial port, but **only after confirming the main
  app process is not running** (two programs on one serial port otherwise). Test before deciding.
- **Display without a desktop on the Jetson**: answered 2026-11-28, not possible as planned: the Jetson has no
  `/dev/dri`, so SDL's KMS/DRM backend is out. The panel uses the desktop's X server (gdm autologin as `jetson`
  is already there). A minimal `xinit` X server would only matter if the Jetson desktop is ever removed.
- **Python version on the Jetson**: answered, the project venv is Python 3.9.16; pygame 2.6.1 installs from a wheel.
- Should the panel also show Jetson-side state (voice interaction, arm camera)? Cheap to add since it runs
  there.
