# Controller refactor plan

Split the controllers into device drivers, mode-agnostic actions and per-controller bindings, so that each
controller can expose what its hardware actually has instead of pretending to be a PS2 gamepad.
Status: all steps done. Steps 0-2 on 2026-12-02 (steps 1-2 mostly tried on the robot by Marco, no problems found),
steps 3-4 on 2026-12-06 (not yet tried on the robot).

## Why: what is wrong today

`controllers/controller_interface.py` (`ControllerFunctions`) is really a **virtual PS2 gamepad with the robot
behaviour hard-wired to its buttons**: one method per PS2 input (`button_south`, `axis_arrows_x`, ...), each
containing the mode/sub-mode `if` ladder. The drivers (`ps2_controller.py`, `meta_quest_3_controller.py`) can
only translate their hardware into PS2 input names, so they end up as passthroughs. Concrete consequences:

- **`from_vr` leaks the caller into the shared layer.** `button_south`, `button_west`, `button_l1`, `button_r1`
  take a `from_vr` flag to change behaviour (PTT audio source, skip hotspot / ROS2 / lidar toggles).
- **The Quest cannot reach several functions**, by accident of the PS2 layout, not by choice:
  - arm FK servos 3 and 4 (`servo_id` 2 and 3) are only on the arrows, and the Quest has no arrows (decided:
    FK is dropped from the Quest entirely, see *Decisions*);
  - in autonomous vision mode, next/previous target and next/previous vision model are only on the arrows;
  - the light effect is only on North (Y), which the VR app reserves;
  - meanwhile right stick Y is unused in FK, and in autonomous mode both sticks are unused.
- **Gesture logic is mixed into behaviour.** Long press (select, arm memory), cooldown (lidar toggle, arm rigid)
  and edge detection live inside the action methods. The long-press state lives on `RobotHead`
  (`button_press_timestamp`, `one_time_check`) keyed by button name only, so a PS2 "east" and a VR "east" share
  one timer, and `controller_loop.py` polls it (with `arm.memorizable_button_list`) to give the LED/beep feedback.
- **Arm memory is per controller by accident.** `main_thread.py` builds one `ControllerFunctions` per controller
  thread, so each controller has its own `memorized_arm_position`. This turns out to be the right behaviour (each
  controller can have a different number of memory buttons, see *Decisions*), but nothing in the code says so.
  Cooldowns are per instance too, so the two controllers can toggle the same thing back to back.

## Design: three layers

```
 device driver            bindings (per controller)                    actions
┌─────────────┐  input,  ┌──────────────────────────────────────┐    ┌───────────────────┐
│ PS2 / Quest │ ───────▶ │ (mode, sub-mode, input) → adapter →  │ ─▶ │ RobotHead / Arm   │
│ normalize,  │  value   │   action                             │    │ mode-agnostic     │
│ deadzone,   │          │ shared gamepad layout + per-device   │    │ verbs             │
│ on-change   │          │ overrides; gesture state lives here  │    │                   │
└─────────────┘          └──────────────────────────────────────┘    └───────────────────┘
```

### 1. Device drivers (`controllers/ps2_controller.py`, `controllers/meta_quest_3_controller.py`)

- Read the device, normalize values (axes in [-1, 1], buttons bool), apply deadzone, emit only changes.
- Call one entry point, `bindings.dispatch(input, value)`, instead of 20 named methods. The `if/elif` chain in
  `PS2Controller.standardize_signal` becomes a table (raw code → logical input, scale sign).
- Logical input names follow a **standard gamepad vocabulary** (`stick_left_x`, `stick_left_y`,
  `stick_right_x`, `stick_right_y`, `dpad_x`, `dpad_y`, `button_south/east/west/north`, `button_l1/r1/l2/r2`,
  `button_select`, `button_start`, `button_stick_left/right`), the same idea as SDL's GameController mapping.
  Both devices are gamepads, so sharing the vocabulary is honest; the difference from today is that each
  driver declares **which inputs it actually has**, and the layout can differ per controller.
- Analog-to-digital stays in the driver when the device's natural use is a button (Quest index/grip triggers
  reported as `button_l1/r1/l2/r2` with `trigger_threshold`, as today).
- Connection bookkeeping (`connected` / `disconnected` → `robot_head.register/unregister_controller`) stays a
  method of the controller's `Bindings`, which the drivers already hold.

### 2. Actions (mostly already existing on `RobotHead` and `Arm`)

Mode-agnostic verbs, no knowledge of buttons or modes. Existing: `set_movement`, `arm.update_speed_fk`,
`arm.update_speed_ik`, `arm.toggle_rigid`, `toggle_headlight`, `toggle_lidar_listener`, `toggle_hotspot`,
`toggle_ros2_vr_connection`, `increase/decrease_speed_coefficient`, `next_mode`, `next_sub_mode`,
`next/previous_target`, `next/previous_vision_model`, `start/stop_voice_session(source)`,
`internal_light.next_light_effect`.

New, small:
- **Arm memory** as a small class of its own (`ArmMemory`): `store(slot)`, `recall(slot)`, slots named by id
  (`'slot_1'`...), not by button. **One instance per controller**, created with that controller's bindings, and
  each layout decides how many slots it binds. Seeded with folded / forward / vertical as today.
  `arm.memorizable_button_list` goes away. (Done in step 2: `controllers/arm_memory.py`.)
- **Gripper**: `gripper(speed)` wrapping `update_speed_fk(servo_id=5, ...)`, so bindings read as intent (a local
  function of the gamepad layout, not an `Arm` method).
- **Sub-mode cycling with a per-controller allowed set**: `next_sub_mode(allowed=None)`. With `allowed`, it walks
  the full sub-mode list from the current one and stops at the first allowed entry, so it also works when the
  current sub-mode is not allowed for the caller (the PS2 pad put the robot in FK, then the Quest presses
  select: it goes to the next allowed one, IK). Without `allowed`, behaviour is as today.

No separate `Actions` facade class unless the bindings get unreadable without it: bindings can reference the
`RobotHead` / `Arm` methods directly.

### 3. Bindings (`controllers/bindings.py`, new)

A table from **(mode, sub-mode, input) → adapter(action)**. Mode lives here, not in the actions: "left stick
drives the wheels in wheels mode" is a fact about a layout.

- **Lookup order**: `(mode, sub_mode)` → `(mode, ANY)` → `(ANY, ANY)`. Global bindings (select, speed, PTT) go in
  `(ANY, ANY)` once instead of being repeated per mode.
- **One shared `GAMEPAD_LAYOUT`** reproducing today's PS2 behaviour, plus **per-controller overrides** of the
  same shape merged on top; an override value of `None` unbinds an input. A layout also declares its
  **allowed sub-modes** (the Quest excludes FK); its select binding passes them to `next_sub_mode`, and in a
  sub-mode it does not allow only the global `(ANY, ANY)` bindings are active. A future device with nothing in common
  (keyboard, the GPIO buttons) gets a full layout of its own.
- **Python dicts referencing functions, not YAML**: with two controllers, a typo should fail at import, not at
  the first button press. Making the layout editable from config can come later if remapping without code is
  ever wanted. Numeric tunables stay in YAML (see *Configuration*).

**Adapters** turn an input stream into action calls. They own all gesture state, keyed by
`(controller, input)` so two controllers never share a timer:

| Adapter | Input | Behaviour | Used for |
|---|---|---|---|
| `axis(fn, sign)` | axis | call every change with `sign * value` | sticks, arrows in wheels/FK/IK |
| `button_axis(fn, sign)` | button | pressed → `sign`, released → 0 | gripper on L1/R1 |
| `press(fn)` | button | rising edge | speed ±, headlight, light effect |
| `hold(start, stop)` | button | rising → start, falling → stop | push-to-talk |
| `tap_or_hold(tap, hold)` | button | released before / after `hold_time` | select (sub-mode / mode), arm memory (recall / store) |
| `flick(pos, neg)` | axis | fires once when crossing `±flick_threshold`, re-arms at centre | target / vision model cycling (arrows on PS2, sticks on Quest) |
| `cooldown(adapter)` | any | drops calls within `button_cooldown` | lidar toggle, arm rigid |

- **Cooldown is keyed by action, not by button**, so PS2 + VR cannot double-toggle the same thing.
- **Long-press feedback** (LED orange on press, green + short beep when the hold time is reached): the PS2 thread
  blocks on `read(8)`, so it cannot fire a time-based callback. Keep the current approach of
  `ControllerLoop` polling, but poll the `tap_or_hold` adapters' pending holds instead of
  `robot_head.button_press_timestamp` / `one_time_check` / `arm.memorizable_button_list`, which all go away.
  Built in step 2 as `HoldWatcher` (`controllers/adapters.py`): one object made in `main_thread.py`, shared by
  the controller threads and the loop (with a lock); a pending hold only fires while the robot is still in the
  mode / sub-mode it was pressed in.

Sketch:

```python
GAMEPAD_LAYOUT = {
    (ANY, ANY): {
        'button_select': tap_or_hold(tap=head.next_sub_mode, hold=head.next_mode),
        'button_l2': press(head.decrease_speed_coefficient),
        'button_r2': press(head.increase_speed_coefficient),
        'button_south': hold(partial(head.start_voice_session, 'robot'),
                             partial(head.stop_voice_session, 'robot')),
        'button_north': press(internal_light.next_light_effect),
    },
    (USER, WHEELS): {
        'stick_left_x': axis(lambda v: head.set_movement(speed_y=v)),
        'button_l1': press(head.toggle_hotspot),
        ...
    },
    (USER, ARM_FK): {...},
    (AUTONOMOUS_VISION, ANY): {
        'dpad_x': flick(pos=head.next_target, neg=head.previous_target),
        ...
    },
}

QUEST_OVERRIDES = {
    (ANY, ANY): {'button_south': hold(... 'app' ...)},   # replaces from_vr in PTT
    (USER, WHEELS): {'button_west': None, 'button_l1': None, 'button_r1': None},  # replaces from_vr skips
    ...
}
```

## Steps

Each step is standalone, committed on its own, and leaves the robot working.

0. **Characterization tests** (DONE): `tests/test_controller_bindings.py`, 22 tests, plain pytest file also
   runnable directly from the IDE, standard library only (args / utils / ROS2 listeners stubbed, fake clock).
   Covers every (source, mode, input) of `ControllerFunctions` in one table, long presses (select, arm memory),
   the long-press feedback in `ControllerLoop`, cooldowns, and both drivers from raw events to logical inputs.
   Inputs use the logical vocabulary; only the helpers marked `ENTRY POINT` (`Rig.controller`, `send`,
   `driver_inputs`) are tied to today's API and change in steps 1-2. Tests that steps 3-4 change on purpose
   are marked `CHANGES IN STEP n`. Checked that deliberate breakages (sign flips, `from_vr` guard, cooldown,
   driver mappings) each fail a test.
1. **Single entry point, no behaviour change** (DONE). Drivers emit `(input, value)` to
   `ControllerFunctions.dispatch`, which forwards to the existing methods. Input names are constants in
   `controllers/inputs.py`. The per-call `from_vr` argument became a constructor flag, set for the VR
   controller in `main_thread.py` (not covered by the tests: check PTT from the app on the robot). Both drivers
   are lookup tables now (PS2 raw event code -> input, Quest message index -> input); PS2 buttons are reported
   as bool like the Quest's. `button_rocker_left/right` renamed `button_stick_left/right`.
2. **Bindings + adapters replace `ControllerFunctions`** (DONE). `controllers/bindings.py` (`Bindings`,
   `gamepad_layout`, `quest_layout` = gamepad layout + overrides that replace `from_vr`, `merge_layouts`),
   `controllers/adapters.py` (`Axis`, `ButtonAxis`, `Press`, `Hold`, `Cooldown`, `Flick`, `TapOrHold`,
   `HoldWatcher`), `controllers/arm_memory.py` (`ArmMemory`). Layouts are functions building a fresh dict per
   controller, so gesture state is per controller. All step 0 expectations pass unchanged (only fakes and
   `ENTRY POINT` helpers changed); 5 more tests cover what is new (flick re-arming, per-controller hold timers,
   release without press, `None` override not falling through, layout typo rejected). Long-press state moved
   out of `RobotHead` / `Arm`; `controller_interface.py` deleted. Small differences from before, none reachable
   in normal use: a release with no press is ignored (before: KeyError or a sub-mode change); the dpad in
   autonomous mode fires on a change of direction (before: on every non-zero event, which the PS2 only sends on
   changes anyway); a pending long-press feedback needs the exact same sub-mode (before: any arm sub-mode).
3. **Cooldown keyed by action**, shared across controllers (DONE). `SharedCooldowns` (`controllers/adapters.py`):
   one object made in `main_thread.py` and passed to every `Bindings`, keyed by the action name the layout gives
   each `Cooldown` ('lidar toggle', 'arm rigid toggle'), with a lock. Arm memory stays per controller, now
   explicitly (`ArmMemory` per layout).
4. **Quest layout** with its overrides (mapping in *Decisions*) (DONE). `quest_layout` drops the `(USER, ARM_FK)`
   table, its select calls `next_sub_mode(allowed=QUEST_SUB_MODES)` (wheels, IK), and in autonomous vision the
   right stick flicks cycle target (X) and vision model (Y). `RobotHead.next_sub_mode(allowed=None)` picks the
   next sub-mode with `mode_cycling.next_allowed`, a module of its own so it can be tested off the robot. The VR
   controller maps (`docs/vr_controller_map_en.pptx` / `_it.pptx`) got a second slide listing the differences
   from the PS2 pad; the PS2 maps did not change. The first VR slide still draws Quest Y -> PS2 Y, but the
   driver never reports Y (the VR app uses it): the second slide says so.

Verification on the robot after steps 1, 2 and 4: with both PS2 and Quest, go through wheels / FK / IK /
autonomous vision and press every bound input; check PTT from both sources, long press feedback (LED + beep)
on each memory slot (select has none), and that VR still cannot toggle ROS2 / hotspot / lidar. After step 4
also: select on the Quest never enters FK, and the Quest does nothing but global inputs while the PS2 has it in
FK.

## Configuration

Per the "every parameter in a config file" rule, the tunables stay in YAML with defaults:

- `controller_interface.yaml` → renamed `controller_bindings.yaml` (step 2): `button_cooldown`,
  `flick_threshold` (new), `verbose`. The long-press time stays `button_press_required_time` in
  `robot_head.yaml`, shared with the GPIO buttons (decided in step 2).
- `meta_quest_3_controller.yaml`: unchanged (`axis_deadzone`, `trigger_threshold`, topic).

## Decisions

- **Arm memory stays per controller** (2026-12-02): each controller can have a different number of memory
  buttons, so a shared set of slots does not fit. Made explicit with one `ArmMemory` per layout.
- **No FK sub-mode on the Quest** (2026-12-02): too few inputs to drive six servos one by one. Select on the
  Quest cycles wheels → IK only. If the PS2 pad puts the robot in FK, the Quest has only its global bindings
  (select, speed, PTT) until the sub-mode changes. Today the Quest drives servos 1, 2, 5 and the gripper in FK:
  that goes away.
- **Quest in autonomous vision** (2026-12-02): right stick X flick → next/previous target, right stick Y flick →
  next/previous vision model (sticks are unused in that mode).
- **Light effect stays PS2-only** (2026-12-02): no free button on the Quest.

## After the plan

- **GPIO buttons** (done 2026-12-07): the two push buttons on the robot's body are one more controller.
  `gpio/robot_buttons.py` is their driver (polls the pins, 50 ms debounce, reports `button_robot_blue` /
  `button_robot_red`), `bindings.robot_buttons_layout` their layout (blue: hotspot / ROS2 VR, red: next mode /
  GUI, with long-press feedback). It replaced `gpio/button_2_pin.py`, which waited only for falling edges and took
  every second press for the release of the first, so a button fired on every other press and contact bounce
  flipped its state at random: the "robot changes mode by itself" bug, for which the buttons had been switched to
  test callbacks in July 2025. Both pins read a steady 1 when released (pulled up on the board; Hobot.GPIO ignores
  `pull_up_down` for inputs), so they do not float.
- **Touch panel commands: not routed through the bindings** (decided 2026-12-07). The panel is not an input device
  but a command interface: its buttons are already named after actions (`next_mode`, `toggle_lidar`, ...), do the
  same in every mode, have no gestures (a tap is decided by the panel), and every command gets an ok / error result
  back, with STOP bypassing the queue. Going through the bindings would mean inventing fake inputs for actions,
  mapping them straight back to the same actions, and losing the results: more code, not less. The table in
  `ethernet_connection/panel_server.py` already is the "command -> action" mapping.
