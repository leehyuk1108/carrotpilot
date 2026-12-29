# Button and Speed-Preset Settings

[한국어](../ko/buttons-presets.md)

> [!NOTE]
> This is the canonical English user guide maintained with the `carrot-wip` code. When user-visible behavior changes, update this document together with the related code and tests.

This page explains all **15 button and preset settings** from the current implementation, including short/long presses, custom cruise modes, and the conditions under which stock-SCC button messages are sent.

Change these values in **Carrot Web → Settings → Driving → Buttons & Presets**. Only the button-message test values (`CruiseButtonTest1` to `3`) are under **Settings → Vehicle → Vehicle Specs & Functions → Factory Cruise**.

> [!CAUTION]
> Button events and stock-SCC messages differ by vehicle. Record the current values and confirm button recognition while safely parked. During a driving test, change only one item and restore normal mode immediately if the result is unexpected.

## Four sections

1. [Button modes](#button-modes)
2. [Speed units](#speed-units)
3. [Button tests and message bursts](#button-spam)
4. [Speed presets](#speed-presets)

## Key behavior to know first

- These functions apply only when the vehicle interface reports the corresponding button event.
- Short and long presses do not share the same increment. A **long press always uses a 10 km/h grid** in the current code.
- In custom modes 1–3, `CruiseSpeedUnit` matters more than `CruiseSpeedUnitBasic`.
- Resume logic can take priority over speed adjustment while cruise is off, ready, stopped, or returning from braking.
- On an mph display, the short-press unit is interpreted as mph and converted internally. The fixed long-press unit remains 10 km/h, about 6.2 mph.

### Why initial values may differ

Carrot Web restores an individual item using the `default` in `carrot_settings.json`, while newly created Params use `params_keys.h` initial values. This branch currently has these differences:

| Parameter | Catalog default | Initial Params value |
|---|---:|---:|
| `PaddleMode` | 1 | 0 |
| `CruiseSpeedUnitBasic` | 10 | 1 |
| `CruiseButtonTest1` / `2` / `3` | 0 / 0 / 0 | 8 / 30 / 1 |
| `CruiseSpeed1` through `5` | 10 / 10 / 10 / 10 / 10 | 30 / 50 / 80 / 110 / 130 |

The button-test catalog default of `0` is even below the displayed minimum. Do not force values to match a table; back up and use the current value on your own device as the baseline.

<a id="button-modes"></a>
## 1. Button modes

### `CruiseButtonMode`

This table describes a short press during normal driving with cruise already active.

On Volkswagen, the separate `SET` button sets the current cluster speed. `RES` restores the saved pre-braking speed when available, otherwise retaining the existing set speed; if no set speed has been initialized, it uses current speed. Existing minimum and maximum set-speed limits still apply.

Separate `SET`/`RES` buttons act once on release, whether tapped or held. The button mode, speed units, and long-press setting below apply to the separate `+`/`-` buttons; when speed comes from stock SCC, the stock set speed takes precedence.

Manual engagement with openpilot longitudinal control is still requested when the physical `SET` or `RES` button is released. The standalone `+`/`-` buttons do not gain an engagement action.

On the Chevrolet Traverse with openpilot longitudinal control, `RES` does not engage for the first engagement after the ignition is turned on or right after MAIN was toggled; "Press Set to Engage" is shown, so engage with `SET`. With no set speed stored in the car's engine controller, a `RES` engagement made the cruise fault 0.5 s later ("Cruise Fault | Restart the Car"). Once an engagement has stayed on for a second, `RES` engages again within the same MAIN session.

On GM cars, openpilot waits 3 s before requesting steering again after the steering rack reports its assist as temporarily limited (refused). The Traverse refused the first steering request of nearly every drive, and re-requesting at once toggled steering every 0.1 s and kept it refusing. Steering may now start a few seconds later right after pulling away at low speed, without the toggling. When the rack refuses, "조향 보조 대기 · EPS 재요청 대기 중" (steering assist waiting, EPS retry pending) is shown silently. It stays up without gaps while the rack keeps refusing and clears once the rack accepts a request (after about 0.3 s of confirmation). It also clears at once when nothing asks for steering: neither engaged nor Always Lateral, or in P, R or N.

The Traverse refused those first requests because its stability control module (EBCM) had not yet verified its yaw and lateral acceleration sensors since ignition. The rack refused every request until then and accepted every request after. This usually finishes within a minute of pulling away (mostly during the first acceleration) and rarely takes a few minutes. The Traverse now sends no steering request until the sensors are verified, and at speeds where steering would start (above 10 km/h) shows "조향 보조 대기 · 차량 센서 확인 중" (steering assist waiting, checking vehicle sensors) silently. Once they are verified (after 0.2 s of confirmation) the alert clears and steering starts at once, without the 3 s wait. The alert does not clear when stopping or slowing down meanwhile (while engaged below 10 km/h the existing below-steer-speed alert may show instead). It clears at once when neither engaged nor Always Lateral, when steering is turned off with the LKAS button, or in P, R or N.

On `WIP-FR`, **Navigation Speed on SET Engagement** (`NavigationSetSpeed`) is off by default. When enabled, SET engagement from cruise-off uses the greater of current cluster speed and a valid external-navigation road limit plus 10 km/h. A road limit of exactly 30 km/h uses a 5 km/h offset instead. Existing minimum and maximum set-speed bounds remain in effect.

Find the toggle under **Driving → Buttons & Presets → Button Modes**, directly after Cruise Button Mode. Changes are read about every 0.1 seconds without a reboot and apply at the next SET engagement. Toggling alone never changes the current set speed.

Missing or expired navigation limits and stock-ACC speed ownership retain the existing SET behavior. RES restoration, SET deceleration while engaged, long presses, and existing soft-hold/ready handling are unchanged. Camera, speed-bump and lead-vehicle deceleration and engagement safety checks still apply. The offset exceeds the posted limit, so the driver must check and obey the applicable road limit.

| Value | Short RES/+ | Short SET/- |
|---:|---|---|
| `0` normal | Next `CruiseSpeedUnitBasic` grid point | Previous `CruiseSpeedUnitBasic` grid point |
| `1` custom 1 | Set 30 below 30 km/h, then next `CruiseSpeedUnit` point | Previous `CruiseSpeedUnit` point |
| `2` custom 2 | Same as custom 1 | Match current speed or, under some conditions, enter Carrot cruise |
| `3` custom 3 | First larger value from `CruiseSpeed1` through `5` | Same as custom 2 |

For custom modes 1–3, RES/+ first raises a set speed below 30 km/h to 30. It then searches the grid beginning at 40 km/h with `CruiseSpeedUnit` spacing. Custom mode 3 uses the five presets first and continues on the grid only after the final preset.

SET/- in custom modes 2 and 3 is not a simple subtraction:

- If actual speed is sufficiently above set speed, the set speed can move toward actual speed.
- If actual speed is below set speed, the set speed can be lowered to actual speed.
- If no lower-speed condition applies, the state can enter Carrot cruise.

Use `CruiseButtonMode=0` first if you want predictable grid-based `+/-` behavior.

### `CancelButtonMode`

| Value | Short cancel press |
|---:|---|
| `0` | Cancel cruise while retaining lateral control |
| `1` | Cancel cruise and disengage lateral control |
| `2` | Same as `0` |

In modes `0` and `1`, a **long cancel press disengages lateral control**.

In mode `2`, a long cancel press (`CruiseButtonLongDelay` plus 0.3 s, about 0.7 s at the default 40; see the table below) cancels cruise on the press and, once it counts as a long press, flips the Always Lateral that applies now. Each long press switches it the other way.

- Turning it on also allows lateral control, so openpilot steers right away without engaging (in D, above the car's minimum steering speed). The C4 screen shows the path in grey. From Navdy HUD v196 the Navdy draws it in grey too (older HUDs show the road without a path).
- Each time Always Lateral turns on or off, the C4 and the Navdy show "상시 조향 켜짐" (on) or "상시 조향 꺼짐" (off) for 3 s, without a sound.
- From Navdy HUD v197 the steering wheel icon right of the speed on the Navdy shows the steering state by colour. Grey: openpilot cannot engage. White: it can engage. Green: openpilot is steering (engaged or Always Lateral). Orange: engaged but not steering (below the car's minimum steering speed, for example). Older HUDs keep the old icon and colours (green engaged, white available, grey otherwise).
- Turning it off also disengages lateral control. Press SET or RES to engage again.
- The switch lasts for this drive only. At ignition off (and when the device starts again) it goes back to the value saved in Carrot Web's Always Lateral setting (`AlwaysLateral`); a long press never changes that saved value.
- Once switched by a long press, that value wins over the Carrot Web setting until the drive ends.
- If openpilot's car process restarts during a drive (rare, after an error), Always Lateral stays off until the next long press, even when the saved setting is on: the restarted process cannot know what an earlier long press set. Modes `0` and `1` keep the saved setting.
- It also works in P. A cancel press in P no longer shuts the device down (2026-12-05).
- Nothing changes if the car's CAN signal or the wheel-button frames (GM 0x1E1, more than 0.1 s apart) dropped out or were invalid at any point while the button was held, so a missed release cannot turn a short press into a long one. Release and hold it again.
- A Bluetooth remote's long cancel (`cancelLong`) does the same.

#### Cancel twice: Navdy ambient light off and on

Whatever `CancelButtonMode` is set to, two quick presses of the wheel's cancel button switch the ambient light connected to the Navdy off, and two more switch it back on.

- Both presses must be short (released within 0.5 s), and the second must start within 0.6 s of the first. It switches 0.6 s after the second press.
- Three or more quick presses, a long press, or another wheel button in between switch nothing. Presses while the car's CAN signal dropped out or was invalid, and presses that overlap a cancel openpilot sends itself (cancelling the stock cruise), do not count. GM cars where openpilot controls speed, such as the Traverse, never send that cancel, so every press counts even while engaged.
- Every press still cancels cruise as usual.
- It applies to this drive only. Turning the car off forgets it, and the next drive starts with the light on. A restart of the Navdy link program (`navdy_bridge`) during the drive keeps this drive's choice. If the ignition state is briefly unknown, or the Navdy link program stalls for more than 1 second, the light is on until the comma confirms it is still the same drive, then goes off again. A double press made right after turning the car on, before openpilot has started the drive (usually within a second), is ignored.
- While it is off, even the red overspeed warning blink stays dark. That needs Navdy HUD v195 or later; on earlier versions only the light goes off and the overspeed blink can still light it.
- Park or an open door brings the normal lighting back, so the door lighting and the exit lighting after turning the car off work as before. Gear information missing for more than 1 second also brings it back. It goes off again once the doors are closed and the car leaves Park.
- With Navdy HUD v195 or later, turning the car off while it is off (for example when the ignition-off arrives before Park) no longer skips the exit lighting. If the Navdy link drops for more than 3 seconds just before or right after the car is turned off, the exit lighting can still be skipped, as before.
- It takes priority over `NavdyAmbientDarkOff` (dark-road off) and lighting set in the Wayon app. Switching it back on lets those apply as before. A Wayon lighting profile changed while it is off applies when it is switched back on or released by Park, an open door or turning the car off.
- Turning driver monitoring off takes three cancel presses within 3 seconds, so the two can overlap. One more cancel within 3 seconds of the first press of a double press (including two more presses right away to switch the light back on) can also turn driver monitoring off for this drive.

### `LfaButtonMode`

| Value | Short LFA press |
|---:|---|
| `0` normal | Toggle lateral control |
| `1` decelerate-to-stop and ready | Enable the automatic-deceleration/ready flow |
| `2` Carrot cruise | Activate Carrot cruise |

Mode `1` does not immediately command a fixed deceleration. It enables an internal paddle-deceleration waiting state; subsequent stop, lead, and cruise states determine Ready and reactivation behavior. Treat it as experimental because the current code still marks this flow for further work.

A **long LFA press** temporarily toggles the speed condition used by lane mode, independently of `LfaButtonMode`.

### `PaddleMode`

| Value | Current paddle behavior |
|---:|---|
| `0` | No separate paddle action |
| `1` | Cruise off, then Ready |
| `2` | Cruise off, then Ready plus automatic-deceleration state |
| `3` | Activate Carrot cruise |

> [!IMPORTANT]
> The running code enters the paddle branch only when `PaddleMode > 0`, so `0` means **paddle function disabled**. The old catalog description `0: cruise ON` was wrong and was corrected on 2026-11-27. Paddles are used only on Hyundai/Kia/Genesis CAN-FD cars, and `1` and `2` need `AutoCruiseControl` on.

Vehicles that do not report paddle events will not respond. Left and right paddles currently use the same mode behavior.

Mode `2` hands the slowdown over once a stop signal or an almost stopped lead is detected, and returns to your set speed after the stop (or when the signal clears before the stop). A moving lead alone no longer ends the slowdown.

### `ModeLimiterSync`

On classic CAN Hyundai/Kia cars with openpilot longitudinal control, choosing the stock speed limiter with the MODE button also turns the cruise main switch off. Steering assistance may turn off too. Off by default; applies from the next drive.

### Common long-press behavior

| Button | Long press |
|---|---|
| RES/+ or SET/- | Move repeatedly to the next or previous 10 km/h grid point |
| Following-gap | Cycle `MyDrivingMode`: eco → safe → normal → high speed |
| LFA | Temporarily toggle lane-mode speed application |
| Cancel | Cancel cruise and disengage lateral control. With `CancelButtonMode=2`, switch Always Lateral on or off for this drive |

<a id="speed-units"></a>
## 2. Speed units

| Setting | Range | Actual role |
|---|---:|---|
| `CruiseSpeedUnitBasic` | 1–100 | Normal-mode grid for short RES/SET presses |
| `CruiseSpeedUnit` | 1–100 | Custom-mode grid, SET/- unit, and the unit after the last preset |
| `CruiseButtonLongDelay` | 30–100 | Control frames before RES/SET is considered a long press |

The code rounds to the next grid point rather than simply adding the unit. With normal mode, a unit of 5, and a set speed of 83 km/h, short RES/+ selects 85 and short SET/- selects 80.

### `CruiseButtonLongDelay` is measured in frames

Button processing runs at about 100 Hz:

| Stored value | RES/SET long press | Gap/LFA/cancel long press |
|---:|---:|---:|
| 30 | About 0.30 s | About 0.60 s |
| 40 | About 0.40 s | About 0.70 s |
| 60 | About 0.60 s | About 0.90 s |

Gap, LFA, and cancel add 30 frames internally. Perceived timing can vary with the vehicle's button-message rate.

> [!NOTE]
> Neither speed-unit setting changes the fixed 10 km/h long-press grid.

Recommended order: verify normal mode and `CruiseSpeedUnitBasic=1`, tune only the long-press delay, and then test a custom mode with `CruiseSpeedUnit`.

<a id="button-spam"></a>
## 3. Button tests and message bursts

`CruiseButtonTest1` through `3` do not adjust physical button sensitivity. They control virtual RES/SET messages used to synchronize the set speed of **Hyundai/Kia stock SCC** with the desired speed.

| Setting | Initial Params value | Role |
|---|---:|---|
| `CruiseButtonTest1` | 8 | Consecutive transmissions allowed in one burst |
| `CruiseButtonTest2` | 30 | Rest frames after a burst or driver button input |
| `CruiseButtonTest3` | 1 | Number of message copies for one allowed CAN FD transmission |

At roughly 0.01 seconds per control frame, `Test2=30` is about 0.30 seconds. The code may instead use a separate seven-frame wait after detecting that the stock set speed changed.

Scope and exclusions:

- Used for stock-SCC speed synchronization on Hyundai/Kia configurations without openpilot longitudinal control.
- `Test1` and `Test2` can affect both classic CAN and CAN FD button paths.
- `Test3` duplication currently applies to the CAN FD path.
- With `SpeedFromPCM=1`, the RES/SET branch that corrects the difference between desired and stock set speeds does not run.
- `SpeedFromPCM` defaults to `2` (curve/camera deceleration). Restoring its default also uses `2`; updating alone does not change an existing saved value.
- These values do nothing on vehicles that do not use this transmission path.

> [!WARNING]
> Values that are too large can flood button messages or make stock SCC miss inputs. Values that are too small can slow or prevent synchronization. Keep the initial Params values `8 / 30 / 1` if there is no problem.

### Toyota/Lexus stock set speed

With `SpeedFromPCM=3`, stock SET/RES speed becomes Carrot's base target. Mode `1` also uses stock set speed; `0` and `2` retain the existing Carrot speed selection. This setting does not switch between stock ACC and openpilot longitudinal control or enable/disable radar. With openpilot longitudinal control, lead, curve, and camera deceleration can lower the target further.

Mode `0` has one exception: with PCM and openpilot direct longitudinal control on `TOYOTA_RAV4_TSS2_2022`, observed stock set-speed changes and disabled-to-enabled cruise transitions update the base target when CAN is valid. An initially enabled sample only establishes a reference; local button or Bluetooth speed changes take priority in the same cycle. Lower lead, curve, and map targets still apply, and no RES/SET CAN transmission is added.

<a id="speed-presets"></a>
## 4. Speed presets

`CruiseSpeed1` through `CruiseSpeed5` form an ordered table used by short RES/+ presses in `CruiseButtonMode=3`.

| Setting | Initial Params value | Example role |
|---|---:|---|
| `CruiseSpeed1` | 30 | Low-speed/local road |
| `CruiseSpeed2` | 50 | Urban road |
| `CruiseSpeed3` | 80 | Limited-access road |
| `CruiseSpeed4` | 110 | Highway |
| `CruiseSpeed5` | 130 | Final custom step |

These role names are examples, not legal limits or recommended speeds. Use values appropriate for local law and conditions.

The code reads values 1 through 5 and selects the **first one greater than the current set speed**. After all presets, it moves to the next `CruiseSpeedUnit` grid point. Presets are not sorted automatically, so save them in ascending order; duplicates or reversed values may skip steps.

### Special behavior when `CruiseSpeed1=0`

Only preset 1 allows zero. It then becomes a dynamic value based on the current road limit:

- `AutoRoadSpeedLimitOffset >= 0`: road limit + offset
- `AutoRoadSpeedLimitOffset < 0`: road limit × `AutoNaviSpeedSafetyFactor`

For a 60 km/h limit, an offset of 5 produces 65 km/h. An offset of -1 with a 105% safety factor produces 63 km/h. This preset cannot work as expected without valid road-limit input.

Remember that SET/- in custom mode 3 does not walk backward through the preset table.

## Quick troubleshooting

| Symptom | Check first |
|---|---|
| A short press changes speed by more than expected | `CruiseButtonMode`, both speed units |
| Long-press unit differs from the setting | Current code uses a fixed 10 km/h grid |
| Custom mode 3 skips steps | Ascending order and duplicates in presets 1–5 |
| SET/- enters Carrot cruise | This can be normal in custom modes 2 and 3 |
| LFA or paddle does not respond | Whether the vehicle reports that button event |
| Reset produces a surprising value | Difference between catalog default and initial Params value |

## Code references

- Button/preset state machine: `openpilot/selfdrive/car/cruise.py`
- Hyundai/Kia stock-SCC messages: `opendbc_repo/opendbc/car/hyundai/carcontroller.py`
- Catalog ranges/defaults: `openpilot/selfdrive/carrot_settings.json`
- Initial Params values: `openpilot/common/params_keys.h`

[Back to Understanding Settings](settings.md)
