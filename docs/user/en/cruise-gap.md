# Cruise and Following-Gap Settings

[한국어](../ko/cruise-gap.md)

> [!NOTE]
> This is the canonical English user guide maintained with the `carrot-wip` code. When user-visible behavior changes, update this document together with the related code and tests.

This page explains all **31 cruise and following-gap settings** from the current implementation, including where each value enters the calculation and the direction of adjustment.

Change them in **Carrot Web → Settings → Driving**, on the pages **Accel & Drive Mode**, **Gap & Lead Car** and **Stop & Resume**.

> [!CAUTION]
> These are not recommended values for a particular car. Some settings do not apply when openpilot is not controlling acceleration and braking, and vehicle controllers or safety limits can restrict their effect. Back up the current profile and settings file, then change one item at a time.

## Seven sections

1. [Driving mode](#driving-mode)
2. [Speed-based acceleration table](#acceleration-table)
3. [Stopping and restarting](#stop-resume)
4. [Longitudinal tuning](#longitudinal-tuning)
5. [Following gap](#following-gap)
6. [Following responsiveness](#lead-response)
7. [Carrot cruise](#carrot-cruise)

## Order in which settings act

| Stage | Settings | Role |
|---:|---|---|
| 1 | Driving mode, speed acceleration table | Maximum acceleration allowed at the current speed |
| 2 | Following gap, lead response | Predicted lead motion and target distance |
| 3 | Stop/restart | Stop target and stopping/starting state transitions |
| 4 | Longitudinal tuning | Make the vehicle follow planned speed and acceleration |
| 5 | Carrot cruise | Separately adjust final deceleration on supported Hyundai/Kia controllers |

The same symptom can therefore have different causes. A slow launch might come from the low-speed acceleration table, start acceleration-change cost, PID gains, or a vehicle limit.

Catalog defaults and initial Params values currently differ for `CruiseMaxVals1` through `6` and `StopDistanceCarrot`. Use the value shown on your device as the baseline.

<a id="driving-mode"></a>
## 1. Driving mode

The related settings are `MyDrivingMode` and `MyDrivingModeAuto`.

### `MyDrivingMode`

Modes set maximum acceleration, braking allowance and base time gap, and cap the selected following responsiveness.

| Value | Mode | Max acceleration | `comfort_brake` | Time gap | Lead response cap |
|---:|---|---:|---:|---:|---:|
| 1 | Eco | ×0.9 | ×1.0 | ×1.1 | 2 |
| 2 | Safe | ×0.8 | ×0.9 | ×1.2 | 3 |
| 3 | Normal | ×1.0 | ×1.0 | ×1.0 | Selected value |
| 4 | High | ×1.2 | ×1.0 | ×1.0 | Selected value |

The gap-specific `LeadAccelResponseTF1`–`TF4` choice or common `LeadAccelResponse` is resolved before the mode cap. A selected 5 becomes 3 in Safe or 2 in Eco, while lower choices such as 1 and 0 are never raised. The same caps apply in manual modes, without changing stored settings.

A smaller `comfort_brake` increases the calculated stopping-distance term. Every response level retains user TF, `SpeedTFFactor` and the mode gap multiplier; temporary gap-recovery headroom and deceleration allowance remain separate.

The separate mode-specific jerk adjustment and former Safe level-4/5 acceleration taper are removed. Baseline jerk costs remain; the effective `LeadAccelResponse` controls cost changes during eligible lead response and gap recovery.

A decreasing mode gap multiplier releases at 0.05 per second: about four seconds from Safe to Normal or two from Eco to Normal. Separate deceleration allowance may remain in the total target. Increasing mode margins use the existing TF rise ramp; an explicit driver selection of a smaller gap is not separately delayed.

> [!WARNING]
> High mode raises the acceleration ceiling by 20% and disables traffic stop/go detection. Automatic selection never chooses High.

### `MyDrivingModeAuto`

`0` uses the stored mode, `1` selects Normal↔Safe, and `2` selects Eco↔Safe. Stopping approaches and sustained slow following select Safe; this detection does not select control leads or issue braking commands.

- **Stopping approach:** A lead at or below 5 km/h within the speed-dependent approach envelope for about 0.3 seconds selects Safe. The envelope is `ego speed² / (2 × 2.4) + 2 × ego speed` metres, clamped to 12–200 m; speeds in these formulas are in m/s.
- **Sustained slow following:** Ego at or below 35 km/h and a lead at or below 30 km/h within following range for eight seconds selects Safe. Following range is `12 + 3 × ego speed` metres, clamped to 30–80 m.
- **Lead acceleration:** Outside a stopping approach, lead acceleration above 1.0 m/s² for about 0.5 seconds restores Normal/Eco without waiting for three seconds of flow recovery.
- **Flow recovery:** Both vehicles at or above 35 km/h, or a lead at or above 15 km/h pulling away by at least 1 m/s with distance at least `8 + 1.8 × ego speed` metres, must persist for three seconds. Lead acceleration below -0.2 m/s² restarts recovery confirmation.
- **Clear road:** Valid observations of no lead while ego travels at least 15 km/h for four seconds restore the base mode. Losing a lead while stopped does not restore it.

Acceleration spikes shorter than about 0.5 seconds do not release Safe. A changed lead track restarts acceleration and flow confirmation; invalid or stale inputs and lead loss reset acceleration confirmation.

Manually changing the stored `MyDrivingMode` suspends automatic selection until the planner restarts. The displayed actual mode can differ from the stored choice during automatic operation.

<a id="e2e-long-control"></a>
### `ExperimentalAutospeed` · E2E longitudinal control (default off)

Acts only when the driver turns on Experimental mode (end-to-end longitudinal). It then leaves speed to the driving model (since 21 December 2026). As in openpilot 1.0, three values are worked out separately and the lowest one is used.

- **Lead safety net:** the acceleration from an MPC that looks only at leads: the car the radar tracks, or the one the camera sees on a car without radar or when the radar has none. It uses openpilot 1.0's spacing: 1.25 s for the aggressive personality and 1.45 s for every other, 2.5 m/s² comfort braking and a 6 m stop distance. This fork's following time, drive mode and stop distance settings are not used. The set speed and traffic stops are not part of this MPC.
- **Set speed:** an acceleration that eases toward the driver's set speed. When the driver lowers the set speed it slows by at most 0.5 m/s². At a speed camera (fixed, mobile, average speed section or the car's own navigation camera) or a school zone it drops to that limit and slows by up to 2.0 m/s² as before. Navigation lowers it for nothing else. Pressing the accelerator past a camera releases it only for the kinds the pedal releases anyway (the car's navigation camera, section and school zone with `VehicleSpeedCameraControlMode` 2, and Waze alerts); a press over a curve or a speed bump never releases a camera.
- **Model:** the model's acceleration with two parts of openpilot 1.0 added.
  - Slowing before curves: when the path's lateral acceleration within the next 6 s (`speed × yaw rate − gravity × road roll`) reaches 2.8 m/s², the model's acceleration is eased down by up to 0.5 m/s², at 0.5 m/s² per second.
  - Extra acceleration on a clear road: while the plan's 10 s average speed is above the current speed, the standard personality adds +0.15 m/s² and 10% of the acceleration, the aggressive one +0.3 m/s² and 20%. Relaxed personalities add nothing. It drops at once while slowing for a curve or when the plan slows down, and returns over about 1 s once the road clears.

Unless a lead or the set speed is the reason, the model's value is used as is. Stopping and starting at traffic lights, slowing for curves, turns and speed bumps, road speed limits and cut-ins are all left to the model. Signal Assistance Mode (the red-light start hold and traffic-stop preparation), map and vision curve speeds, turn speeds, road limit slowing, cut-in pre-deceleration and early braking, the lead-of-lead response, lead preview, coasting, cruise eco control and the drive mode acceleration table are not used. The set speed does not follow the model speed or the road limit by itself either; it changes only with the driver's buttons.

Driver monitoring slowing an unresponsive driver, the forward collision warning (FCW), and each car's brake and stopping corrections (`LongTuning*`, `VEgoStopping`, `StopBrakeEase` and so on) stay. They help the car follow the acceleration the model asks for.

While it is on and Experimental mode is in use, the settings it does not use are greyed out in the web settings with the reason: acceleration settings 0-6 (`CruiseMaxVals0`-`CruiseMaxVals6`), cruise coasting margin (`CruiseCoastingPercent`), cruise eco control (`CruiseEcoControl`), the five lead response settings (`LeadAccelResponse`, `LeadAccelResponseTF1`-`TF4`), lead-of-lead pre-deceleration (`Lead2Predecel`), early cut-in braking (`CutInEarlyBrake`), the four following times (`TFollowGap1`-`TFollowGap4`), speed TF scale (`SpeedTFFactor`), lane change response (`DynamicTFollowLC`), braking gap margin (`TFollowDecelBoost`), stop distance (`StopDistanceCarrot`), `AChangeCostStarting`, traffic stop distance adjust (`TrafficStopDistanceAdjust`), traffic light detection (`TrafficLightDetectMode`), drive mode and its automatic switching (`MyDrivingMode`, `MyDrivingModeAuto`), curve speed factor and floor (`AutoCurveSpeedFactor`, `AutoCurveSpeedLowerLimit`), turn speed control and route turn factor (`TurnSpeedControlMode`, `MapTurnSpeedFactor`), the three speed bump settings (`AutoNaviSpeedBumpTime`, `AutoNaviSpeedBumpSpeed`, `AutoNaviSpeedBumpEndDistance`), the three automatic set speed changes (`AutoRoadSpeedAdjust`, `AutoSpeedUptoRoadSpeedLimit`, `ApplyModelSpeed`), the automatic turn speed and timing (`AutoTurnControlSpeedTurn`, `AutoTurnControlTurnEnd`), Signal Assistance Mode (`SignalAssistMode`) and Hyundai/Kia cruise turn braking (`CarrotCruiseAtcDecel`). With Experimental mode off, normal cruise uses them again, so they unlock. Right after Experimental mode is switched in the car, the web settings may need to be reopened to show it.

While the model drives this way, the comma screen (comma 4, comma 3 new ui) shows a white `E2E` badge in the deceleration reason badge's place. A speed camera, section enforcement or school zone slowdown takes that place with its own badge (`CAM` and so on). The badge goes away while the accelerator overrides or when disengaged. It is not shown on the Navdy or the external cluster.

While Experimental mode drives, normal cruise's traffic light logic still watches the lights whenever the car is nearly stopped (1 m/s or less). It does not stop the car or alert. So when Experimental mode is turned off at a red, normal cruise already knows the light is red and keeps the car stopped from its first moment. Once the model pulls away faster than that without a green, what it watched is dropped.

With the toggle off, and when the car briefly hands over to end-to-end without Experimental mode (e2ePrepare), it works as before. Nothing changes in normal cruise, while cruise is off, or while the pedals set the speed.

<a id="parallax"></a>
### `ParallaxDrive` · Parallax V4.3 steering and speed (experimental, default off)

Uses Parallax V4.3, the driving head that comma.ai is experimenting with, for steering and speed together (since 27 December 2026). It is a small neural network that reads the features the driving model takes from the cameras, the recent motion, the turn signals, the blind spots and the cabin microphone, and asks directly for an acceleration and a curvature. It runs on the comma while the Jetson computes the driving model, so the model's output does not come later.

**When it works**

- Only while the Jetson runs the `Springbok NOO v8` model, the only one with the outputs that Parallax reads. With another model or without a Jetson, driving is unchanged even when this is on.
- It applies within about 1 s after saving, and turning it off returns to the usual driving at once. When it is turned on while driving, it is loaded once the car stands or nothing is being controlled. It then needs about 1.5 s of recent motion before its first decision.
- Only in D and while cruise controls the speed. Not with the accelerator or brake pressed, during Soft Hold, Auto Hold or the parking brake, or when the car's data is more than 0.15 s old.

**Speed**

- The lower acceleration of the usual plan and Parallax is used, and the car stops when either one wants to. The gap to the lead, the set speed, speed cameras and traffic light stops are therefore kept as before, and Parallax never makes the car go faster.
- After a stop the car waits until Parallax agrees to go. It also stays when the forecast is lost meanwhile (the Jetson disconnects, for example). Press the accelerator to go at once.
- Braking that Parallax adds grows by at most 5 m/s² per second and fades by at most 2.5 m/s² per second. Harder braking by the usual plan, for a lead or a signal, is not held up.

**Steering**

- While cruise is on, the car steers by the curvature that Parallax asks for, in the places that `ParallaxSteer` gives it. The lateral acceleration and jerk limits and the car's torque limits still apply. The minimum-distance clamp and the curve hold rest meanwhile.

| `ParallaxSteer` | Where Parallax steers |
|---|---|
| 0 Speed only | Nowhere. The usual driving model always steers. |
| 1 Only without lane lines (default) | Where neither line right beside the car can be seen for at least 0.3 s: junctions, roads without lines. When either one can be seen for 0.1 s, the usual model steers again. The change to Parallax takes 0.5 s, smoothly. |
| 2 Always | Everywhere but in the cases below. It hardly brings the car back to the middle of the lane, so the car can cross the centre line or the line on the other side. |

  The speed is the same at every value. After the update that brings this setting, it applies once the comma has restarted. In a Traverse on 27 December 2026, the side of the car was over a line for about 22 s of the 3 minutes that Parallax steered, and it brought the car back to the middle of the lane with about an eighth of what the usual model does. That is why 1 is the default. At 1, worn lines and lines hidden by snow or rain cannot be seen either, so Parallax steers there.
- The usual steering takes over with a hand on the wheel and for 0.75 s after it, during lane changes, with Always Lateral alone, and from 100 m (12 s at higher speed) before the route's turns, exits and forks until the car has left the bend. Parallax does not know the route, so the model that does steers there.

**Known weaknesses (as comma.ai states them)** — always be ready to steer and brake.

- It does not stop for pedestrians.
- On back roads it can turn by itself or cross the left line.
- It takes roundabouts wrongly.
- It can run wide in fast bends.

For 2 to 5 minutes after it is turned on for the first time, the comma prepares the networks that look at the wide camera and at the car's windows in the driver camera. Until then Parallax decides without them. Later drives use them right away. Pictures and sound are only used for this computation on the comma, never stored or sent. The new on-screen picture of V4.3 (Reality View) does not drive and is not included.

<a id="acceleration-table"></a>
## 2. Speed-based acceleration table

`CruiseMaxVals0` through `6` are maximum planner acceleration values, not accelerator-pedal percentages. Multiply the stored value by `0.01 m/s²`; intermediate speeds are linearly interpolated.

| Setting | Reference speed | Catalog default | Effective acceleration |
|---|---:|---:|---:|
| `CruiseMaxVals0` | 0 km/h | 160 | 1.60 m/s² |
| `CruiseMaxVals1` | 10 km/h | 160 | 1.60 m/s² |
| `CruiseMaxVals2` | 40 km/h | 120 | 1.20 m/s² |
| `CruiseMaxVals3` | 60 km/h | 100 | 1.00 m/s² |
| `CruiseMaxVals4` | 80 km/h | 80 | 0.80 m/s² |
| `CruiseMaxVals5` | 110 km/h | 70 | 0.70 m/s² |
| `CruiseMaxVals6` | 140 km/h | 60 | 0.60 m/s² |

All range from 1 to 250 in steps of 5, so one step is 0.05 m/s². With the table above, 50 km/h interpolates to about 1.10 m/s². Driving-mode multipliers make that about 0.99 Eco, 0.88 Safe, 1.10 Normal, or 1.32 m/s² High.

This is a ceiling, not the final command. Curve limits, the vehicle interface, safety limits, or a lower desired speed can take priority. With [E2E longitudinal control](#e2e-long-control) on in Experimental mode the table is not used and is greyed out in the web settings. The experimental blended planner uses a separate acceleration range; stock-SCC vehicles may see little or no direct effect.

Tune the speed band containing the symptom instead of changing the whole table. Large jumps between adjacent points can produce an abrupt change in acceleration feel while crossing a speed band.

<a id="stop-resume"></a>
## 3. Stopping and restarting

| Setting | Stored-value interpretation | Direction when increased or moved toward zero |
|---|---|---|
| `StopDistanceCarrot` | `600` → 6.00 m | Increases fixed clearance to a stopped lead |
| `VEgoStopping` | `50` → 0.50 m/s | Higher values enter stopping state at a higher planned speed |
| `AChangeCostStarting` | MPC acceleration-change cost | Higher values smooth initial acceleration changes |

### `StopDistanceCarrot`

Range 400–1000 cm, step 10 cm. The code divides by 100 and uses it as the fixed-distance term:

    ego braking distance + time gap × ego speed + StopDistance - lead braking distance

It is therefore not the actual moving following distance. Its direct effect is clearest near zero speed behind a stopped lead. When there is no active `leadOne` but the camera model consistently associates a stationary vehicle with the E2E stop endpoint, the planner first corrects that endpoint toward the inferred vehicle position and then applies this fixed clearance. No SCC/radar object is created. The running code does not apply 0.8; it uses the cm → m value as is. The old catalog description “stop position ×0.8” was wrong and was corrected on 2026-11-27.

### `StoppingAccel` · Stopping acceleration

Default `-50`, range `-100 to -1`, step `1`. `-50` means `-0.50 m/s²`, `-100` means `-1.00 m/s²` and `-1` means `-0.01 m/s²` (the weakest value moved from `-50` to `-1` on 2026-11-20). It is used across brands when openpilot controls longitudinal motion and does not directly control stock ACC longitudinal operation.

The original behavior enters stopping after `shouldStop` when actual acceleration exceeds the setting. Existing state-transition exceptions, including a nearby lead, remain. During stopping, requests weaker than the target become more negative at the vehicle's stopping rate; stronger requests are retained. Soft hold uses the vehicle-specific stationary-hold acceleration.

- **Raise it (toward −1):** requests weaker deceleration and delays the ordinary acceleration-based handover to stopping. Very close to 0, stopping starts only once the car is barely decelerating and the last deceleration is weak, so on some cars the final braking can feel short. On Hyundai/Kia CANFD the stop request (StopReq) also comes on that much later.
- **Lower it (toward −100):** requests stronger deceleration and advances that handover. It can increase stopping impact.

Changes apply within about one second, including while driving. Stronger output already reached during a stop is retained, so selecting a weaker target does not immediately reduce braking. Control clamps old or directly written out-of-range values to the range endpoints; unreadable values and values of 0 or above use the default. Carrot Web, however, clamps a value into the range (-100 to -1) when saving it, so 0 or above entered there is stored as `-1` (-0.01 m/s²). The Bolt ACC w Pedal in mode 1, and the Bolt EUV with the factory ACC on openpilot longitudinal control without a pedal, never target a stop stronger than -0.25 m/s², except that a stop still rolling without slowing after 1 s brakes harder (see the `ACC w Pedal` paragraph in [Settings](settings.md)).

The description above concerns upstream control. The final CANFD request override is described below.

<a id="stop-brake-ease"></a>
### `StopBrakeEase` · Ease the brake off before the stop, `StopBrakeEaseSpeed` · Ease start speed, `StopBrakeSettleTime` · Settle time after the stop

Only on Chevrolet engine cars (camera ACC / SDGM such as the Traverse, Trailblazer, Equinox and Silverado, and the Malibu ASCM harness with a SASCM and the gateway Malibu, under openpilot longitudinal control). EVs (the Bolts) and other cars are unaffected (user request 2026-11-26; the Malibus added the same day).

- `StopBrakeEase`: default `30`, range `0 to 100` (%), step `5`. `0` = off. Even at 100 the brake is never eased below 30.
- `StopBrakeEaseSpeed`: default `4`, range `1 to 20` (km/h), step `1`.
- `StopCreepBrake`: default `100`, range `0 to 300` (%), step `10`. `0` = off. When slowing to a stop below about 6 km/h, adds the brake the engine's creep takes away (at 100 %: +25 near 1 km/h, +16 at 3.6 km/h, +10 at 5.4 km/h, 0 at 6.5 km/h, scaled down for a request weaker than -0.3 m/s²). Added after a Traverse log of 2026-11-26 decelerated 0.25-0.30 m/s² less than requested at 1-2 km/h and crawled at about 1.4 km/h for 1-1.5 s. Nothing is added at standstill; what was sent while rolling is kept for the stop if it is above the hold. Easing before the stop eases from this brake.
- `StopBrakeSettleTime`: default `48` (0.48 s), range `0 to 300` (x0.01 s, 0 to 3 s), step `4` (0.04 s, one command). `0` starts the gentle rise at once.

Like a driver letting off a little just before the car stops: while stopping, once the car is slower than `StopBrakeEaseSpeed`, the stopping brake is gradually reduced by up to `StopBrakeEase` % until just before the stop, never below brake 30 (about -0.15 m/s²).

The brake is not let go in one step: each command (0.04 s) goes a quarter of the remaining way, at least 3. If the car slows by less than 0.2 m/s² while the brake is being eased, it is not eased any further, and unless the slowing is getting better the brake comes back by 2 per command (3 on the Traverse). It is not eased below that again in the same stop. If the wheel speed reads 0 before the easing is done, the rest is eased at the same pace. Before, entering the stopping stage could drop the brake from 59 to 30 at once, the car rolled on at 1 km/h for about a second, and the brake then came back up to 72 and stopped it with a thump (Traverse log, 2026-12-23).

The wheel speed reads 0 below about 0.75 km/h, so the car still rolls 0.4 to 0.5 s after standstill is detected. The eased brake is therefore kept for `StopBrakeSettleTime` (default 0.48 s) after standstill and then rises by 3 per command (0.04 s) back to the stop hold (usually within 0.7 to 0.8 s at the default, about 1.2 to 1.3 s at 1 s). Raise it if a last jolt remains, lower it if the car seems to drift after stopping. The settle time applies from the next stop (user request 2026-11-26). Before, the hold came at the moment of standstill, braked the last few centimetres harder and the car rocked back with a thump when it really stopped (user report 2026-11-26, seen on the comma accelerometer).

- **The hold at once:** wheels turning again in that time, soft hold, a road steeper than about 3 %, or a stop request stronger than -0.8 m/s². A stop is settled like this only once.
- **Rolling again after standing:** if the wheels turn again in a stop that has stood still, at least the stop hold is applied until the car stands again (all these cars). Before, losing standstill dropped the brake to the weaker stopping brake (user report 2026-11-26, Malibu: 1.2 s after standing the car let go of the hold and rolled at 0.37 m/s while the brake fell from 200 to 73).
- **Malibu:** its stop hold is 200 (about -2.0 m/s²), so the car is stopped by the stopping request until it really stands (before, 200 came below 0.1 m/s), and after `StopBrakeSettleTime` the brake rises to 200 over about 0.5 s. On a road steeper than 3 % the hold comes at once as before.

- **Not eased:** a stopping brake stronger than -0.8 m/s², rolling back. On the Traverse easing under way goes on when only what `StopCreepBrake` adds takes the brake over that (2026-12-24; before, the creep brake growing as the car slowed passed 80 and the brake went from 47 to 81 at once).
- **Ends:** if the car is not decelerating for more than 0.32 s (counted so that noise cannot reset it, and on the Traverse not in the first 0.24 s after the brake reaches 30, before it can act; a downhill or the creep, for example) or easing has lasted 5 s in that stop, easing ends for that stop and the brake is joined back up to the stopping brake. Once the car has stood still, the stop is not eased again until it ends. The next stop eases again. An unreadable stored value turns easing off.
- **Higher:** a smaller last jolt, a slightly longer stop (tens of cm at 30%).
- **Higher start speed:** eases earlier and more gradually; lower eases only right before the stop.

Changes apply within about one second, including while driving. Not yet checked in a real car. For the same cars' joined-up brake at the end of a stop, see the paragraph under `StoppingAccel` in [Settings](settings.md).

<a id="bolt-low-speed-brake"></a>
### `BoltLowSpeedBrake` · Bolt low-speed early braking

Only on a Bolt that runs openpilot longitudinal control through the factory camera ACC (the Bolt EUV/EV without a pedal, or the `ACC w Pedal` with `BoltPedalLongMode` `1`). Pedal longitudinal setups (mode `2` and others), the Volt and other cars are unaffected (user request 2026-12-04).

- Default `2`, choices `0`, `1`, `2`.
- `0`: off (as before).
- `1` brake earlier: while slowing, the planner gives the longitudinal controller the plan's acceleration a little further ahead in time instead of its usual target. The look-ahead is 0.6 s at 8 km/h and below, 0.3 s at 15 km/h and none from 25 km/h; below 2 km/h the stopping state owns the stop and nothing is added. It is used only when it brakes harder than the current target, and never when the target accelerates. Not just before a stop: it fades out as the plan's speed at that time falls from 3.6 to 1.8 km/h, and it is not used once a stop is decided (by the plan, the driving model or the signal start guard), because the stopping state keeps the strongest braking reached before it, so stronger braking just before the stop would carry into the end of the stop (Codex review). It is the planner's last step: only the stronger of it and the deceleration target so far (after the lead preview, the driving model and the signal-stop preparation) is used. The stop decision, the target speed and the next plan's starting point are unchanged.
- `2` brake earlier + prefill: as `1`, and below 15 km/h, while the controller asks to slow down, a very light friction brake is kept on. At 10 km/h and below with a request stronger than -0.25 m/s² it is brake 20 (about -0.2 m/s²); it falls to 0 for a request weaker than -0.05 m/s² and towards 15 km/h. Never while gas is sent, in the stopping state or at standstill. It is applied even while the gas/brake hysteresis coasts or fades the brake in, and the brake that follows rises from it.

Why: in Bolt ACC w Pedal logs of 2026-12-04 (00000065--2eb3873d9b--91 and 92, 00000054--3178139cec--92) the friction brake bit 0.5-0.8 s after the command at 4-7 km/h (about 0.4 s at 12 km/h), and regen barely slowed the car below 10 km/h. The planner looks ahead only `LongActuatorDelay` (0.2 s), so with a lead slowing from 6 to 1.5 km/h the request rose to -0.77, the brake bit 0.7 s late, and the controller output piled up to -1.1. The car then stopped from 5 km/h at -0.9 to -1.0 m/s², 1.7 m behind the lead (driver report "the brake went on strangely at low speed").

Recomputed on five decelerations of the same logs (without the controller's own response), `1` makes the deceleration target reach the same values usually 0.1-0.2 s earlier (0.6 s at most), with the strongest deceleration and the end of the stop unchanged. With the prefill of `2` the friction brake reaches 10 0.2-0.6 s earlier and 20 0-0.2 s earlier. Changes apply within about one second, including while driving. Not yet checked in a real car; in particular, whether the light prefill actually shortens the brake's bite has not been shown in a log.

<a id="traverse-pedal-tap"></a>
### `TraversePedalTap` · Pedal tap out of the stop hold (Traverse)

Only for a Traverse (SDGM camera harness, openpilot longitudinal) with a comma pedal (gas interceptor). Without a pedal, or on the stock ACC, it does nothing (user request 2026-12-13).

- Default `18`, range `0-60`, step `2`. `0` turns it off.
- The value counts in the ECM's accelerator reading (`AcceleratorPedal2`, 0-254, 254 = floored). `18` is about 7 %, a light touch. The maximum `60` is about 23 %, and the panda refuses any deeper command (beyond about 28 %).
- It raises both pedal sensor signals together, as a real press does. The high one (APP D, pedal command bytes 2-3) goes `50 + value × 6.5` output counts above where the pedal is resting now, and the low one (APP E, bytes 0-1) is half of that. The resting value is learned continuously from the pedal's sensor report (0x201) while the foot is off; until it is learned after ignition, it does not press.
- When openpilot asks for gas after a stop (0.25 m/s² or more, or requests over 0.1 m/s² that add up to about a second) while the car is still in its ACC standstill (ECM cruise state 4), it presses the accelerator at this strength. The gas comes [after the brake has left and the car ahead is leaving](#creep-start), so the press comes just before the wheels turn or while the car creeps, and never above about 11 km/h (since 2026-12-25; before, only with the wheels fully still). While it presses, openpilot's gas command is emptied and the brake is released. Once the standstill ends it stops pressing, and openpilot carries on with the start.
- At most 1 s of actual pressing in all (and no more than 25 commands) per stop. A start that goes back to stopping at the same stop uses only what is left, and once the standstill has ended it does not press again at that stop. If the standstill does not end, the driver's foot starts the car. The next stop made while engaged gets its own second.
- It also presses after engaging at a standstill, and when engagement dropped and came back during the stop (user request 2026-12-25): from 1 s after the ECM has been in its standstill, and never more than one second in all while the car stands, however often it is engaged there. Before, it did not, and after RES at a standstill the car only crept once the car ahead left, 2.7 km/h after 3 s (0000034e 14:21, 14:25).
- It never presses with the driver's gas or brake, during auto hold (manual hold) or soft hold, while the planner holds a start at a red light, while the plan slows down or wants the stop, while openpilot's request is 0.1 m/s² or less or a brake, or while it is still stopping.
- It does not press when the pedal reports a fault (a non-zero state in its sensor message 0x201), sends a sensor message too short to carry its state, or its sensor message has been missing for more than 0.25 s. The panda blocks the pedal command (0x200) under the same conditions.
- With a pedal, the start acceleration (`startAccel`) goes from 2.0 to 1.0. 2.0 is the Traverse's maximum gas (1346), which never moved the car before because of the standstill, and would launch hard. For the same reason `AutoEngage` 2's start gas pulse (`AccelForce`) is not sent with a pedal.
- Auto hold stays available with a pedal; its gas input is the pedal's sensor (0x201), and the hold ends once that sensor has been missing for more than 0.5 s or reports a fault (the panda also refuses the hold brake).
- Pressing a cruise button (RES or SET) while auto hold keeps the car stopped does not engage openpilot ("Auto Hold Active"), and the brake stays on. To engage, tap the brake lightly and let go to end auto hold, then press the button. Before December 30, 2026 the panda refused the hold's brake 3 s after the press and the car rolled (0000036e, 13:28).
- A new value applies within about 0.5 s without a reboot. A newly fitted pedal is found from the next ignition; the panda firmware changes, so the first boot after the update reflashes the panda.

Why: in Traverse rlogs from 2026-12-12 (000002ea, 000002eb, seven engaged stops), the ECM cruise state stayed 4 (standstill) after the stop. openpilot sent maximum gas (1346) with the brake released, yet the car stayed still until the driver pressed the accelerator 0.5-1.2 s later (the ECM went to 1 0.1 s after the press). A synthesized RES does not reach the ECM through the SDGM, so the pedal taps the accelerator instead, as on the Bolt.

The panda changed too. With a pedal it waited for the EV regen paddle message (0xBD), which the Traverse never sends, so it would have taken controls away every second. The Traverse SDGM now adds only the pedal message (0x201) to its usual checks.

<a id="traverse-pedal-gas"></a>
**Pedal firmware and the driver's gas (2026-12-13)**

The pedal as fitted ran BearTech's Bolt firmware, which sent the Traverse's sensor voltages up by about 1.67×. The ECM therefore read a slight press with the foot off (the car gained speed on its own), a light press gave strong acceleration, and a full press overflowed, setting P2122, P2123 and P2128 with reduced engine power. Only the firmware's calibration numbers were changed for the Traverse and the pedal reflashed (signature and all other code as before); it now passes both sensors through at the stock voltages (rest 0.94 V / 0.45-0.47 V, floored 4.12 V / 2.04 V against the stock 4.14 V / 2.06 V).

The pedal's sensor report (0x201) now rests at a two-channel average of about 425 (445 at most measured). The old threshold of 550 would need about 8 % pedal, so on the Traverse pedal an average above `480` is the driver's foot: 35 above the highest resting value, and below every measured press at the moment the ECM first saw it (an average of 525 or more). openpilot and the panda use the same threshold. Other cars' pedal thresholds (550, the Bolt ACC's 595) are unchanged.

Not yet verified on the road (the firmware calibration and the sensor voltages were checked with the engine off). On the first drive check: that the pedal is found (no cruise fault or "controls unavailable" after ignition), that engaging with the foot off does not disengage at once, that a light press disengages, that the car starts without your foot when the car ahead leaves after an engaged stop, and that the start is neither too hard nor too soft. If it does not start, raise `TraversePedalTap` to `24` or `30`.

<a id="canfd-stopping"></a>
### CANFD stopping control

This experimental sequence applies to Hyundai/Kia CANFD openpilot longitudinal control without a separate setting. Conventional CAN vehicles and stock ACC longitudinal control are unchanged.

- `StoppingAccel` still affects the original stop-entry decision and upstream acceleration calculation. However, both aReqRaw and aReqValue are overridden to zero from the first StopReq frame, including soft hold.
- Initial entry requires the maximum absolute speed input to be at or below 0.7 m/s. After entry, speed rebound, loss of deceleration, time and distance do not release StopReq or trigger retry.
- An increase in jerkUpper is blocked on the first StopReq frame; the ordinary value is allowed from the next frame. Decreases are immediate. InfoDisplay and byte7 remain zero, and the lower band remains the fixed experimental value 0.20.
- Existing departure decisions, disengagement, pedal, CAN and gear interlocks remain. The brake-input exception requires an armed soft hold with every speed input at or below 0.10 m/s.

> [!CAUTION]
> This trial adopts part of an observed stock sequence; complete stopping and prevention of rolling have not been validated on the vehicle.

### `VEgoStopping`

Range 10–100, step 5, default 50. A value of 10 is 0.10 m/s; 50 is 0.50 m/s (about 1.8 km/h). `shouldStop` becomes true when both the planner's target speeds at the control-delay horizon and one second later are below this threshold.

Previously stored values below 10 are automatically raised to 10 at startup. If a lower value is written during driving, control applies the minimum immediately and repairs the stored value. Existing values within the supported range are retained.

Lowering it delays stop recognition and may release stop state sooner on departure. Raising it enters stop state earlier but can make departure feel sluggish.

**The Traverse stops a little earlier behind a lead (user request 2026-12-24).** Coming up slowly behind a standing car, the plan faded to almost nothing over the last metre, the brake was let go, and it had to be built again from nothing once this speed was reached: the car crept for more than a second and stopped with a jerk. Now, with the lead standing for 0.3 s, at most 1.5 m left to `StopDistanceCarrot`, the car slower than 1.8 km/h and the plan braking by less than 0.2 m/s², the deceleration goes up smoothly to 0.35 m/s² until the car stands (or to `StoppingAccel` when that is weaker). These conditions are only looked at to begin; it then goes on until the car stands. A plan stronger than this is followed as it is. Up to about 0.7 m more may be left to the lead than before. It is released when the lead moves, is gone from the radar for more than 0.3 s, or a pedal is pressed. Ordinary stops with real braking, and E2E longitudinal control, are unchanged. Not checked on the road.

**The Traverse starts after the gas only when the plan asks for it (user request 2026-12-24).** Pressing and releasing the gas while creeping below 1.4 km/h used to send a short start request (1.0 m/s² with a comma pedal, 2.0 m/s² without) even when the lead stood still and the plan was braking. Now it starts only when the plan asks for more than 0.1 m/s², and follows the plan until then; the same when engaging. Not checked on the road.

<a id="creep-start"></a>
**The Traverse does not use the gas once it sees a stop (user request 2026-12-26).** While coming up to a stop behind a car, the plan could turn to acceleration for a moment: the brake was let go, the car rolled on and then stopped hard (2026-12-26 19:28, a straight road). The driving model saw the stop all along; the plan, which only looks at the distance to the car ahead, did not. Now, with a car ahead within 50 m and the driving model expecting to stop for more than 0.3 s, no gas is given, and above 15 km/h the car already slows a little, as the model wants and by at most 0.6 m/s². A stronger plan is followed as it is. It ends as soon as the model no longer expects to stop, as when the car ahead leaves. Recomputing the 19:28 log on the comma, the 3 s of gas are gone and the hardest braking falls from 3.0 to 1.7 m/s². E2E longitudinal control and lane changes are unchanged. Not checked on the road.

**The Traverse keeps the brake when the car right ahead drops out of the radar for a moment (user request 2026-12-26).** Standing, or slower than 7 km/h, a car within 9 m that disappeared from the radar counted as a clear road, and the car wanted to start (2026-12-26 18:55, in a queue on a curve). Now it counts as still there until the camera has seen the road clear for 0.5 s or has seen the car leave, for 5 s at most. What the comma's screen and alerts show of the car ahead is unchanged. Not checked on the road.

**The Traverse does not start by itself when the radar loses a standing car ahead (user request 2026-12-31).** Behind a motorcycle at a red light the radar lost it, 5 m ahead, after 1.5 s. The camera still saw it, but 8-9 m ahead, so the car thought there was room and let go of the brake (2026-12-31 13:36). Now, as long as the camera does not see the vehicle ahead move, the last distance that the radar measured counts and the car stays. It ends like this:

- **The vehicle ahead leaves:** once the camera has seen it move for 0.5 s. When it only moves up a little and stops again, the remembered place moves on by as much.
- **It is gone:** once the camera has seen an empty road for 0.5 s. When the camera is not sure, after 5 s at most.
- **You press the gas:** at once.
- **You brake and engage again:** it is remembered unless the car has moved more than 2 m meanwhile.

When the camera sees a car more than 5 m further away than the radar did, it is taken for another car, as before. Checked by recomputing recent drives, not on the road yet.

**GM engine cars let go of the brake first and accelerate once the car ahead really leaves (user request 2026-12-25, faster since 26 December).** A start used to release the brake and accelerate at the same time, so in a jam every small move of the car ahead meant accelerating and stopping again. On 25 December it was made to wait until the car rolled, and then started far too long after the car ahead had gone. A start now goes like this:

- Only the brake is released first. The Traverse's wheels turn about 1 s later, and it reaches 2.7 km/h at 3 s and 5.2 km/h at 8 s on its own (2026-12-25 log).
- When the car ahead really leaves, it accelerates from 0.3 s after the brake is released, without waiting for the wheels: the car ahead is faster than 5.4 km/h, more than 10 m away and still moving, or more than 15 m away. The acceleration starts low (0.6 m/s²) and rises smoothly.
- When a car ahead that was leaving slows below 5.4 km/h again, it accelerates only gently (up to 0.6 m/s²).
- With no car ahead it accelerates as soon as it rolls, and without waiting for that when there has been none for 2 s.
- When the car ahead slows below 3.6 km/h within 10 m after all, the acceleration is taken back and the car only rolls.
- When the car ahead moves a few metres and stops again, the car rolls after it and stops without accelerating. When the plan wants to brake, it always brakes.
- On the level, a plan that asks for 0.1 m/s² or less gets no acceleration, however long it lasts.
- When it starts uphill, when the plan asks to go and the car does not roll within 1.8 s of the release, or when the car rolls back, it accelerates without waiting.
- Only GM engine cars with their own ACC under openpilot longitudinal control. Electric cars such as the Bolt and the Volt, and other makes, are unchanged.

With the lead movements of 24 starts from 23 to 26 December in a simple car model (medians, from the moment the car ahead moves), it accelerates after 1.1 s (1.8 s with the version of 25 December, 0.1 s before that), passes 5 km/h after 2.6 s (3.2 s, 2.0 s) and 10 km/h after 3.4 s (4.0 s, 3.0 s). Of 8 moves of a few metres, 6 are followed without accelerating and the others with at most 0.29 m/s² (0.87 before). Not checked on the road, and the logs are from the Traverse only.

### `AChangeCostStarting`

Range 0–200, step 10, catalog default 10. Zero permits the quickest acceleration change; a larger value produces a smoother but potentially slower launch. It mainly matters while stopped or immediately after planner reset and does not behave identically in blended mode.

<a id="longitudinal-tuning"></a>
## 4. Longitudinal tuning

> [!IMPORTANT]
> Hyundai, Kia, and Genesis vehicles are fixed at `Kp=1.0`, `Ki=0`, and `Kf=1.0` to preserve safe acceleration and braking tracking. These three gain settings are hidden on those vehicles, and previously stored values are ignored by control. `LongActuatorDelay` remains visible and effective.

| Setting | Default | Stored range (step) | Actual scale | Role |
|---|---:|---:|---:|---|
| `LongTuningKpV` | 100 | 0–200 (5) | ×0.01 | Immediate proportional response |
| `LongTuningKiV` | 0 | 0–2000 (1) | ×0.001 | Accumulated correction for persistent error |
| `LongTuningKf` | 100 | 0–200 (5) | ×0.01 | Feedforward from target acceleration |
| `LongActuatorDelay` | 20 | 0–200 (5) | ×0.01 s | How far ahead in the plan to compensate for response delay |

> [!IMPORTANT]
> The displayed `LongTuningKiV` title says `×0.01`, but `longcontrol.py` currently applies **×0.001**. Stored `100` is Ki `0.100`, not `1.00`.

Hyundai, Kia, and Genesis do not read the stored `LongTuningKpV`, `LongTuningKiV`, or `LongTuningKf` values. Toyota/Lexus also ignore and hide these three settings. Their dedicated vehicle controller corrects acceleration tracking, so the common controller passes the target through with `Kp=0`, `Ki=0`, and `Kf=1`. Stopping control and acceleration limits remain active. On other brands, the overrides apply only when the vehicle's base longitudinal tune has a single Kp point and a single Ki point. Multi-point vehicle tunes retain their defaults. These gains are also not the primary controller when stock SCC controls acceleration and braking.

Volkswagen MEB vehicles, including ID.4, use a single base Ki point of zero, so all three gain settings apply. Previously saved values also apply; the default stored values `100/0/100` produce `Kp=1`, `Ki=0`, and `Kf=1`. Updating does not reset saved gains.

- Raising Kp corrects present speed error more strongly; too much can oscillate.
- Raising Ki removes persistent error faster; too much can accumulate into overshoot.
- Raising Kf commands more for the same target acceleration in both acceleration and braking directions.
- Raising delay uses a more future plan point and acts earlier; too much can lead the real car and surge.

On other brands, tune delay first only if acceleration and braking are both consistently late, in 0.05-second steps. Then consider Kf, Kp, and finally Ki. Restore the saved profile immediately if oscillation appears.

### `TraverseCoastBrake` · No friction brake for weak braking (Traverse)

Default `0` (off), `1` (on). Test feature; it works only on a Traverse (SDGM camera harness) with openpilot longitudinal control. On other cars or with stock cruise the saved value changes nothing. It applies within about 0.5 s without a reboot.

On the camera-ACC GM cars, any deceleration request below 0 applies the friction brake. Once on the brake side the engine is also at its minimum torque (engine braking), and that alone covers a weak request. With this on, a request weaker than the speed's threshold gets no friction brake. The engine side does not change: while the existing gas/brake switching keeps a weak request on the gas side, the car rolls at zero torque rather than engine braking, and on an uphill with `LongPitch` on it may even send some gas.

| Speed | 14 km/h and below | 29 km/h | 43 km/h | 54 km/h | 72 km/h | 90 km/h | 108 km/h and above |
|---|---:|---:|---:|---:|---:|---:|---:|
| Threshold (m/s²) | 0 | −0.05 | −0.12 | −0.18 | −0.2 | −0.25 | −0.3 |

- From 0.1 m/s² stronger than the threshold the brake looked up is exactly what it is with the setting off. When braking grows out of the weak band, though, the first 0.4 s in which the brake fades in starts from the brake just sent, so it can start a few counts lower (an uphill at 29 km/h: 3, 7, 10 instead of 7, 10, 13). If gas comes in between, that fade carries on when braking resumes, and the difference of 1 to 4 counts can linger briefly below 14 km/h or just after the setting is turned off. In that 0.1 m/s² band the brake runs from 0 up to the normal value. At 72 km/h, for example, −0.15 gets brake 0, −0.25 gets 15, and from −0.3 the brake is the normal 30 and up.
- Stopping, soft hold and everything below 14 km/h use no threshold (only the fade difference above can carry over briefly).
- The thresholds come from Traverse logs of 2026-11-30 to 12-03 (88 km of openpilot longitudinal). Engine braking alone slowed the car by about −0.22 to −0.34 m/s² from 43 km/h up, and a weak friction brake of 10-30 counts added only 0 to −0.09 m/s² on top. The thresholds sit below that engine-braking deceleration.
- Replayed on the same logs, about 17% of the friction brake command time becomes 0 and about 24% of brake events disappear entirely. The brake removed is 9 counts at the median and 33 at most.
- Fuel barely changes (estimated around 1% or less), because the weak friction brake did not add much deceleration in the first place.
- Not yet verified on the road. If the car slows less on a downhill, openpilot's request grows until it passes the threshold and the brake comes back.

<a id="following-gap"></a>
## 5. Following gap

### Gap cycle levels

`CruiseGapLevels` sets how many levels the gap button cycles through. The minimum is 2; the maximum and default are the vehicle-supported count. Four-level vehicles offer 2–4, and three-level vehicles offer 2–3.

- 2 levels: TF1↔TF2.
- 3 levels: TF1→TF3→TF2→TF1.
- 4 levels: the existing TF1→TF4→TF3→TF2→TF1 sequence.

Changes apply on the next gap-button press. If the current level is outside the new range, the first press selects the configured maximum. Unused TF and gap-specific following responsiveness values are preserved. Holding the gap button still changes driving mode. This applies with openpilot longitudinal control; stock ACC retains its own levels.

On GM (Chevrolet and others with the stock camera), the first press of the wheel's gap button does not change the level; it only opens the cluster's gap menu. Presses while the menu is up (within 3.5 s of the last press) change it one step each. The stock cluster and StarPilot work this way, and changing on every press left the comma one step ahead of the cluster (a 2026-11-23 Bolt ACC w Pedal log). Remote gap presses (Carrot Web, Bluetooth and so on) still change it at once.

### Four base time gaps

Multiply stored values by 0.01 seconds. All four range from 40 to 300 in steps of 5.

| Longitudinal personality | Setting | Catalog default | Time |
|---|---|---:|---:|
| aggressive | `TFollowGap1` | 110 | 1.10 s |
| standard | `TFollowGap2` | 120 | 1.20 s |
| relaxed | `TFollowGap3` | 140 | 1.40 s |
| moreRelaxed | `TFollowGap4` | 160 | 1.60 s |

Hyundai/Kia configurations can expose all four personalities. Other vehicles can be limited to three. A time gap is not a fixed distance: at 100 km/h, 1.20 seconds is about 33 m before braking-distance and fixed-distance terms are included.

### Actual application order

1. Use the base TF of the cruise-gap level selected with the button.
2. Apply the speed TF multiplier and driving-mode adjustment. Lead response levels 4–5 use the same calculation.
3. Hold baseline TF against reduction during braking, then add `TFollowDecelBoost` once.
4. Apply TF increases gradually. Release extra deceleration margin at 0.10 seconds per second.

### `SpeedTFFactor` · Speed TF multiplier

Increases the selected base TF linearly with speed. Range `10–30`, default `10`, step `1`. The screen shows `1.0×–3.0×`.

- `10`: no speed adjustment.
- `20`: 1.0× when stopped, 1.5× at 50 km/h, 2.0× at 100 km/h and 3.0× at 200 km/h.
- Higher values give a longer TF at the same speed. Following responsiveness is unchanged.

With base TF 0.50 seconds and setting 20, TF is 0.50/0.75/1.00 seconds at 0/50/100 km/h. Driving-mode and deceleration adjustments follow. The speed-adjusted result is not clipped to the largest TF1–4 setting or the former two-second cap.

The former `EnableSpeedTF` setting is removed; its value is not converted to the new multiplier. The new setting starts with no speed adjustment. Existing base TF and common following responsiveness values are retained.

### Target following-distance marker

The bar on the driving path and its `25 m` label show the current following target. They include speed TF, relative-speed/stopping-distance adjustments, response-dependent extra headroom, and permitted lane-change/cutout relief.

The bar is hidden without a valid lead. With two leads, it shows the more restrictive following reference. It is not the measured lead distance or a guaranteed safety boundary. The selected button level does not change automatically.

### `DynamicTFollowLC`

This setting permits bounded relief of the old lead's following-distance requirement after predicted body clearance. It does not reduce the common TF or acceleration-change costs during a lane change. Range 20–100, step 5.

- `100`: no additional relief for the old lead.
- Lower values: more relief after confirmed departure.
- `80` and below: the same cap. Legacy values such as `50` or `20` no longer substantially shorten TF.

The catalog and initial Params default are both `100`. Invalid values, including `0`, disable additional relief. Establish baseline behavior at `100` and change one step at a time. Lower values do not mean faster acceleration in every lane change.

Relief requires measured lateral movement, continuous observations of the same lead, predicted body clearance, and sufficient selected leadTwo spacing. It starts only after predicted clearance plus 0.35 seconds. The cap is the smallest of 20% of base TF, 0.25 seconds, and 4 metres. Current leadOne/leadTwo retain normal TF.

A blind-spot warning, cancellation, changed or missing tracks, missing pose data, or a missing normally selected second lead blocks additional relief. A lane that appears empty does not authorize earlier acceleration without sufficient observations. This setting does not replace lane-change permission checks or checking rear traffic.


The normally selected leadOne/leadTwo at lane-change entry form the reference pair. If either selected lead changes or disappears, additional acceleration relief stops for the rest of that maneuver. Braking uses only the currently selected leads; side radar candidates and stored entry vehicles never become additional braking obstacles.

### `TFollowDecelBoost`

The margin is added once to baseline TF and does not accumulate during sustained deceleration. As braking eases, or the setting is changed to zero, applied extra margin releases at 0.10 seconds per second. Increasing braking margin is not delayed by this release rate.

The default is `0%`, which adds no extra time gap based on deceleration strength. Existing saved vehicle settings are preserved after an update.

At ego acceleration around -0.2 m/s² or below, the code first prevents speed adjustment from reducing the target gap. This prevention works even when the setting is zero. The setting then adds gap based on deceleration strength.

At `TFollowDecelBoost=50`, the addition is approximately 0.03 s at -0.3 m/s², 0.125 s at -1.0 m/s², and a maximum around 0.25 s at -2.5 m/s². Range is 0–100 in steps of 10.

<a id="lead2-predecel"></a>
### `Lead2Predecel` · Prepare for the car ahead of the lead (GM cars with a radar, default off)

The GM stock radar may see under the lead to the car ahead of it (on the Traverse it often does). When that car brakes, the lead cannot drive through it and will soon have to brake too. With this on, your car slows down only as much as needed before the lead brakes (2026-12-06).

- **When:** the lead (within 60 m) and a same-lane car more than 6 m beyond it (within 80 m) have been held by the radar for over 1 s, and the car ahead of the lead, moving at 2 m/s (7 km/h) or more, decelerates harder than -1.0 m/s² for over 0.4 s. The 1 s and 0.4 s are counted on new radar measurements (a measurement sent again does not count). Your speed must be 20 km/h or more.
- **How much:** it works out how hard the lead must slow to stay behind the car ahead of it, then only what your car needs to keep its gap (6 m + 1 s) to that slowing lead. Where a gap is already shorter than that, the shortfall (up to 2 m) may close further as the normal control's job, and it only keeps it from closing more than that. At most -1.0 m/s². It goes down from the last acceleration target no faster than 1.5 m/s² per second and, where it was what set the acceleration target, lets go at 1.0 m/s² per second; while the normal control was braking harder it never asks for more than the need. If the car is already slowing that much, nothing changes.
- **What it never does:** add acceleration or weaken existing braking. When the lead really brakes and the normal control slows harder, that is followed as it is, and the speed target and the next plan are left alone too. It caps the final acceleration target after the plan is made, as the signal stop prepare does. An MPC acceleration ceiling like the cut-in pre-deceleration's was not used: with a lead close ahead it hardly changes the plan.
- **When it stops:** when the car ahead of the lead decelerates less than -0.5 m/s², is not seen for over 0.5 s, the lead changes or drops off the radar, or radar measurements stop coming for over 0.3 s, one is already over 0.3 s old when used, or the radar data is invalid (a lead let go for dropping off the radar or for such a radar problem is blocked as below). While on, a car seen between the lead and the car ahead of it becomes the car ahead of the lead (the nearest one). If it ends, or 3 s pass, before the lead has slowed to -0.3 m/s², it does not come back for that lead until the car ahead of it has recovered or gone for over 1 s (so a car in another lane taken for it asks only once). At most 6 s at a time. A turn signal, a lane change or Experimental mode lets it go gradually; the gas or brake pedal or a standstill at once. Turning the setting off takes effect after about 1 s.
- **Limits:** works on GM cars with a radar under openpilot longitudinal control (every GM car since 2026-12-06, the Traverse only before). In the current code that is the Traverse with its radar stream, gateway (OBD-II harness) cars where the comma replaces the ASCM such as the Volt and Malibu, and the Malibu fitted between the ASCM and the powertrain (ASCM_INT) with a SASCM and the radar stream. Other camera-harness cars such as the Bolt EUV, Silverado and Equinox do not read the radar, so it changes nothing there. Other brands do not show the setting and it does not run there. Without a radar or with stock cruise (no openpilot longitudinal control) it can be turned on but changes nothing, nor on a car whose radar does not see past the lead, as it never finds the car ahead of it. All the figures below were measured on the Traverse; how well other GM cars' radars hold the car ahead of the lead is not yet checked in a real car. Behind a truck or a lead farther than 60 m the car ahead of it is rarely seen, so nothing happens. Replaying this code over 210 Traverse segments (about 205 min): in the 66 min under openpilot longitudinal control it fired 8 times, the lead followed harder than -1.18 m/s² every time, 5 times it slowed more than the plan by over 0.05 m/s² (at most 0.52 m/s², at most 3.1 km/h of speed), once by at most 0.04 m/s², twice not at all. Counting manual driving too it fired 16 times; twice the lead did not reach -1.0 m/s². Once the lead reached -0.87 and it braked up to 1.00 m/s² more than the plan for 1.6 s; once the lead only reached -0.36 and it was on for 0.8 s without adding any braking. The replay caps the recorded plan, so the effect of closing in less is not in it, and old logs do not record when the radar measured, so the radar measurement logged just before each radarState stands in for it. Mostly openpilot was already slowing that much and little changes; the difference is where the car ahead of the lead kept slowing while openpilot braked hard late. Replaying 12/01 11:46 through the comma's real MPC, the lowest acceleration target went from -1.93 to -1.39 and the smallest gap from 7.1 m to 9.2 m (the other cars moving as recorded). Not yet checked in a real car.
- **Logs:** `longitudinalPlan.lead2PredecelCut` (how much this feature lowered the acceleration target this plan, 0 when it did not; a later signal stop prepare lowering it further makes the final difference smaller), `lead2PredecelTarget` (the needed acceleration worked out, 0 when none), `lead2PredecelTrackId` (the radar id of the car ahead of the lead, -1 when off).

<a id="cutin-early-brake"></a>
### `CutInEarlyBrake` · Slow early for a close cut-in (GM cars with a radar, default off)

When a car from the next lane cuts in close, openpilot usually takes it as the lead about 1 s (0.4-1.7 s) after its body starts crossing the line. By then about 1 m of it is already in the lane, and after taking it openpilot slowed only gently (-0.4 to -0.8 m/s²), so the time gap closed to 0.7-0.9 s (Traverse logs 12/01-06; 12/06 12:45 at 63 km/h, 15 m -> 11.6 m). With this on, the radar sees the car coming in and your car starts slowing a little before it is taken as the lead (2026-12-07).

- **When:** a car the radar holds beside or in your path meets all of the below. Time is counted on new radar measurements (a measurement sent again does not count).
  - 7-25 m ahead, with your car at 4 m/s (about 14 km/h) or more
  - its center now 1.75-2.65 m from your path (at the line, not yet in), and 2.9 m or more out within the last 2 s (it came from the next lane)
  - it came in by 0.5 m or more over the last 1 s (from its first measurement in that second), with 85% or more of its moves, seen about every 0.1 s, really coming in (a move that stays put or goes out does not count as in, even by a few mm; a car that holds by the line and then jumps in, or keeps moving back out, is left out; one move out within the 15%, say one in seven, still lets it turn on even if it was the last)
  - it moves at 2 m/s or more and does not pull away faster than 2 m/s (stopped objects, oncoming cars and fast-receding cars are left out)
  - a time gap under 1.5 s or a time to collision under 5 s
  - not more than 2 m past the current lead, and not a car openpilot has already taken as the lead (`leadOne`, `leadTwo`)
  - your turn signal and lane change off for 3 s or more (counted on through a pedal press or a radar outage)
- **How much:** -0.3 m/s² at a 1.5 s time gap (or 6 s to collision) to -1.2 m/s² at 0.6 s (or 2 s), in proportion between, the stronger of the two; with several cars, the strongest. Like Prepare for the car ahead of the lead, it caps the final acceleration target after the plan is made: it goes down from the last acceleration target no faster than 1.5 m/s² per second and, where it was what set the target, lets go at 1.0 m/s² per second. With both on, the deeper cap wins and neither goes down faster than its own rate.
- **What it never does:** add acceleration or weaken existing braking. When the normal control slows harder, that is left as it is, and so are the speed target, the next plan and coasting. It never requests a stop.
- **When it stops:** once openpilot takes the car as the lead it hands over; the MPC plans on from the deceleration this commanded. It lets go when the car goes back out to 2.9 m or 0.3 m back from the closest it came, is missing from a new radar measurement's lists (lost, or hidden behind a nearer car; its history is dropped too), pulls away faster than 2 m/s, or 2.5 s after it began. A car it let go of does not turn it on again until its track restarts. A radar id whose range, side position or relative speed jumps in a way its motion does not explain is taken as another car and its history starts over. Your turn signal or lane change, Experimental mode or a stopping plan lets it go gradually; the gas or brake pedal or a standstill at once. No new radar measurement for over 0.3 s, one already over 0.3 s old when used, or invalid radar data ends the request at once and clears the history (a cap in force eases out). Turning the setting off takes effect after about 1 s.
- **Limits:** works on the same cars as Prepare for the car ahead of the lead (GM cars with a radar under openpilot longitudinal control). Other brands do not show the setting and it does not run there. The rule was set from Traverse logs only. Replayed on the real radar lists of the Traverse logs from 12/01-06 (about 4 h), with the times it rests (openpilot longitudinal control off, a pedal, standstill), it turned on for 2 cars that really cut in (12/02 19:46, 12/06 12:45), 0.89 s and 0.75 s before openpilot took the car as the lead, and never for a car that did not cut in. Of the other cut-ins, two (12/05 16:50 and 16:51) came while the driver drove with openpilot longitudinal control off, and one (12/06 13:19) while the driver held the accelerator, so it stayed off (it rests on purpose then). Put back through openpilot's longitudinal planner (MPC), the two scenes kept 1.9-2.4 m more at the closest (12/06 12:45: 4.1 m -> 5.9 m, time gap 0.24 s -> 0.36 s) with the hardest braking the same (12/02: -0.57 m/s²) or softer (12:45: -1.15 -> -1.07 m/s²). That replay moves the other cars as logged, so a real car may react differently. To stay clear of false starts nearly every move has to come in, so a car that holds by the line before coming in, or hesitates on the way, may not turn it on. A nearer car on the same side can hide a car cutting in beyond it from the radar lists. Highway trucks and junctions were rare in the logs. Not yet checked in a real car.
- **Logs:** `longitudinalPlan.cutInEarlyCut` (how much this lowered the acceleration target this plan, 0 when it did not), `cutInEarlyTarget` (the deceleration asked for, 0 when off), `cutInEarlyTrackId` (the car's radar id, -1 when off).

For a clean baseline, use `SpeedTFFactor=10`, `DynamicTFollowLC=100`, `MyDrivingMode=3`, and `MyDrivingModeAuto=0`. If the result is still wrong, check the base gaps, stop distance, selected personality, and radar lead before adding dynamic features.

<a id="lead-response"></a>
## 6. Following responsiveness

Use `LeadAccelResponse` to adjust response to a lead starting, accelerating or being approached. Its range is 0–5; the default 0 disables acceleration boost and recovers extra TF most slowly.

### `LeadAccelResponseTF1`–`LeadAccelResponseTF4`

Assigns following responsiveness to each cruise-gap level. Range `-1–5`; the default `-1` is displayed as **Use common**.

Changing the cruise-gap level with the button while driving applies that gap's response. Switching gaps does not change the saved common value.

- `-1`: use the common `LeadAccelResponse` value.
- `0–5`: use this value at this gap. `0` is an explicit override, not inheritance.

For example, set TF1 and TF2 to 50 and their responses to 5 and 3. Both use the same base following time, while the button changes response. The selected response controls both acceleration boost and recovery of extra headroom. A response-level change reinitializes headroom under the new response. The speed multiplier applies to every gap.

### `LeadAccelResponse` · Common value

Sets lead-start and acceleration response for gaps configured to use the common value. Levels 1–3 soften small changes and response near the target gap; level 4 is quick and level 5 retains the immediate maximum response. The selected TF remains the reference; a separate lead-jerk adjustment no longer expands or shrinks TF.

The table below describes the **effective response level after the mode cap**, not necessarily the stored choice.

| Level | `aChangeCost` at full boost | Multiplier on existing jerk cost |
|---|---:|---:|
| 0 Relaxed recovery | 200 | 100% |
| 1 Most gradual | 190 | 95% |
| 2 Gentle follow | 170 | 85% |
| 3 Balanced follow | 130 | 70% |
| 4 Urgent follow | 36 | 35% |
| 5 Maximum follow (test) | 10 | 15% |

With sufficient input, levels 1–4 ramp boost entry over 0.80/0.60/0.40/0.15 seconds. Boost scales down when distance margin is below 2.0/1.5/1.0/0.5 metres respectively, or the acceleration signal is small. The table gives full-boost costs; small changes stay closer to baseline costs. Level 5 has neither fade nor entry delay. Vehicles previously using DynamicTFollow may feel different because its additional TF reduction and jerk boost are removed.

Acceleration boost at every level requires normal ACC, no accelerator override or stop request, and a stable radar lead. Levels 1–2 use lead0/lead1 sources; levels 3–5 also support cruise. Cruise requires more than 1 km/h of set-speed headroom. Lead acceleration must exceed 0.1 m/s²; levels 1–4 with a lead source also require relative acceleration above the 0.1 m/s² deadband. Existing relative-speed and level-specific prediction gates remain active.

Boost ends immediately at the TF target distance, when lead acceleration ends, or when closing-speed conditions fail. A changed lead restarts gradual entry at levels 1–4. Level 5 retains the −0.2 m/s relative-speed floor and 0.5-second prediction condition. All levels disable boost during lane-change starting/finishing, blended mode, and vision-only lead tracking.

Every response level uses TF with speed and driving-mode adjustments. The former levels 4–5 speed-TF bypass is removed. `CruiseMaxVals`, curve, cut-in, lead-distance and danger-distance limits, and deceleration preview remain active. No acceleration is added after MPC. This setting does not change `AChangeCostStarting` or PID gains. Lower levels do not delay braking required by an urgent approach.

Deceleration preview operates independently of the response level. During active control, remaining correction releases progressively when relative acceleration eases or the lead switches between radar and vision or disappears. Accelerator or brake intervention and longitudinal control exit clear it immediately. Crossing zero relative acceleration does not remove the correction in one step. New hard-deceleration requests retain the existing preview attack rate and braking bounds.

Levels 0–4 initially capture half the excess over the base following distance when acquiring a radar lead. While the lead is pulling away, existing headroom is retained and a larger candidate replenishes it gradually. Headroom remains available even after lead acceleration ends if the gap is still opening, then recovers gradually as relative speed settles. Base TF plus extra TF is capped at 2.5 seconds without reducing a larger base TF. Two filter stages smooth the recovery rate, most gradually at level 0. MPC predicts future headroom with the same capture and recovery rules. Holding and low-speed recovery restrictions apply within the distance band below. Level 5 adds no extra TF. This replaces the previous relative-closing-speed distance allowance rather than stacking with it.

Headroom applies to a stable radar lead in normal ACC. Accelerator override, disengagement, forced deceleration and lane changes disable it. Unlike acceleration boost, it also applies at level 0 and during stopping. Target loss/replacement or a level change does not transfer the old allowance.

Acquisition allowance ramps in over 0.8 seconds with zero slope at both ends. Afterward, measured relative speed filtered with a 0.3-second time constant above 0.2m/s holds or replenishes headroom subject to the distance band below. The internal headroom target rises at no more than 0.5 TF seconds per second, and applied extra TF follows it smoothly. Candidates are absolute targets, not repeatedly added increments.

When relative speed settles or the gap closes, two filter stages recover the headroom. Applied TF retains its rate of change across hold, replenishment and recovery; ongoing replenishment can briefly continue raising it before it falls. A newly acquired slower or stopped lead can receive initial headroom without an opening gap. Outside the distance band, headroom also recovers for a stopped lead.

| Level | Base recovery time scale | Extra TF |
|---|---:|---|
| 0 | 5 seconds | Active |
| 1 | 4 seconds | Active |
| 2 | 3 seconds | Active |
| 3 | 2 seconds | Active |
| 4 | 1 second | Active |
| 5 | — | None |

Define `D = ego speed × base TF + configured stopping distance`, excluding additional headroom. At actual gaps up to 1.2D, existing hold conditions apply. Between 1.2D and 1.5D, the retained headroom target and replenishment rate decrease smoothly while low-speed recovery restrictions ease. At or above 1.5D, recovery uses the table’s time scale even while the gap opens or the lead is stopped. Live state and MPC prediction use the same rule.

Within 1.2D, lead speed at or below 0.3m/s holds extra TF. From 0.3 to 5m/s, recovery strength increases linearly with lead speed; at 5m/s and above the table applies. Starting with equal recovery states and no new capture, roughly 41% remains after the listed time scale. Recovery begins with zero slope, builds gradually, then tapers. For a stopped lead, the extra-TF distance term shrinks with ego speed toward normal stopping clearance.

Capture uses actual distance minus the base target distance, with a 1m/s minimum divisor at low ego speed. Without excess over the base target including braking-distance terms, there is no new extra TF. Only the MPC comfort reference changes; physical lead positions, base TF, danger constraints and braking limits stay unchanged. Temporary TF does not guarantee a particular braking onset or ride quality. Ego-deceleration `TFollowDecelBoost` remains separate existing TF processing.

Lead response uses the final level after the mode cap. A selected 5 uses level 3 in Safe or level 2 in Eco, including that level’s gap-recovery headroom. No separate mode-specific jerk adjustment or former Safe-only acceleration taper is stacked on top. Level 5 in Normal and High retains maximum response.

### Adjustment sequence

1. Keep driving mode and time gap fixed, and use `LeadAccelResponse=0` to check gradual gap recovery without acceleration boost.
2. Adjust `LeadAccelResponse` one level at a time to change response to a lead starting or accelerating at the selected gap.
3. Compare launch response, acceleration settling during approach and deceleration in the same driving mode at similar speeds and lead conditions.
4. Restore the previous value if surging or unintended acceleration appears.

<a id="carrot-cruise"></a>
## 7. Carrot cruise

### `CruiseEcoControl`

Designed to encourage HEV EV-mode behavior, but the code has no vehicle-type restriction. When ego speed is more than 3 km/h below a set speed above 20 km/h, this value is temporarily added to the planner target. The correction ends after ego speed exceeds the original set speed.

For set speed 100, ego 96, and a value of 2, the temporary target is 102 km/h. Range is 0–10 km/h; zero disables it. This changes the target, not the maximum acceleration, so driving mode and the acceleration table still matter.

### Cruise coasting margin (`CruiseCoastingPercent`)

Relaxes cruise braking that would bring a small overspeed back to the set speed. The default is **0%**, the range is **0–10%**, and the step is **1%**. **0% retains existing control.**

- Does not raise the set speed or MPC target, disable SCC, or add positive acceleration commands.
- For a 100km/h set speed and a 5% margin, braking relief applies between 100 and 105km/h. It does not accelerate the vehicle to 105km/h.
- Relief eases in over the first 10% of the band; normal braking returns over the final 40%. In this example, relief increases from 100 to 100.5km/h and braking returns from 103 to 105km/h. The ceiling is a brake-restoration threshold, not a guaranteed maximum actual speed.
- Applies only to ordinary cruise with openpilot longitudinal control, a reference above 10km/h, and the set speed, margin setting and eligibility unchanged for at least one second. The physical-speed reference is fixed using the conversion ratio at entry; later ratio changes neither restart the wait nor raise the reference.
- Leads, cut-in candidates, stopping, curve acceleration limiting, ATC, lane changes, and Experimental Mode prevent relief. A changed set speed or margin, or loss of eligibility, requires a new reference and another one-second wait.
- Navigation or other speed caps at or below the coasting ceiling prevent relief. External deceleration, pedal input, target changes, or invalid inputs give priority to normal control.
- Does not apply while `CruiseEcoControl` raises the target or the existing CarrotCruise acceleration-limiting mode is active. This setting is separate from `CarrotCruiseDecel`.

Adjust under Settings > Driving > Accel & Drive Mode > Carrot Cruise. Changes are read approximately once per second while running. Increase the margin to allow more overspeed before normal braking returns, or select 0% to restore existing control.

A zero SCC acceleration request does not guarantee zero regeneration or braking. Actual regeneration and ride comfort depend on the vehicle; driving validation has not yet been completed.

### Conditions for `CarrotCruiseDecel` and `CarrotCruiseAtcDecel`

These are currently implemented only in the **Hyundai/Kia controller** and require all of the following:

- Carrot cruise state active
- No driver accelerator override
- Not in soft-hold or stopping state
- Speed above 10 km/h

Button, LFA, or paddle settings can activate the state.

### `CarrotCruiseDecel`

Range -1–200, step 10. Non-negative values are scaled by `0.01 m/s²`.

| Value | Behavior |
|---:|---|
| `-1` | If either planned or current requested acceleration is not decelerating, temporarily release longitudinal command for coasting |
| `0` | Use zero as the ceiling and gradually remove positive acceleration |
| `50` | Require at least about -0.50 m/s² |
| `100` | Require at least about -1.00 m/s² |
| `200` | Require at least about -2.00 m/s² |

For a positive value, the stronger deceleration of the planner command and override is selected. Command change is rate-limited to about 1.0 m/s² per second. The `-1` description can look like a global cruise-off option, but it is specifically a coasting path inside Carrot cruise conditions. If both planned and requested values are already below about -0.1 m/s², normal planning remains active.

### `CarrotCruiseAtcDecel`

This override applies only when an ATC turn point is 0–500 m ahead. Range -1–200, step 10:

- `-1`: leave `CarrotCruiseDecel` unchanged.
- `0–200`: use the numerically larger deceleration magnitude of the base and ATC values.

For base 50 and ATC 100, the turn section uses about -1.00 m/s². For base 100 and ATC 50, it retains the stronger base value.

> [!WARNING]
> A large positive setting can force stronger deceleration than the planner originally requested. Test only in an approved environment and in small steps.

ATC distance is carried by the internal `carrotMan` service message. That is an internal service name and does not indicate support for the former CarrotMan app or CarrotLink; neither is currently supported.

## Quick diagnostic order

1. Confirm that openpilot actually controls acceleration and braking on the vehicle.
2. Disable automatic driving-mode switching and dynamic gap to establish a baseline.
3. Verify radar lead distance, speed, and acceleration.
4. Change only the one setting directly associated with the symptom.
5. Repeat under similar speed, gap personality, and lead conditions.
6. Restore the saved profile when the result is worse or unclear.

Related: [Understanding Settings](settings.md) · [Tuning introduction](https://github.com/ajouatom/openpilot/wiki/Guide-Tuning) · [Carrot Web](https://github.com/ajouatom/openpilot/wiki/Guide-Carrot-Web)

## Code references

- `openpilot/selfdrive/carrot_settings.json`
- `openpilot/selfdrive/carrot/carrot_functions.py`
- `openpilot/selfdrive/controls/lib/longitudinal_planner.py`
- `openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py`
- `openpilot/selfdrive/controls/lib/longcontrol.py`
- `openpilot/selfdrive/controls/radard.py`
- `opendbc_repo/opendbc/car/hyundai/carcontroller.py`

### Following distance during shared braking

ACC does not separately remember the distance at braking onset or hold that distance after stopping. Every following-response level uses current speed, the selected TF and the lead braking-distance prediction. Existing opening-gap extra TF remains available only at levels 0–4; it is separate from retaining a braking-onset distance.

With ample measured and predicted clearance, ACC may temporarily relax the comfort TF reference by up to 0.4 seconds, with a 0.7-second reference floor. This is automatic and does not change the saved gap setting. Closing speed, lead motion and predicted reserve must qualify; short gaps, stopped leads and constrained approaches receive no allowance. The reference floor is not a guaranteed safe following time or a brake limit. Original physical-obstacle and stopping constraints remain active, so strong braking can still be necessary. Actual vehicle clearance and ride comfort have not been validated for this change.

### Predicted departure of the lead vehicle

When a previously confirmed moving front vehicle is leaving your path and vision has switched to a farther vehicle, ACC can gradually reduce the following-distance demand for the future period after its predicted departure. The radar track and its measured distance and speed remain available.

The adjustment requires continuous measured outward motion and sufficient separation until the vehicle body clears the path. It affects only predictions after clearance plus 0.30 seconds, and is limited to half the selected time gap, at most 0.50 seconds or 8 m. Closer leadTwo vehicles, traffic stops, cruise limits, and the original collision-warning trajectory remain in the calculation. Loss of evidence cancels the adjustment; it does not operate during pedal override, in blended mode, or for stationary or strongly braking leads. See [radar behavior](radar.md).
