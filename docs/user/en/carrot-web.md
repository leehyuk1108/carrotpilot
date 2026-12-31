# Carrot Web User Guide

[한국어](../ko/carrot-web.md)

Carrot Web is a local web interface for viewing and managing HLPilot from a phone, tablet, or PC connected to the same network as the device. It provides driving status, settings, logs, updates, and diagnostic tools.

> [!WARNING]
> Do not operate Carrot Web while driving. Change settings, select logs, enter terminal commands, and run tools only after parking safely.

## Connecting

1. Connect the HLPilot device and your browser device to the same Wi-Fi network or hotspot.
2. Find the HLPilot device IP address.
3. Open `http://device-IP:7000` in the browser.

Example: `http://192.168.0.25:7000`

Select the white carrot icon on the device to show a large QR code for its current address. On C3, use the bottom-left button; on C4, use the bottom status-icon row. Scan it with a phone on the same network to connect. If the device IP changes while the QR screen is open, both the QR code and displayed address update automatically. Long addresses scale to fit instead of being shortened. The last QR refresh time appears below the address as numeric `HH:MM:SS`, with the 30-second auto-close countdown on the right. Tap the QR screen to close it, or leave it open and it closes when the countdown reaches zero.

Carrot Web is a local device-management interface. Do not expose it directly to the internet or give its address, a remote-support link, or terminal access to an untrusted person.

### First-run guide

On a freshly installed device, opening Carrot Web the first time shows a short guide. A device already in use (a car was chosen, a setting was changed, or a car was recognized) does not get it. Type `carrot web-intro` in `Terminal` to replay it as a preview; the preview saves nothing.

**A freshly installed comma (from 2026-12-21):** when the first boot after installing recognizes a new device, driving stays off, even with the ignition on, until the first setup is done. The comma screen shows a QR code, and next to it one step at a time that changes every few seconds (join the same Wi-Fi, scan the QR to set up on the web, the address to open by hand, drive as soon as it is done). Connect the phone to the comma's Wi-Fi and scan the QR to open this guide. It then asks only what driving needs (language, car, HDA and driving control or long control, lane change, legal notice) and skips Bluetooth navigation, the external monitor, the settings mode, the C4 screen and the log how-to; those can be set up later in Settings. Tapping `Start` on the last page clears the QR from the comma screen and the car can be driven right away. If the comma has no Wi-Fi, a Wi-Fi icon takes the QR code's place; tapping it opens the Wi-Fi list right away. A device that has booted before, such as one that received this version as an update, is never held back.

**An updated device (from 2026-12-21):** a device already in use shows this guide once, as a walk-through, the first time the web settings open after an update. A `What's new` line sits on top, and like the preview nothing you pick changes a setting (the Bluetooth pages only show the current state). Closing it, or `Start` on the last page, enters the web settings and it does not come back; only an update that changes the guide a lot shows it once more. If you chose the log walk-through on the last page, it then runs on the real Logs page.

1. **Language:** Korean, English or Chinese. `Import settings` restores a backup file right away.
2. **Car:** choose the maker, then the model. The chosen car is used to recognize the car at the next start (`CarSelected3`). If it is not listed, or you are unsure, tap `Not listed · let it detect the car` at the bottom: nothing is written and the car is detected at start.
3. **HDA generation and driving control:** only for Hyundai, Kia and Genesis. Driving control is a set of settings matched to where the harness is connected, applied at the end. The questions mean nothing on other makers, so they are skipped. The server also refuses that set for a car chosen as another maker (or recognized as one at the last start) (from 2026-12-18).
4. **Let it handle speed too? (long control):** only for cars that are not Hyundai, Kia or Genesis, including a car left to detection (from 2026-12-21). `On · openpilot long` lets openpilot drive acceleration and braking (`AlphaLongitudinalEnabled` on); `Off · stock cruise` keeps steering only. It is applied at the end and takes effect from the next start. If the car and wiring do not support it, it switches itself off at start and the stock cruise stays in charge (on GM it is the value the Traverse, Bolt camera long and Malibu SASCM use). On some cars turning long control on disables the stock automatic emergency braking (AEB). The same toggle is under **Settings → Device** later.
5. **With the turn signal on:** `Change right away` (as soon as the next lane is clear), `Change on a nudge` (nudge the wheel that way to start) or `Don't change lanes` (the signal never changes lanes) (`LaneChangeNeedTorque` `0`/`1`/`-1`). Applied at the end.
6. **Outside monitor:** looks for an outside monitor plugged into the comma (from 2026-12-21). With a TURZX 9.2-inch plugged in it suggests `On · HLV cluster`, which at the end turns the external HUD on as the HLV cluster with automatic brightness and 20 frames a second (`ClusterHud` 1, `ClusterHudDisplayMode` 5, `ClusterHudBrightness` 0, `ClusterHudFps` 20). `Don't use it`, no monitor, or a 12.3-inch one (not usable as the cluster) leaves the external HUD settings alone. If you just plugged it in, tap `Look again`.
7. **Phone navigation:** `Over Bluetooth (recommended)` connects the phone for real over five pages, so the comma takes Tmap or Naver Map guidance over Bluetooth without Navdy (from 2026-12-21). ① Install the apps: a QR, `Open link` and `Copy link` go straight to `CarrotPilot navigation · Bluetooth` in the app drawer apps.hyuklee.cc. Scan the QR with the phone's camera (or tap `Open link` when viewing this on the phone) and install Wayon Navdy Bridge and Tmap or Naver Map. If the browser refuses to copy, the page shows the whole address to long-press and copy → ② allow the bridge's `Nearby devices` permission (Samsung: battery `Unrestricted`) → ③ **Bluetooth connection:** the page reads the comma's Bluetooth every second and shows one thing to do. With Bluetooth off it offers `Turn Bluetooth on`; `Allow (2 min)` shows the comma's name and the time left; tap that name in the phone's Bluetooth list and both show the same six digits; tap `Pair` on the phone and `Confirm` on the page, and `Bluetooth connected!` appears with the phone's name. A phone already paired passes right away, and `Add another phone` pairs one more. Leaving the page closes the find-me window it opened → ④ **Navigation link:** entering this page switches the navigation input to Bluetooth on the spot (`CarrotNaviSource` 2); open Tmap or Naver Map on the phone and the page shows the bridge reaching it (`Navigation connected!`). If the bridge app is not seen, two phones carry it, or the link drops, it says why, and after 40 seconds it lists four things to check → ⑤ the reboot note. Pages ③ and ④ unlock `Next` once they work. `Later` under pages ①–④ leaves the Bluetooth guide for the next step: nothing changes (a navigation input switched on page ④ goes back to what it was), and the last screen says in one line how to do it later (set Navigation Input to Bluetooth in expert settings, connect the phone under **Tools → Bluetooth**). Guidance arrives once carrot_serv restarts, so the last screen also offers `Save and reboot`; while engaged the reboot is refused and the screen says so. `Not now` on the first choice does the same as `Later`. Over remote access the steps are the same, but the phone to connect has to be near the comma. The preview only reads the state and changes nothing.
8. **Settings view:** `Beginner (recommended)` or `Expert`. See [Beginner mode](#beginner-mode) below; switch any time at the top of Settings.
9. **Legal notice**
10. **Reading the comma screen:** numbered pins on a real comma 4 driving screen (default new ui) explain driver monitoring, the wheel (green while steering), the slow-down reason badge (CAM, SECTION, BUMP and so on), the torque bar, the path and a car in the blind spot. One more page covers what the picture lacks: the MAX set speed, the lead bar (green radar, blue camera) with speed difference and distance, the orange wheel with ! (take the wheel now) and the stop timer. A comma 3, whose screen differs, skips it.
11. **Sending logs:** after two pages (while driving remember the time, place and what happened → park and check Wi-Fi or a hotspot) the guide checks whether the comma has drives to send (from 2026-12-21). If it does, `Do it together (recommended)` puts a bubble and a ring on the real Logs page after the guide, pointing at one thing at a time: `Logs` → `Dashcam` → `≡` at the top right → `Upload recent 2` → `Default: qcamera + rlog` → a kind and one line under `What went wrong?`, then `Send` → sending → `Upload complete 2/2`, then `Close`. You tap everything yourself and it really sends, so it suggests writing ‘practice’ as the reason. Cancelling a window or tapping elsewhere lands back on the right step, and `Stop` in the bubble ends it any time. If you chose `Save and reboot` on the last screen, it starts when Carrot Web opens again after the reboot. With no drives yet, or if you prefer, `Show pictures` shows the picture pages (`Logs › Dashcam` → `≡`, `Upload recent 5` and `Default: qcamera + rlog` → knowing the time, tick that segment and the ones around it and `Upload selected` → the reason → `Upload complete 5/5`). The walk-through is always under **Logs → `≡` → `Walk me through sending logs`**. In the preview the final `Send` is intercepted and nothing is sent. See [Sending dashcam logs for analysis](dashcam-log-sharing.md).
12. **Ready:** finishing records completion on the device, so the guide does not come back. It lists, one line each, what this guide changes (long control, outside monitor, Bluetooth navigation, the log-sending walk-through).

The guide looks like the rest of Carrot Web (from 2026-12-21): the top bar holds `Back` and a progress bar, choices are rows in a card like Settings and Tools, and the way on is one orange button at the bottom. From the car to the settings view (steps 2–8) the top bar also has `Skip` (skip basic setup) on the right, which goes straight to the legal notice. A step passed without an answer writes nothing and the device keeps what it had; answers already given are applied (the car and HDA when picked, driving control, long control, lane change, outside monitor, navigation input and the settings view at the end). `Back` returns to a step to answer it; in a guide with several pages it steps back a page first. After restoring a backup, the car, monitor and navigation values are not written (the backup's stay) and only the settings view choice applies.

In the car list, the Cadillac CT6 (`CT6-2019 Advanced ACC`) used to show as a separate maker named `CT6-2019`. It is now under Cadillac. The car name itself is unchanged, so recognition is not affected.

## Pages at a glance

A wide display (a PC, a tablet, an unfolded Fold, a phone held sideways) shows the left rail, and Settings shows the groups on the left and the items on the right. A portrait phone shows the floating bottom bar and one column. Below 1000 px (an unfolded Fold) the rail is narrower, the Tools notifications pull down from the top and Logs stacks each route card. On very wide screens the settings items and the Tools cards keep a readable width.

| Page | Main purpose |
|---|---|
| Drive | Live road video, HUD and driving data, screen-recording control, and recorded-log replay |
| Settings | HLPilot and device settings, search, favorites, profiles, and change history |
| Tools | Vehicle and language selection, web layout, Git management, backup/restore, and system actions |
| Logs | Dashcam routes, playback, analysis and upload, plus screen-recording playback and download |
| Terminal | Device terminal and time-limited remote-support sessions |

Some controls or content may be absent depending on device type, driving state, branch, and browser capabilities.

Settings, Tools and Logs follow the phone's (browser's) light or dark setting by default; `Tools → Theme` can pin them to light or dark. Drive and Terminal are always dark. The bottom navigation is a rounded bar floating over the page; the current page is shown in bold.

## Drive page

The Drive page displays live video and driving state. Its usual layout contains road video and an auxiliary information area. Use `Tools > Web Settings` to adjust split direction, visible areas, and content.

### Live video and HUD

With `CarrotVisionEnabled` on, you can start the web camera view while the external HUD is enabled. Simultaneous video use may increase device load; if video stutters, stop the web camera view and compare.

- Select `Start Drive Vision` to begin connecting to the camera stream.
- The HUD on the video looks like the C3/C3X `new ui` 1 screen: current speed (KM/H) at the bottom centre, the round steering-wheel button at the bottom right with the `SET` speed and following-gap icon to its left, the LFA icon next to the speed (green when engaged, mint when only steering) with the APN badge, turn signals, blind-spot icons, and alert boxes along the bottom.
- When neither engaged nor steering, the video turns grey and dim, lane lines are hidden and the path is drawn grey. During a lane change the line being crossed disappears and the lane edges turn mint. In lane mode your lane edges are green.
- Values the web does not receive are not shown: the driver-monitoring icon, the standstill timer after a minute stopped, and the gas-override (blue) look. The lead-departed notice comes as a device alert (`StopDepartAlert`) and shows full screen.
- Enable or disable AR in `Tools > Web Settings`.
- If another browser owns the video stream, the page may say that it is in use elsewhere. Select `Use here` only when you intend to move the stream to the current browser.
- A parked device or unavailable camera/driving data produces a waiting state instead of live video.

The web video and HUD are reference displays. Always prioritize the vehicle's actual warnings and the road ahead.

With `ShowPathEnd` on, the lead car gets a rounded box and distance badges (radar and vision) like the C3 screen; they are hidden while neither engaged nor steering. The old web following-distance bar and its 25 m label are not part of the C3 `new ui` 1 screen and are no longer drawn. See [following-gap settings](cruise-gap.md#following-gap) for the gap itself.

### 3D View

On the Drive start screen, `3D View` (under `Carrot Vision`) replaces Carrot Vision with a 3D drive view (the scene of the Traverse Live phone app): road, lanes, nearby vehicles (cars, SUVs, vans, trucks, each in its own colour), pedestrians, brake lights, turn signals and blind spots, with your car shown as an SUV.

- Pinch with two fingers to zoom in and out, drag with one finger to look around, double tap to return to the default view. On a PC, use the mouse wheel to zoom and drag to look around. After the view changes, `↺ Reset view` appears at the bottom right.
- Top left: speed and gear, turn-signal arrows, an acceleration bar, the driving state, set speed, and the lead car's distance, speed, relative speed and time gap. Top right: time, outside temperature, steering angle and following-gap step. A distance/speed label follows the lead car.
- Cars beside and behind (GM cars with blind spot alert, such as the Traverse): while the blind spot alert is on, a car is drawn slightly see-through in that neighbouring lane. The alert message (0x142) carries, besides on/off, how many km/h faster that car goes (no distance), so a car coming from behind moves up at that speed, a car we passed falls back from where the front sensors last saw it, and a plain 'beside' with no speed is drawn next to us. The position is an estimate (Traverse drives: a car coming from behind reaches the front radar's spot 0.8 s early or late at the median). While the speed comes in it shows over the car as `+23 km/h`, at the bottom on that side while the car is still behind the view. Once the front camera or radar has the car, the estimated one goes.
- Speed limit, enforcement camera, next-turn distance and traffic light appear only when the carrot web is already receiving them for another view (such as Carrot Vision).
- The viewing device (phone or PC) draws it; the comma only streams data on `/ws/viz`, about 205 KiB/s per viewer.
- With the car off it shows `Connected to the comma · The drive view appears when the car is on`.
- `Close` (top right) disconnects and returns to the Carrot Vision start screen. Leaving the Drive tab also disconnects.
- `3D View` starts in fullscreen, and each tap on the view switches between fullscreen and its area (dragging, pinching and the double-tap reset work as before). The button left of `Close` (four corners) switches too. Carrot Vision (in its bottom-right button row), pretty mode and HLV mode have the same button. Where the browser refuses fullscreen (iPhone and others) it covers the whole page and the address bar stays.
- **3D View** can also be chosen as the area 1 or area 2 content in `Tools > Web Settings > Layout`; start it with that area's `3D View` button.
- The renderer (three.js) and vehicle models (Kenney CC0, about 1.8 MB) are downloaded from the comma once, on first start; no internet is needed.

### Pretty mode

On the Drive start screen, `Pretty mode` (under `3D View`) replaces Carrot Vision with the external HUD's layout 2.

- Every shape reads this car, then the road, then the way. This car: what openpilot is doing (a dot and words such as `자동 조향 · 차간 유지`), the speed as the largest number with the speed limit beside it, set speed with the following-gap step, gear, and an acceleration bar. The road: the model's lanes, road edges and planned path, nearby cars (the Navdy car, the lead in blue) with the lead distance, and alerts. The way: clock and outside temperature, the next turn and its distance, the map, then arrival, remaining distance and time (this drive's report when not navigating).
- Boxes are kept to a minimum; size of type sets what matters most. Color carries meaning only: green is openpilot acting (state, set speed, path), red is the speed limit and alerts.
- Layout by shape: a very wide screen (2.9:1 and up) shows the HUD as is. Landscape screens (1.5 to 2.9:1: 1920x1280 head units, 16:9 screens, phones on their side) use two panels, as a car's own screen does (Tesla and others): on the left a driving panel, an instrument strip (state, the big speed, beside it the limit, set speed with the gap, gears and acceleration) over a wide road; on the right the way, the map with the next turn laid over it, arrival / remaining distance / time in one line, and a music card (album art, title, artist, play state, progress); the clock and outside temperature sit in the top-right corner as on the HUD, and the fullscreen and close buttons there appear for a few seconds after a tap. Without a map, cards of one style stack from the top: the turn with arrival / distance / time (or this drive), the external HUD's vehicle card, and this drive in one line when there is room; a car that reports no readings gets this drive's top speed and hard accelerations / brakes in the trip card instead of a vehicle card. What each cell shows is picked in `Display > External HUD > Vehicle Card` (`ClusterHudVehicleSlot1`-`4`) and pretty mode follows it: Auto shows what the car reports over CAN in the order battery, coolant, intake air, generator load, fuel, oil life, up to four (the Traverse and the Malibu both give battery, coolant, intake air and generator load), or this drive's top speed, hard accelerations and hard brakes when it reports nothing; fuel also shows in the top-right status line. A picked value the car does not report shows `--`; Empty drops the cell. The taller the screen the more room goes to space rather than larger type (1920x1280 draws about a quarter smaller than a phone on its side). Icons (turn arrows, steering and cruise, temperature, alerts) are SF Symbols; squarish screens (0.7 to 1.5:1) put this car and the way on top with the road below; upright phones put this car and the next turn on top, the road in the middle and the map below.
- Navigation map: when the Carrot Navi map video comes in (the CarrotNavi app, or Naver / TMAP maps relayed by TMAP Bridge), it fills the way panel on landscape screens (the turn laid over its top) and sits under the road on upright phones, with arrival, remaining distance and time shrunk to one line beneath it. The map is cropped around our position marker (Naver's blue disc) so it sits in the middle across, zooming in up to 1.6x on wide areas to do so; Naver draws our position low to show the road ahead, so it rises only as far as the picture allows. Without a marker found (TMAP and others) the crop is central. squarish screens show it on the right only when there is room. If Carrot Navi is already playing in another area, pretty mode uses that video; otherwise it takes the stream itself, and since the stream goes to one screen only, Carrot Navi elsewhere pauses meanwhile.
- Music: what TMAP Bridge sends the comma (title, artist, album art, position) appears bottom left on landscape screens, as a band at the bottom on upright and squarish screens, and top left on very wide ones; it hides after 30 s without news (a minute when paused).
- Tap the view once to show `◐` (switch light / dark) at the bottom left and the connection line at the bottom right for a few seconds. It starts with the device's light or dark setting and remembers your choice on that device.
- This drive's report (distance, time, average speed, share driven by openpilot, top speed, hard accelerations and brakes) counts what the viewing device received while pretty mode was on; opened mid-drive, it counts from then. After the car has been off for more than 10 minutes the next drive starts a new report, so it can differ from the HUD's own report.
- Navigation and the speed limit appear only while carrotMan has a route. Nearby cars and the outside temperature need the GM camera and radar CAN (the Traverse and similar); other cars show only the lead.
- Cars beside and behind: as in the 3D view, a car in the neighbouring lane is estimated from the blind spot alert (drawn with the blind spot glow; its position is an estimate). The road shows from about 4 m behind us, so a car further back first shows only its speed, such as `+23 km/h`, at the bottom on that side.
- Turn signals and hazards: a round green arrow (SF Symbols `arrowshape.left.fill` / `arrowshape.right.fill`) flashes beside our car on the side that is on, as on the cluster, and that side's rear lamp lights amber with it. Hazards flash both arrows together and put a red hazard sign (`hazardsign.fill`) on the rear window. The comma sends only whether the stalk or switch is on, so the viewing device flashes on its own 0.8 s beat from the moment it came on (it can be a little off the cluster's ticking). Hazards show on the Traverse only (from its body control module).
- The viewing device draws it with Canvas 2D; the comma only streams data on the same `/ws/viz` as the 3D view (now with carrotMan navigation every 0.5 s). Without three.js it is lighter than the 3D view. The renderer (about 50 KB) and vehicle images (about 420 KB) are downloaded from the comma once, on first start.
- `Close` (top right) disconnects and returns to the Carrot Vision start screen. `Pretty mode` starts in fullscreen and each tap switches between fullscreen and its area (the button left of `Close` too); the layout follows the shape.
- The 3D view, pretty mode and HLV mode also work over remote access (from 2026-12-31). On a slow connection the picture changes less often but does not fall behind, and it uses the comma's LTE data (about 300 MB an hour) while it is open. The navigation map of the pretty mode and HLV mode is not shown there: it could take the map from the screen in the car. Only the camera video (drive vision) has a notice in place of its button: open it on the comma's network (hotspot or Wi-Fi) or over Tailscale.

### HLV mode

On the Drive start screen, `HLV mode` (under `Pretty mode`) fills the whole screen with the road and the cars around you (from 2026-12-28). HLV is short for HyukLeeView; it was called FFSD mode at first. The road, lane lines, road paint and traffic light come from the same data as pretty mode, and the text lies on top. Top left: the gears (P R N D) and fuel, the large speed, what openpilot is doing, the set speed with the following gap, the speed limit, and tell-tales for headlamps or hazards that are on; right beside the speed is the next turn (arrow, distance, road name). Top right: the outside temperature and the clock, with the navigation map video below them, without a frame. When there is no map video but the navigation sends the route's points, the way ahead is drawn as a blue line; with neither, that place stays empty. At the bottom centre a music card and an arrival card (arrival time, time and distance left, a progress line) stand side by side, one above the other on an upright screen. The progress line takes the first remaining distance received since this view was opened as the whole way, and shows slow traffic in orange and jams in red when the navigation sends traffic. Without navigation this drive (distance, time, share assisted) takes the arrival card's place, and an alert takes the cards' place while it lasts, as a sign and words without a box (from 2026-12-30 as on the HLV cluster). A critical one is larger, on a red glow; in `R` it stands above the car. When the car's speed stops coming the speed shows `--`. A small area shows only the speed, the state, the speed limit and the next turn. Fullscreen, `Close` and light / dark (`◐`) work as in pretty mode; the light or dark choice is remembered separately.

- Automatic camera: the road is drawn in 3D and the camera moves by itself. On the move it looks from behind the car, from further away at speed or on a wide road and from closer when slow or on a narrow one. 1.5 seconds after a full stop it rises within about 2 seconds to a view from above, and comes back down behind the car when you set off. In a bend or a turn it swings to the outside, by up to about 40 degrees, towards the way ahead, and comes back behind the car afterwards. In `R` it looks from above with more of what is behind.
- By hand: dragging with one finger turns around the car and changes how steeply you look down. Two fingers zoom when pinched, move the view when dragged together and turn it when twisted. With a mouse, dragging turns, dragging with the right button or `Shift` moves, and the wheel zooms. A double tap or `Auto view` at the bottom right returns to the automatic camera. While driving it also returns by itself 10 seconds after you let go; while stopped your view stays.
- Road ends: where the road ends there is a thin kerb line with a faint band outside it. On the light screen the road is the brightest and what is outside it a shade darker. With road paint coming in they are the ends the Jetson sees, otherwise the road edges of the driving model; when neither is sure they fade away.
- Cars and people around you: the front radar's distance and speed and the stock camera's type, width and sideways place are joined into one, and when one of them loses it for a moment the other goes on. Cars, trucks, motorcycles and people have shapes of their own; only the camera tells which it is (what only the radar sees is drawn as a car). With a Jetson connected and running, the Jetson also looks for cars, trucks, motorcycles and people in the comma's road camera and fills in only those that the car's sensors do not tell of. So the cars around you also appear on a car such as a Bolt, whose sensors tell nothing of the lanes beside it. Only what the front camera sees is shown: nothing right beside or behind the car (a car with blind-spot lamps draws one on the side that is lit). Distances can be off by about 10%. Pretty mode shows them too. Within 90 m ahead, cars and trucks are shown up to 9 m to the side, people and motorcycles up to 14 m (fainter and fainter from 12 m). This is for display: something can be missing or of the wrong type, so look around yourself.
- Lost data and the traffic light: what comes from the car, the controls, the radar and the Jetson is timed separately, and only what stops coming is taken off (speed, blind spot, steering and gap-keeping after 1.5 s; the radar's lead car after 0.5 s, when the model's own takes over). When the car's speed is lost the road slows to a stop. A red light does not mean that the lamp's colour was read: the driving model means to stop ahead, so it can also light up at a crosswalk or stop line without a traffic light. A green light is shown for 2 s only after a red one, and only when the navigation or the camera (with `SignalAssistMode` at 1 or more) reported green; otherwise the light just goes out. If a red light is reported after the green one, the green light and its seconds are taken off. Pretty mode does the same, except that it keeps showing the last speed, acceleration and gear instead of `--` when the car's data stops.
- Lines and headlamps: dashes are short and close together and come nearer as far as you drive. While you drive, the ends of dashes and road paint thin out like a brush stroke, longer the faster you go. Lines further than 40 m ahead or far to the side fade. With the headlamps on there is a short light at either front corner of your car, longer with the high beam (dark screen only).
- Elantra AD (`HYUNDAI_ELANTRA`): the tail lamps, the low and high beam and the brake lamps are lit as the car reports them, and the two lines of your lane are solid or dashed as the stock camera sees them (from 2026-12-30). A line that camera is not sure of is drawn dashed. The hazard lamps cannot be read on this car yet. In HLV mode our car is a 3D model of a white Elantra AD whose brake lamps (red), turn signals (amber, with the front lamps and the mirrors) and reversing lamps (white) each light up where they are on the car. The model is the one before the facelift (2015 to 2018), so the lamps of a 2019 car look different. All of this is for the screen only: lane changes, steering and speed do not use it.
- Blind spot alert: the ground of the neighbouring lane is not coloured. The line between your lane and that one turns red instead, from 13 m behind your car to 14 m ahead; a dashed line shows as a solid one over that stretch. The glow of the car beside you and its speed, such as `+23 km/h`, are the same as in pretty mode.
- Junctions: where another road meets yours its ground and the kerbs round the corners are drawn as one with your road, and at a T-junction a kerb closes the end of yours. Larger roads get a yellow line in the middle. When you stop before a junction the view from above moves further away so that the junction is on the screen. They are drawn only with the road map of Korea on the comma (**Tools → Navigation map**) and while road paint is shown, in pretty mode as well. The map has no road widths, so each kind of road gets its usual width, which can differ from the real one.
- Road paint (crosswalks, stop lines, arrows, lane numbers and so on) needs the external HUD to be on (`ClusterHud` 1, `ClusterHudDisplayMode` 1 or higher) with the Jetson as its display host (`ClusterHudOutput`). The cluster monitor need not be plugged in. Otherwise, and where the Jetson finds no lanes, the road is drawn from the lanes the driving model sees. It is for display only and can differ from the real road.
- In a browser without 3D drawing (WebGL) the same screen is drawn from a fixed view behind the car, which cannot be turned by hand.

### AR display and diagnostics

- Enabling **Show AR** in `Tools > Web Settings` overlays Carrot Navi driving guidance on the Carrot Vision video and requests additional real-time pose and position data only while it is enabled.
- **AR debug** shows sign, anchor, and draw counts plus the current blocking reason, and can copy or save its diagnostic history.
- The replay event timeline distinguishes recorded Carrot Navi connection changes, current and next maneuvers, lane guidance, road-safety alerts, average-speed zones, traffic signals, and intersection guidance.

### Layout

`Tools > Web Settings > Layout` controls:

- horizontal or vertical split;
- split view, Area 1 full screen, or Area 2 full screen;
- road video or another supported content type in each area; and
- swapping the two areas.

A fresh install starts with **Area 1 full screen** in both orientations: Area 1 is **Carrot Vision** and Area 2 is **Carrot Navi**, so the Drive page shows Carrot Vision full screen. Switching to Split divides landscape 70% / 30% and portrait 50% / 50%.

**Default** restores both orientations to **Area 1 full screen** with Area 1 Carrot Vision and Area 2 Carrot Navi.

Unavailable content reports waiting, recovering, unavailable, or unsupported. Changing the web layout does not change vehicle-control behavior.

### Remote

The remote button at the top of the drive screen's right-hand button stack (2026-12-16) opens the remote window over the screen. Press it again, the window's `×`, or `Esc` to close it. It shows in live drive only and hides in a recorded-drive replay.

- The top shows the driving state now: speed (the cluster's) and gear, what openpilot does (steering and speed, steering only, speed only, on and standing by, off), the set speed, the speed limit, the lane-change phase (waiting, moving over, finishing, and its side), the turn signals (the car's lever, the side the comma flashes through the OBD dongle and the car answered, marked `(comma)`, the hazards), blind-spot cars (BSD), the battery voltage, the OBD dongle link and openpilot's alert text. It reads the drive screen's live stream, which it keeps coming while the window is open even if Carrot Vision was not started. It redraws at most five times a second, only while the window is open; a hidden browser tab stops the stream until it shows again, and leaving the Drive tab closes the window. With no new data for over 3 s it says `Updates stopped` and clears the speed, gear, steering, lane-change, turn-signal and blind-spot lines. The car's own hazards do not show in this window.
- At the top of the bottom half are the cruise set-speed buttons `−5` and `+5`, with the set speed now between them (2026-12-16). They are always there, with no setting.
  - One press moves the set speed one step to the next multiple of 5 from the value shown (rounded), up or down: from 83, `+5` gives 85 and `−5` gives 80; from 85, 90 and 80. The unit is km/h on every car, and the number between the buttons is in km/h too. It stays within the set speed's minimum and maximum.
  - It is taken only while openpilot is engaged and sets the speed itself (openpilot longitudinal, such as the Traverse). Only a press made after the state that can take it was first seen counts; one made before, or with any moment from the tap until it is applied when it could not be taken, is dropped: pressed while the gas pedal was down (not applied after release either), or made before the current engagement began (pressed while off, then engaged with RES, say). The tap time is the earlier of the page's own estimate and the server's receipt. On a car whose stock cruise sets the speed nothing changes. When the newest state received at the tap says openpilot is off, the press is not sent and the window says why; the buttons are dimmed then too. The window's 'Off' follows the same rule (an openpilot state received within 3 s): with an older one it shows `-` instead of 'Off'. Nothing is sent while 'Off' is drawn either.
  - It starts from the lower of the set speed the window showed at the tap and the set speed when it is applied: if a road-limit change raised it in between (during the network delay), the step still moves from what was shown. A stop or set-speed command taken on the same moment comes first and the step moves from its value. Automatic rules on that moment (a road-limit rise, the speed-up behind a lead) cannot raise it above the pressed value. Rules that lower it (a lower road limit, matching the current speed when the paddle decel ends, and so on) still apply. `−5` pauses the automatic speed-up like the wheel's decel (SET−) button. The pause starts after that moment's automatic rules, so a lower model speed on the same moment still applies. A stop or matching the speed with the gas pedal releases that pause, as for the wheel's button, so it can climb again. `+5` leaves that as it is.
  - Each press goes to the comma's cruise logic once, the same way as a Bluetooth remote (`/dev/shm/carrot-web-commands`). On a moment a wheel button or the Bluetooth remote is pressed, that press goes first, and this one is applied at the next free moment within 0.4 s. Several presses waiting then are all applied in turn.
  - As with the lane-change buttons, a press that took more than 1.5 s to arrive, or that arrived after a later press from the same page, is dropped. The same press arriving again is taken once, and one made before the Carrot web server last started is dropped. It works over remote access too.
- Every press of a button in the remote window (set speed, lane change, hazards, high beam, reverse) leaves one `[press]` line in the server log (`/tmp/carrot_server.log`): the path, the direction, the outcome (taken, or why it was refused), the time from the tap to its arrival, and whether it came over remote access. When a press did nothing, this tells a late press, a refused one and one that never arrived apart.
- Below them are the OBD dongle buttons: lane change (left and right) and the hazards, high-beam hold and `×5`, reverse high-beam hold and `×5`. Each shows only while its button setting under `Settings > Connected devices > OBD & ESP32 board` is on (`ObdTurnButtons`, `ObdHighBeamButton`, `ObdReverseButton`), and the window says so when all are off. What each button does is under its setting in the [settings guide](settings.md).
- Sound, display mode and fullscreen control the screen itself, so they stay in the button stack.

### Starting and stopping a screen recording

The `Record` button on the Drive page toggles the device `ScreenRecord` state.

1. Select `Record` to start.
2. Confirm that a `REC` badge appears on the Drive navigation button.
3. Select `Record` again after capturing the required behavior.
4. Open `Logs > Screen Record` to play or download the saved file.

A screen recording helps explain what was visible, but it does not replace the raw driving log required for vehicle-control analysis. Use [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for abnormal driving behavior.

### Replaying a recorded drive

From `Logs > Dashcam`, open a segment menu and select `Replay` to display the saved road video with recorded driving data on the Drive page. Previous/next segment navigation, playback speed, HUD, events, graphs, sensor views, and raw-log analysis depend on the data stored in that segment and browser support.

Recorded replay may stop automatically when real driving begins.

## Settings page

The large words `HLPilot` and `Device` at the top of Settings are its two tabs; the bold, dark one is the current tab.

### Beginner mode

The top of the `HLPilot` tab has a `Beginner` / `Expert · all settings` switch (from 2026-12-21). **Beginner is the default**, and an updated device also opens in beginner mode at first. The choice is saved on the device (web setting `settings_mode`), so every browser on that device sees the same view.

- **Beginner:** one page of the settings a new driver needs instead of search and groups. The rows change the same settings as the expert page, so both always show the same values.
  - **Curve hug** (steering): a single number. `0` is the default (live ratio `SteerRatioRate` 80%); each `+` adds 2% and holds the car further inside a curve, each `−` takes 2% away and holds it further outside. The range is `−5` (70%) to `+10` (100%, the learned ratio as it is). The current rate shows right under the big number, as in `SR rate 82%`. With a fixed steer ratio (`CustomSR` above 10) the row says this number does nothing, and `Use the learned ratio` sets `CustomSR` back to 0.
  - **Lane change on the turn signal** (`At once` / `On a nudge` / `Off`) and **Always-on steering** (`AlwaysLateral`).
  - **Following distance** (speed & gap): a single number. Each `+` moves all four gap-button steps (`TFollowGap1–4`) 0.1 s farther, each `−` 0.1 s closer. `0` is the default 1.10/1.20/1.40/1.60 s; the range is `−3` to `+5`. Below it are each step's time and the rough distance behind a car at 100 km/h (time × speed + stopping distance, with `SpeedTFFactor`). Steps tuned one by one on the expert page are flagged, and each press moves them together, keeping their spacing.
  - **Drive mode**, **Curve slow-down** (`AutoCurveSpeedFactor`, 10% steps), **Stopping distance** (`StopDistanceCarrot`, 0.5 m steps), **Red light stop** (`TrafficLightDetectMode`), **Speed camera slow-down** (`AutoNaviSpeedCtrlMode`) and **Alert volume** (`SoundVolumeAdjust`, 10% steps, 0 is off).
  - On a car whose speed openpilot does not drive (as of the last start), following distance, drive mode, stopping distance and red light stop are greyed out with the reason.
- **Expert · all settings:** the settings page as before (the list below). A link that opens one setting, such as the last-drive tuning advice, switches to expert mode and says so.
- On a wide screen beginner mode is one centred column instead of the groups and items columns.

The expert page works like this:

- The first screen has the search field, the `Changed settings` card, Favorites, and the group tiles, in that order.
  - Each group tile shows how many settings it holds and how many differ from their defaults (`38 settings · 17 changed`).
  - The large number on `Changed settings` counts every setting that differs from its default. Tap the card to keep only the groups with changes, and only the changed rows inside them; tap again for everything. A reload goes back to everything.
  - Favorites show their current values as a row of cards; tap to open the Favorites list.
- A group's list shows each item's name and current value only. A value that differs from its default is carrot-coloured, with the default in small type beneath it (`Default 160`). A bracket at the end of a title that only repeats the default, such as `(160)`, is left out of the list.
- On/off items switch right in the list.
- Tap any other row to open the value sheet from the bottom.
  - Change the value with the `−`/`+` beside the large number (hold to repeat), or tap the number to type one.
  - You can also drag the ruler under the number. The centre needle is the current value and the small dot is the default. Let go of a fast swipe and it keeps rolling at that speed, slows down and stops on a mark; the value is saved once, when it stops (since 2026-12-24). Touching the ruler catches it, and pressing another button or closing the sheet saves the value it is at. Hold still before letting go and it does not roll.
  - The 39 number settings where `0` or `-1` means "automatic" or "off" (`SteerActuatorDelay` or `StopBrakeEase`, for example) have **Automatic / Manual** or **Off / On** at the top of the sheet (since 2026-12-24). While automatic or off, the number below is greyed out and cannot be touched. Switching to manual or on goes back to the last number in use (from the change history), or else to the default or a set starting value. Settings whose right number differs per car (`CustomSteerMax`, `CustomSR`) ask for it. While on, `−` and the ruler stop above the automatic or off value. The list says `Automatic` or `Off` instead of `0`. The saved value is what it always was (`0` or `-1`).
  - `Step` is how much one `−`/`+` press changes; each tap cycles it.
  - The description, the setting key, `Back to default N` and `History and guide` are in the same sheet. Choice items list their options.
  - Tap outside or press `Esc` to close.
- `All / Changed` above the list shows only the items that differ from their defaults.
- On a wide screen the groups sit on the left and the items on the right; at 1100 px or more the items sit side by side in two columns.
- Long-press a setting to add or remove it from Favorites.
- Profiles save a group of values and allow selected values to be applied later.
- A setting detail page (`History and guide`) can show popular values, recent change history, and a verified Wiki guide.
- For a setting with its own sub-settings (ONNX lane and BSD detection, stock-navigation decel cancel) that button is an orange `More settings (N)`. It opens the same detail page with the sub-settings (and, for ONNX, the BSD detection-area editor).
- Risky settings carry a caution mark, and some settings take effect only after reboot.
- Resetting defaults changes many values; make a backup first.

See [Understanding Settings](settings.md) for ranges, units, and a safe tuning order.


### HLINK key

`Settings → Device → HLINK key` shows this comma's HLINK (Wayon) device ID and key. The comma uses the key to upload drives and photos to the HLINK cloud.

- At first only the first and last four characters of the key are shown.
- `키 복사` (Copy key), after confirmation, copies the whole key to the clipboard. Carrot Web runs over plain http, so the browser may block automatic copying; the key is then shown in a field below for you to copy by long-press. It is cleared after 60 seconds, or when you switch to another app or another Carrot Web page. If you leave while the key is still being fetched, the fetched key is dropped and never shown.
- A copied key stays on the clipboard. After pasting it, copy something else over it.
- The page opens at the comma's own address, from the same Wi-Fi or your own Tailscale at `http://<comma address>:7000`, or after logging in over remote access. Requests to the comma's own address that carry proxy headers (`Forwarded`, `X-Forwarded-*`, `Via`, `X-Real-IP`) are refused, and other sites cannot show Carrot Web inside their own page.
- These checks only narrow who can reach the key page; they do not prove you are the owner. Anyone who can open Carrot Web from the same Wi-Fi or Tailscale, or who knows the remote password, can also read the same file through its terminal and tools. Do not put the comma on a Wi-Fi you do not trust, or share it with others on Tailscale.
- Anyone holding the key can reach the cloud as this comma. Do not send it to others or paste it anywhere public.
- If no key is reported, the comma has no `/data/wayon_cloud/config.json`. That file is not part of the git branch; a new comma asks for its own key on this page as below.

#### Which basement level you parked on

A comma with a key shows the basement level in the title of the parking photo in the HLINK app (build 97 and later) when you park underground (2026-12-25). It works in any car and needs neither the board nor an OBD dongle.

- It is counted from the height driven down the ramps after GPS is lost. A continuous spiral ramp or a split-level garage can be off by about one.
- A floor sign read in the photo wins.
- Nothing is shown if the comma lost power during the drive or has not seen the street yet.

#### Asking for this comma's own key (another comma)

A comma without a key asks for **its own key** on this page. Once the administrator of the HLINK cloud approves it, the comma is registered as a separate device and can be used from then on; commas that are already registered need nothing. Apart from that, its drives, photos and locations stay apart from other commas.

1. Open `Settings → Device → HLINK key` in the new comma's Carrot Web. Without a key it shows `키 발급 신청` (Request a key).
2. Say whose comma it is (optional), press the button and confirm with `신청` (Request). The comma makes a key, proves to the cloud that it is this comma by signing with its comma device key, and leaves a request. The administrator sees the device ID, the car model and the name you gave.
3. The page shows `승인 대기` (waiting for approval). The comma asks again by itself every minute (every ten minutes after the first day), so you can close the page. Once approved, the key arrives by itself; if refused, the page shows `거절됨` (denied).
4. Copy the key with `키 복사` (Copy key) into that car's HLINK app. The comma starts connecting by itself shortly after.

- Only a comma registered with comma's servers (one with a device ID) can ask, and only for its own ID.
- To protect the cloud's usage (the D1 free tier), at most 20 devices register this way in total; beyond that, or while too many requests are waiting, the page says to contact the administrator.
- If the device ID is already registered with another key, the page says the key must be reissued.
- If the reply is lost or writing the key file fails, press again on the same page; it finishes with the key it made first.
- If an earlier attempt for another cloud or device ID is left (`/data/wayon_cloud/register.pending.json`), getting a key stops. Delete that file only if you are sure that attempt failed.
- If a key file already exists (even an unreadable file or a link), the button is not shown and the file is never overwritten.
- The new comma's key file holds only its own cloud address, key and device ID, with the original car's external vehicle-status feed switched off. Phone-proximity auto lock/unlock, GM remote start and door locks, and Traverse-only vehicle signals (fuel, odometer, door state) do not come with it.
- If the maintainer blocks a device, its key stops working and new requests are not approved ([What this comma tells the branch maintainer](#what-this-comma-tells-the-branch-maintainer)).

## Tools page

Tools contains management actions that can immediately change device or repository state. From the top: the driving model, the last drive's evaluation, Update, Shortcuts, Device, Settings backup, and the actions that can't be undone. Tap the status line under the title to open the notification (activity) panel.
The power button (⏻) at the right of the title offers **Reboot** and **Power Off**. Your choice runs right away: openpilot shuts down cleanly, then the device restarts or turns off. Both are refused while openpilot is engaged. The drive state is read again when you choose, and the action runs only once the ignition is confirmed off or openpilot is confirmed disengaged (otherwise you see "Could not confirm openpilot is disengaged"; this can also happen while the device shows the driver camera preview, so close it and try again). They are the same actions as the Reboot and Power Off buttons in **Settings → Device**.
Manage `ONNX Lane and BSD Detection` in **Settings → Driving → Steering → ONNX Lane & BSD**, not through a Tools shortcut.

### Changing the driving model (internal model)

The **Tools → Driving model card** selects the driving model that runs on the comma's own GPU.
The model built into the comma is `CD210` (comma's official model). From the 21 December 2026 update, `Scarab` is
selected once by itself the first time the comma is parked after updating (ignition off, or in P). It drives on the
previous model until the download and the compile finish; a model picked after that stays.
The list contains only models whose inputs and outputs
this comma can run: the stock layout (with a 24- or 32-frame history) and the layout upstream uses since
September 2026 (the history kept inside the model).

- Available now
  - `CD210 = WMI V12` (default): comma's official model. Its weights are identical to sunnypilot's `WMI V12`
    (upstream exported the same weights again).
  - `Scarab (openpilot 1.0)` (recommended, experimental): the small model comma shipped in openpilot 1.0 (15 December 2026,
    commaai/openpilot `5df3948e`). It is distilled from the big Springbok model (the eGPU one) to run on the comma's
    own GPU, keeps its 32-frame history inside the model (the newer layout) and has its own steering and
    acceleration output (action). It downloads from comma's Hugging Face storage with a pinned hash. It has been
    driven on this fork since 19 December 2026. It is not used on a start where a Jetson or an eGPU model drives.
  - `RDF` (experimental): an unmerged model comma tested in August 2026.
  - `WMI V11` (experimental): sunnypilot's `WMI V11`, which reverted V10, so its weights equal `WMI V9`. Its vision
    is the stock one; only the policy (path and speed planning) differs. In sunnypilot V9 and V11 differ only in
    lateral smoothing (0.1 s → 0 s); carrot uses the `LatSmoothSec` setting for it instead.
  - `CH Driving` (experimental): an unmerged test model comma pushed only to a branch on 5 November 2026
    (commaai/openpilot `875a6b7e`). It is newly trained, not a retrain of an earlier model, and keeps its
    32-frame history inside the model (the newer layout). It downloads from comma's Hugging Face storage.
  - `Polaris Vega`, `Polaris Vega 2` (experimental): the StarPilot community's "Polaris Series" (MIT license),
    comma's RDFv4 model with its action and desire (lane change) stage retrained. Its authors say it learns from
    the best comma models (distillation) and fills the cases they all miss with human driving data. 32-frame history.
    `Vega` came out on 7 November and `Vega 2` on 22 November. The files download from StarPilot's public Hugging
    Face storage; their checksums are pinned, so if the source changes the comma does not use it and the card says why.
- To change it, turn the ignition off or stop in P with the ignition on (not engaged), tap **Change** on the card, pick a model, then press the **Apply** button that appears. The card shows the model in use in large type with its state beneath it (`Stock model`, `Ready`, ...). With the default settings it cannot be
  changed while driving.
- **Switching while driving (test, off by default):** with `Switch Driving Model While Driving (test)`
  (`InternalModelLiveSwitch`, Settings → System → Power, Recording & Hardware) on, a model can be picked while driving, and a model
  that is already compiled (and the stock model) switches **without restarting the car or rebooting the comma**: as
  soon as openpilot is disengaged and neither steering nor speed control is active. If you apply it while engaged, it
  switches the moment you disengage. It is still a test feature: try it parked (P) first.
  - Engaging is blocked first, and the model loads only once that block is confirmed. If you engage meanwhile, the
    switch waits and happens when you disengage again.
  - While the model loads, the path on the driving screen pauses for a moment (one to a few seconds).
  - The new model starts with an empty history, so engaging stays blocked until the new model itself has run a full
    history (about 5 s for a 24-frame model, about 6.5 s for a 32-frame one, plus 1 s; longer if frames are missed).
    Trying to engage meanwhile shows "주행 모델 바꾸는 중" (driving model switching), and steering and speed control
    (AlwaysLateral included) all pause meanwhile.
  - While a Jetson or eGPU model drives, the switch waits for the next drive instead.
  - If modeld restarts during a switch, the block lasts until the model it loads again has a full history.
  - Turning the setting off while a switch waits cancels it (the model is used from the next drive); once loading has
    started, the block stays until the history is full.
  - A model that is not compiled yet is not compiled while driving (it would share the GPU with the running model).
    It is downloaded and compiled once parked and used from the next drive; after that it switches right away.
- While parked the comma downloads the model (about 100 MB), checks it against the pinned checksum and the expected
  inputs/outputs, then compiles it on the comma (about 10-20 minutes). Parked means the ignition off, or since 2026-12-17 also
  the ignition on with the car in P for over 5 s and openpilot not engaged, so a comma that powers off with the ignition
  gets it ready while the car waits in P. Shifting out of P or engaging stops it at once; it starts over in P or with the
  ignition off.
  - With the ignition on, the compiler stays off the cores of the driving processes (4-7), runs at the lowest CPU and
    GPU priority and is the first thing ended if memory runs short. It also stops at once if the stock driving model
    starts dropping frames (more than 3 points over where it was). Compiling takes up to about 770 MB more (measured on a
    comma 4), and with the ignition on the driving programs already hold their memory, so **the compile starts only with
    1.25 GB or more available.** Otherwise only the download and checks are done, and the compile waits for the next
    drive (a comma that powers off with the ignition) or for the ignition to go off (always-on power); parking in P again
    during the same drive does not retry it. It also stops below 450 MB (openpilot warns of low memory below about
    360 MB). The stock driving model may run slower meanwhile; the car is in P.
  - How much memory is left with the ignition on depends on the comma and the features in use. December logs show about
    1.3-1.4 GB on a Bolt EUV and Trailblazer (comma 4), so it usually works there, but about 0.9-1.0 GB on the Traverse
    (comma 4 with a Jetson and the external HUD) and 0.6-0.9 GB on comma 3X Bolt and Malibu cars, which cannot compile with
    the ignition on. The card then says the compile waits.
  - While the car stays in P the card then offers **Compile now** (from 2026-12-17, not with an eGPU). After a warning
    it stops everything that uses much memory or the GPU while it compiles: the driving and driver-monitoring models,
    the traffic-light color check, cameras, dashcam recording, the external cluster, the phone navigation link, live
    video for the web, the remote app link and the download of the Jetson SSD files (from 2026-12-24; before, only the
    two models stopped, which left less than 1.25 GB in 18 of 109 comma 3X drives. From the same logs every one of them now has over 1.4 GB). Car
    communication and control, the comma screen, Carrot Web, the internet, Navdy and the small programs of 10-20 MB
    each stay on. The comma screen says the driving model is compiling; meanwhile openpilot cannot engage, no road is
    shown and the dashcam does not record. When the compile ends everything starts again with the new model; leaving P
    stops the compile and starts everything too. Until the restarted driving model has filled its history with its own
    outputs (about 30 seconds, an estimate not yet timed in a car) the screen says it is starting again, and neither
    engaging nor Always Lateral works (the block of a live model switch, so nothing steers along the path from before
    the stop). Parking in P again does not stop them by itself; press the button again if needed. If even that leaves
    less than 1.25 GB, the card says so and the compile needs the ignition off. The panda safety mode and the car
    control processes stay as they are (going fully offroad would switch the harness relay and stop watching the gear).
    Applying a tuning recommendation checks P once more against a state recorded after the press.
  - Upstream published `WMI V11` only as a separate policy file, so the comma downloads that file (about 14 MB) and
    builds the model by replacing the policy weights in the stock model file. The stock file, the policy file and the
    result are all checked against pinned checksums. If an update changed the stock model file, it is not built and
    the card says why.
- When it finishes preparing while parked, the model is used **from the next drive**. `In use` on the card means it actually ran.
- **Prepare ahead** (from 2026-12-26): pick a model and press this instead of **Apply** to have it downloaded and compiled while parked, with the
  current model unchanged. You can line up several; the list under the card shows their state. A finished one is marked "ready" in the list
  and is used from the next drive once you choose it (right away with the live switch on). A model you choose for use comes first.
  **Remove** takes one off the list. From the same date an update makes a new compile necessary only when it changed the compiler's files.
- The stock model is never removed. The comma drives with it automatically, and the card says why, when:
  - compilation has not finished, or a software update requires compiling again (this runs automatically while parked)
  - the model could not be loaded
  - the model failed while driving (an error or invalid output such as NaN; press **Apply** again to retry)
  - the model did not start properly twice in a row (press **Apply** again to retry once)
- To go back, select `CD210` and press **Apply**.
- Each model drives differently (position in the lane, curves, stopping and starting). Check an experimental model carefully at first.

### Tuning from the last drive

The **Tools → Tuning from the last drive card** shows a steering-tuning suggestion from the last drive's logs and how well the car followed the model's intent.

- **When it runs:** it picks the latest drive with more than 3 minutes of steering above 8 km/h (short moves such as parking are skipped), always at the lowest CPU and disk priority.
  - **Permanent power:** a minute after the ignition goes off the comma analyses the drive on its own (usually 2–3 minutes).
  - **The comma powers off with the car:** three minutes after the next ignition, with at least 800 MB free (checked again every 30 seconds), it analyses the previous drive (never the one being recorded). Open Carrot web during that drive to see the result.
  - Switching the ignition on does not stop it. **In P at a standstill** it runs at full pace; once you drive off it carries on, resting as long as it worked after every step (usually 5–6 minutes in all) so the drive is not affected.
  - With the ignition on it stops at once and gives its memory back when free memory falls under 600 MB (about 700 MB right before it reads a log segment; the low-memory alert comes at about 360 MB): waiting would hold the logs it has read (up to about 150 MB) and bring the alert on. While the CPU/GPU is at 75 °C or more it waits to cool down, and puts the analysis off if it has to wait more than 10 minutes. An analysis that stopped is tried again once the ignition goes off or comes on again.
  - While it runs, the card shows the percentage and a progress bar, e.g. `37% done · reading the logs (8/22 segments)` (updated every 3 seconds). The steps are: finding the last drive → reading the logs → replaying the same curves.
  - **Analyse again** on the card reruns it at any time.
- **Model intent vs actual:** how closely the two lines of debug plot 6 (green = the lateral accel the controller requested, yellow = the measured one) agreed.
  - The big number (match by time) = the share of steering time the actual lateral accel stayed within the tolerance (0.3 m/s² or 20 % of the request, whichever is larger).
  - It is held against **the requests made during the last steering delay** (SteerActuatorDelay, or the learned delay when that is 0), not the current one alone: being within tolerance of any of them counts (since 2026-12-11). The model asks for the curvature one steering delay ahead, so compared at the same instant even a car that follows well looks off by that delay on the way into and out of every turn. A 12/10 Bolt EUV drive through city junctions read 82 % in curves at the same instant and 99.5 % within the delay. A car slower than the delay still counts as off.
  - **Torque-limit time** = the share of curve time the steering torque was already at the limit (±1.00) and the car still turned less than asked. That is the car's steering strength, which no tuning value changes, so it is left out of the match and shown on its own below it. GM's 3 Nm steering cap can reach it in slow, tight turns.
  - Results analysed before the change keep the old same-instant figures, and the last-change review does not compare the match between drives measured the two ways.
  - Curve and straight match = the same, counted only in curves (request above 1.0 m/s²) and on straights (below 0.5 m/s²).
  - The former big number, the average match (1 − Σ|actual − requested| / Σ max(|actual|, |requested|)), read far too low on short, mostly straight drives and was replaced (2026-12-02): on straights the request is about 0.03 m/s², so a 0.02 m/s² wobble counts as most of it. A 3.4-minute drive, 91 % straight, read 76.5 by the average and 99.4 by time.
  - Time with the driver on the wheel and below 8 km/h is left out.
- **Reading the card:** the one line at the top is what to do: `Keep your current settings`, or `Change one value: Lateral accel limit 35 → 40 (3.5 → 4.0 m/s²)`.
  - Below it, **Settings checked** lists each setting on one row: its name, its key (e.g. `LateralTorqueKiV`), the value the drive used, **Keep/Change** and a short reason (`Changing it makes no difference`, …). Values are the numbers you type in the settings page; the brackets give their meaning (e.g. `70 (0.70)`).
  - Tap a row to jump to that setting in the settings page. With a suggested change, **Change it in settings** takes you there, or press **Apply**.
- **Suggestion:** the comma replays the drive's own curves (simulation) with one value changed by one step at a time: the lateral accel limit (`LateralAccelLimit` ±0.5), the lateral jerk limit (`LatJerkMax` ±1.0), steering I (`LateralTorqueKiV` ±0.20), steering Kf (`LateralTorqueKf` ±0.10), the torque-limit P filter (off ↔ 0.3 s) and the GM torque rise and fall rates (`CustomSteerDeltaUp` ±2, `CustomSteerDeltaDown` ±3). The torque rates start from 0 (the car's own: 20 up, 25 down on the 33 Hz GM cars like the Traverse since 2026-12-21, 10/15 before) and stay inside what the panda allows (20 up, 25 down; 12 up before 2026-12-17). A drive a 33 Hz GM car made before 2026-12-21 is replayed with the 10/15 it ran with and gets no torque rate advice (a raise against 10/15 would be a cut from today's 20/25). This update drops earlier advice results and analyses afresh. Steering I, P, Kf and Kd are only looked at with `Custom torque tuning` (`LateralTorqueCustom`) on.
  - The car's response is a model fitted to that drive. The same setting replayed with that response changed by 10 % is the noise; only differences larger than that count.
  - A change is suggested only if it helps in most curves (60 % or more) and hardly any get worse, cuts the error by more than 8 % or the drift to the outside by more than 3 cm, and adds no jitter, straight-line error, torque let-go at the limit or time at the limit. Otherwise it says **Keep the current values**.
  - Steering P is shown for reference only (the simulation once judged P differently from the real car, so P is decided from real drives). Steering Kd too: Kd reacts to sensor noise, and the replay has none.
  - **Steer ratio and steering delay** cannot be judged by the replay (it runs in lateral-accel space, where the steer ratio cancels out), so they are compared with what the comma learned while driving.
    - Steer ratio: the median learned ratio (liveParameters) against the one in use (`CustomSR`, or the learned one × `SteerRatioRate` when 0). More than 8% apart shows **Check** with the value that would match, unless the difference is intended. It is never the automatic suggestion.
    - Steering delay: the learned delay (liveDelay) beside `SteerActuatorDelay`, as **Info**. Cars on FrogPilot-style NNFF such as the Traverse steer with the learned delay; the setting only shifts the lane-mode path (0 uses the learned one there too).
  - Friction (`LateralTorqueFriction`) and accel factor (`LateralTorqueAccelFactor`) are not used with NNFF and are not checked.
  - A tuning value changed during the drive: only the part after the change is analysed, with that value. The GM torque limits (`CustomSteerMax`, `CustomSteerDeltaUp/Down`) set back to 0 mid-drive keep their last value in the car controller for the rest of the drive, so the analysis does the same; they are read every 0.5 s, so one set back within a second may never have been used and only the part before the change is analysed.
  - One suggestion at a time. **Apply** changes that one setting right away and records it in the settings history with source `tuning_advice`. It works only with the ignition off, or in P with the ignition on and openpilot not engaged; the comma checks again right before writing, so moving off while the confirm dialog is open changes nothing. While a newer drive is not analysed yet or the latest analysis failed, an older suggestion cannot be applied and the card says so.
  - The simulation uses the drive's steer-ratio settings (`CustomSR`, `SteerRatioRate`) and the GM custom torque limits (`CustomSteerMax`, `CustomSteerDeltaUp/Down`). Stretches with steering requests it does not reproduce (lane mode, the minimum-distance clamp) are left out of the comparison.
- **Last change:** when this drive and the drive analysed before it differ in exactly one tuning value (switching custom torque tuning on or off counts as one), the card puts their match, takeovers, torque let-go and tracking error side by side and says better / worse / unclear. Different roads give different figures, so treat it as a hint.
- **Not enough data:** under 3 minutes of steering, fewer than 3 curves steered without the driver, or only slow city streets (no steady steering to fit the car's response): no suggestion, with the reason shown. The simulation covers GM torque steering only; other cars get the match and the drive figures.
- The simulation has no driver and no model reaction in the loop. A suggestion is "worth trying on the next drive"; a real drive confirms it.

### Tabs of the driving model card (internal, Jetson, eGPU)

With a Jetson or an eGPU connected, the **Tools → Driving model** card has tabs. An orange dot marks the one that drives now. With nothing connected there are no tabs, only the internal model.

- The three cards look and work the same: the large text is the chosen model, and its state is below. Pick a model under **Change**, then press **Apply**.
- While a Jetson or an eGPU drives, the Internal tab says so, and that its model takes over if the other one drops out.
- For a phone or a Mac the third tab is called Phone or Mac. It uses the model on that device, so there is nothing to choose.
- If the connection drops for a moment, the open tab stays, and its state says that the link is down.

### Choosing the eGPU driving model

Under **Tools → Driving model → eGPU**, choose the model the eGPU runs: N16 Nav (default, takes the navigation route), Flip Flop, Light speed, Light speed 2,
Fairy Tale, e0623b24, Mountain Dew, Train Track, Springbock, Impala, Warthog.
The choice applies from the next reboot. The state changes to "Applies after a reboot", and the card shows a **Reboot** button. Reboot comma while parked, with the ignition off and internet access: it downloads and checks the model,
and after that the eGPU runs it without internet. The Jetson has its own choice. Without an eGPU, or while it is not ready, the internal model drives.

- When the eGPU hangs or a model fails its check, the card says why and what to do. It shows **Reboot** when a reboot helps, and **Check again at the next reboot** when one more check is possible. **Download diagnostics** gets the record of the cause.
- Hardware: AMD RX 9060 / 9060 XT (gfx1200), an ASM2464 USB bridge with tinygrad firmware (USB ID `ADD1:0001` or `3801:0001`), a 5 Gbps or faster link, separate 12 V GPU power, AGNOS 19.8-carrot-bt1.
- Jetson and eGPU cannot share the USB port at the same time.
- eGPU files of the retired MD v3 are removed while offroad (a running or selected model is never removed).
- The seven models from Fairy Tale to Warthog are comma's eGPU builds, downloaded from GitHub releases (`github.com/leehyuk1108/carrotpilot`)
  instead of the original model server. The first download needs `github.com` and `release-assets.githubusercontent.com`. Each model has a pinned
  tinygrad runtime and is not installed with any other. These models are eGPU only; they do not run on the Jetson.

### Choosing the Jetson driving model

Under **Tools → Driving model → Jetson**, choose the model the Jetson runs.

- "switches at once" in the list means that the model is already on the Jetson: choosing it takes a few seconds. The others are downloaded and converted the first time. "not available" means that no server has the file.
- After **Apply**, a model that is already on the Jetson also replaces the present one while you drive, unless openpilot (or always-on steering) is engaged (from 2026-12-31; before, only in P or with the ignition off). The comma's internal model takes over first. While it fills its history, usually for 6-8 s and at most about 10, neither openpilot nor always-on steering can engage ("주행 모델 바꾸는 중"). Once the new model is ready it runs beside the internal one for 2-3 s and takes over. Applying the model in use again takes the change back. If you engage before that, the internal model drives until you disengage. A choice made while engaged shows "Switches when disengaged". Not checked on a real drive yet.
- A model that is not on the Jetson is made ready with the ignition off, or after 5 seconds in P with openpilot disengaged. Until then the state is "Starts when parked". **Cancel the change** takes either back.
- The Jetson's model joins within seconds of the ignition. When you have driven off before that, it runs beside the internal model for 2-3 s while openpilot is not engaged, and then takes over (from 2026-12-26; before, it waited until the car stood still). A standing car takes those 2-3 s as well (from 2026-12-31). It joins a moving car only the first time after each ignition and when you have chosen another model, and the model never changes while openpilot is engaged. The first ignition after an update needs about 20 s to prepare; after that what was prepared is used again. Not checked on a real drive.
- A model that the Jetson does not have yet is made ready beside the present one, which goes on driving, and the change is made when it is done (from 2026-12-26). The download also runs slowly while you drive. The Jetson builds it only in P or with the ignition off, usually in 1 to 5 minutes. Shifting out of P stops that, and it goes on the next time the car is parked. With less than 4.2 GB of free memory the Jetson's model server is started anew once in P before that, which also interrupts the present model for some seconds.
- **Prepare ahead** only gets a model ready on the Jetson and changes nothing. It downloads about 800 MB, on LTE from your data. You can line up several; the list under the card shows their state. The file is downloaded even when no Jetson is connected. After a failure the list names the step and offers **Retry** and **Remove**. For a model that is only on this list the model server is never started anew while the ignition is on: when memory is short the list says "Waiting for memory on the Jetson", and the model is built once the ignition is off.
- When the comma cannot log in to the Jetson (it is not paired under **Tools → Jetson → Jetson connection**), nothing can be built ahead. A model you apply is then built the old way: the Jetson unloads the present one first.
- The card shows each step (download, conversion, loading and so on) with its progress.
- If preparation fails, the card names the step. Press **Try again**, or press **Clear the failure** and choose another model. The model used before stays in use.
- An update of the Jetson, heat and a lost link each have their own state. When the Jetson cannot be used, the internal model drives.
- A Jetson that sleeps (the `JetsonSleep` setting) shows "Asleep". You can still pick a model and press **Apply** or **Prepare ahead**: the Jetson wakes up for it and sleeps again about 30 seconds after it is done. The same goes for a **Jetson update**. **Wake up** only keeps it awake for about 3 minutes. See `JetsonSleep` in [Settings](settings.md).
- The Jetson puts itself in its fastest power mode when it starts (MAXN, on an Orin Nano Super the super mode; from 2026-12-29). In the 25 W mode an Orin Nano Super comes with, each picture took the model about 3 ms longer. It draws more power and gets warmer; with a weak supply, make an empty file `/etc/jetlink/keep-power-mode` on the Jetson and it stays in the mode you chose.
- A Jetson from before V3 keeps the model it has, and it cannot be changed here.

### Following the navigation route (NOO)

A navigation model also sees the route of the phone's navigation and steers through intersections along it. In Korea this needs these four.

1. **A navigation model.** For a Jetson choose one of the "Takes the navigation route" group under **Tools → Driving model → Jetson**, **N16 Nav** when in doubt. N16 KR v8, N16 KR T6w5 (v9), LS2 Nav v2 A0 and Springbok NOO v8 (experimental) are downloaded from the internet as well. N16 KR v5 and LS2 Nav L10B have no file to download any more, so they can be chosen only when the Jetson has them ready. For an eGPU choose N16 Nav. The internal models and all others take no route.
2. **The navigation input.** Under **Settings → Connected devices → Navigation & Navdy → Navigation Input** choose `Bluetooth` (phone only) or `Navdy HUD`. Reboot if it was the network. For pairing see [the Bluetooth navigation input](settings.md).
3. **The phone apps.** From apps.hyuklee.cc, under the Bluetooth navigation, install the bridge and the app you use, TMAP or Naver Map, **from 2026-12-25 or later**. Older ones send the turn guidance but not the route for the model. Install them over the old ones.
4. **The road map of Korea.** Press **Download** in the "Road map of Korea" card under **Tools → Navigation map**. It is about 82 MB, once. You do not need it when you put a map file on the comma yourself.
   - It asks before using mobile data or a Wi-Fi that may be a phone's hotspot, and when the storage is so full that the oldest drives may be deleted. When the space runs that low during the download, it stops and asks.
   - A broken download goes on where it stopped, slowly also while driving. If such a connection would have to bring it from the start again, it asks once more.
   - **Only on Wi-Fi** leaves out Wi-Fi marked as metered, or of which the comma cannot tell. A phone's hotspot that looks like any other Wi-Fi is used.
   - A map you put there yourself is replaced only after you press **Replace it**.
   - It comes by itself only while parked and when all of these are true: the present Wi-Fi is set to unmetered in the comma's network settings; the language is Korean or the navigation input is `Bluetooth` or `Navdy HUD`; a navigation model is chosen or an eGPU was used; there is plenty of storage.

Then start guidance to a destination on the phone and engage openpilot. Safe-driving mode without a destination has no route.

**The badge** appears on the comma's screen while openpilot steers: at the lower right on a comma 4 (on the standard screen since 2026-12-26); on a comma 3X above the NAV badge with New UI and at the upper right on the standard screen.

- Green `NOO`: the model that is steering was given the map together with the next guidance.
- Blinking orange `NOO`: moving within 35 m of the turn, the model predicts a turn to the side of the guidance. It does not guarantee the turn.
- Depending on the steering state, alerts and the kind of screen it may be missing although there is a route. Without the badge, choose the way yourself as usual.

**When it does not work,** look at **Tools → Navigation map**. The upper card is about the input of the model, the "Map preview" below about whether the comma can draw the map. They are reported separately.

- "Current model does not support N16 navigation input" or "Navigation model inactive": the model of step 1 is not driving.
- "Model status unavailable": the state of the Jetson's model has not been read yet. With a Jetson, look at its connection under **Tools → Jetson**. It also says so with an eGPU, because the upper card reads only the Jetson's state. With an eGPU go by the `NOO` badge on the screen.
- "Complete route unavailable": check that the phone is guiding and that the app is the one of step 3. A very long route of more than 8,192 points or 65,536 encoded bytes cannot be sent.
- "Current turn guidance unavailable": the next turn has not arrived yet, or the guidance has none the model can use.
- "Route guidance expired": the phone's guidance stopped for more than 2 seconds, or guidance and route do not belong together. It resumes with new guidance.
- "Waiting for model map input", or "Map data unavailable" in the preview: there is no map, or it does not cover this place. Download the one of step 4.

**Please note.** This is an experimental driver assistance feature. Keep your hands on the wheel and your eyes on the road, and take over at once when it goes the wrong way. Signals, the choice of lane and pedestrians are up to the driver. In our test drive on December 22 left turns followed the route, but right turns did not work well. The Bluetooth apps pass only left, right and straight on to the model, not U-turns or roundabouts. The map is made from OpenStreetMap data (© OpenStreetMap contributors, ODbL) of 2026-12-22, so newer roads are missing.

### Checking the Jetson connection (address, temperature, display, SSH)

**Tools → Jetson → Jetson connection** lists the link, device, temperature, address, shared internet, sleep, display and SSH in one place. Only a comma that has had a Jetson shows it.

- You open Web Settings at the comma's IP. The address shown here is for managing the Jetson.
- Old temperatures and addresses are not shown as current. The lines disappear when the link is down.
- **Check SSH** tries once whether the comma can log in to the Jetson.
- **Open external HUD settings** goes to Settings → External HUD, the only place to turn the display on and to choose the device that draws it.
- **USB management for older Jetsons** is needed only before V3. It shows only while it is on, or on a comma without a V3 Jetson.

The driving screen shows a `JETSON` badge (or the name of the Mac or phone connected instead). It is the name alone, and its color tells the state. It is at the top right on the comma 4 and the comma 3X, on the default screen and in New UI.

- Green: the Jetson's model is driving.
- White: connected and ready, but not driving yet.
- Orange: connecting, preparing the model, running hot, or its state cannot be read.
- Red: an error.

The screen shows the badge alone. What went wrong, or how far the preparation is, is under **Tools → Jetson** in the web settings.

There is no badge without a Jetson or while an eGPU drives.

### Make a Jetson SSD

Turns an SSD into a Jetson disk on the comma itself, without a computer. The same SSD works in a Jetson Orin NX and an Orin Nano 8GB. It is under **Tools → Jetson → Make a Jetson SSD**.

It is always listed, also when no Jetson was ever connected. When it cannot be used it says why: at an address that is neither the remote access address nor the comma's IP address (such as `comma.local`), or after an update before the comma was restarted.

1. Turn the car off. If that also cuts the power of your comma, leave the car on and stop in P. The SSD needs 32 GB or more. Making it downloads about 3.7 GB, unless you downloaded the files ahead as described below.
2. Unplug what is on the comma's USB port and plug in the USB enclosure with the SSD. Its name and size show up after a moment.
3. Press **Make a Jetson SSD**, check the name of the SSD, then press **Erase and make**. **Everything on the SSD is erased and cannot be recovered.**
4. The comma downloads and writes, reads everything back, and pairs the disk with itself. You can close the page.
5. When it is done, put the SSD into the Jetson with its power off, turn the Jetson on and connect it to the comma by USB. No registration is needed. The first start grows the system to the whole SSD. **The first start of a new Orin Nano can take 15 minutes: do not turn it off meanwhile** (see "A new Orin Nano" below).

**Download the files ahead**: press **Download now** in the same place, even without an SSD. It goes on while you drive, and continues after the comma was off or the Internet was gone. When all of it is here, web settings says "The files are here. Plug in the SSD". Making the SSD then needs no Internet. When a comma update brings a new version of the files, the download stops and says so: press the button again.

- Without Wi-Fi it uses LTE or a phone hotspot, and up to about 3.8 GB of data. The popup says so when you press the button. Over LTE it can take one and a half to three hours.
- While driving it is limited to 2 MB per second, so that other connections are not held up. It runs with the lowest priority, and a failure does not affect driving.
- The files take about 3.7 GB on the comma. When space runs short, the oldest drive recordings are deleted first, and if that is not enough the download waits. Once the SSD is made you can remove them with **Delete the files**. **Stop** keeps what is here, so that you can continue later.
- With the files downloaded ahead, making the SSD should take about 5 minutes over USB 3 and a little over 10 minutes over USB 2. This is calculated and has not been measured with a real SSD.

**A new Orin Nano** (from 2026-12-29): a Jetson has a boot firmware (QSPI) of its own, apart from the SSD. An Orin Nano that was in stock for long has an old one (35.x), which does not start the SSD. An SSD that is made now checks this firmware first when the Jetson starts, and updates an old one by itself with the official files of NVIDIA.

- With firmware 36.x or later nothing is changed and the Jetson starts at once, also one that you used before.
- **Leave only this SSD in** when you turn it on for the first time. With an SD card, a USB drive or another SSD the firmware is not updated.
- Below 35.5.0 an update takes two steps (35.5.0, then 36.4.3), from 35.5.0 on just one (36.4.3), with a few restarts. It can take 15 minutes, and the comma says for example "Jetson has not started" meanwhile. Do not turn the Jetson off.
- Only firmware 35.3.0 to 35.6.2 of the Orin Nano 8GB developer kit (module 3767-0005) is updated. Other modules (such as Orin NX), other versions and boards without any firmware have to be flashed from a PC. A carrier board that is not from NVIDIA is only left out when it can be recognized, so its firmware may be updated by mistake. Flash such a board to 36.x as its maker describes before you put in a new SSD.
- Plug the SSD into the comma again to see on its card which firmware the last Jetson has, whether this SSD updated that board, and if not, why. "This SSD has no record of a Jetson that started from it" means that the firmware is probably missing or that the Jetson cannot read the SSD.
- The files come from NVIDIA with **Download now** or while the SSD is made, about 124 MB. With **Download now** they come after the image, so that an SSD can be made even when they are late or do not come. **Stop** is shown meanwhile. Without Wi-Fi they come over LTE or a phone hotspot too. When space runs short on the comma, they are the first to go. Without them the SSD is finished all the same, and the page says that they are missing. An SSD that was made before does not have them: make it again for a new Orin Nano.
- A real Jetson (Orin NX) with firmware 36.x started as before, with nothing changed. Updating the firmware has only been tried with a virtual Jetson, not with a real board yet.

Good to know when making the SSD:

- In P with the car on, the driving models, cameras, recording, external cluster, phone navigation link and live web video are off until the job ends. The comma screen says that a Jetson SSD is being made, and openpilot cannot engage. Car communication and control, the comma screen, web settings, the Internet and Navdy stay on (without the first two the car reports cruise and lane keeping faults). With an eGPU, turn the car off instead.
- Shifting out of P starts all of it again at once, and writing to the SSD stops right there. openpilot cannot engage until the driving model is ready, about 30 seconds. After more than 15 seconds out of P the job ends, so that the next stop in P does not turn the driving programs off again by itself. Press the button again to continue.
- A job started with the car off waits when the car is turned on, and continues when it is off again. It does not stop the driving programs.
- On LTE, the popup that confirms the erase also says how much data this uses, and the download runs over LTE or a phone hotspot once you agree. On slow LTE it can take over an hour. A job started on Wi-Fi never moves to LTE by itself: it waits for Wi-Fi. Only the boot firmware files, about 124 MB, come over whatever network there is then.
- It cannot start while a driving model is being compiled. Press the button again afterwards.
- If the Internet drops, the job waits and continues. If the SSD was unplugged or the power was cut, start again with the same SSD: finished parts are skipped.
- An SSD that was not finished has no partitions at all: erasing comes first, and the partition table is written last. Such an SSD now says "This SSD was not finished" (from 2026-12-25; before, "No partitions on it"). It is not broken: press **Make a Jetson SSD** again. Without that mark and without partitions it says "No partitions found". That is normal for a new SSD, which can be used as it is. One that was used before may still hold data: check first.
- Before the update of the afternoon of 2026-12-25 the job ended right after the SSD was erased ("It stopped midway"). The comma's system lets a service use only 128 MB of memory, and ended the program for it. The SSD and the cable are fine: update, restart the comma and start again with the same SSD. Files that were downloaded ahead are still used. When the comma is short of memory it now stops and says so before anything is erased.
- When it stops with an error, **What happened until it stopped** is shown below it (from 2026-12-25): each step with its time and percentage, why it waited, why a download failed, USB disconnects and power trouble that the comma saw, and the last error. When the comma ended the job because of the battery voltage or a restart, that is there too, and when its power was cut, until when it worked. **Copy** puts all of it on the clipboard to send it to someone. It has no name or serial number of the SSD, no Wi-Fi name and no address. The comma keeps the logs of the last 5 jobs.
- While an SSD is made, the automatic power off after the ignition is turned off waits up to 4 hours longer, and the restart of an automatic update comes after the job. The power off at a low car battery voltage does not wait. If a job stopped after the erasing began, the page still says so after a restart of the comma, with the reason if there is one, for 7 days.
- Until the job is complete the Jetson does not start from the SSD, so a half-written disk can never run.
- The files come from a public GitHub release. Any comma with Internet access can make an SSD, without registering anywhere.
- An SSD that already holds a Jetson system can be used as it is. Whatever image it was made from, it is erased and installed again.
- A finished SSD belongs to the comma that made it. To use it with another comma, make it again there.
- Making the SSD does not touch the firmware (QSPI) of the Jetson board. If that has to be updated, the Jetson does it by itself when it starts from the SSD (see "A new Orin Nano" above).
- If the SSD keeps appearing and disappearing, the comma's USB port may not supply enough power. Try a powered hub or an enclosure with its own power.

### Try AGNOS 20.8 on a C3

**Tools → AGNOS → AGNOS 20.8 trial** shows on a comma three (C3) and C3 clones only.

> It has not run on a real C3 yet. Only use it if you can recover the device yourself over USB with a computer.

1. Park, turn the car off, leave openpilot running and connect to Wi-Fi.
2. Open the card and press **Install 20.8 and restart**. About 500 MB is downloaded and installed to the storage that is not in use, then the device restarts by itself. The 19.8 in use is not erased. It goes on when you close the page.
3. The first start takes long. 20.8 is kept once the screen and the panda have worked for a minute. If three starts pass without that, the fourth goes back to 19.8. It may not come back by itself when it stops early in the start.

- **Go back to 19.8** restarts with 19.8. If the 19.8 that was kept cannot be used, about 1 GB is downloaded.
- Once it is installed and before the restart, **Cancel the installation** stops it.
- **Show the result** and **Copy the result** read the state for you to send. What looks like an IP address or a VIN and what follows an address are hidden.
- The buttons do not work with the ignition on, during a software update or while a downloaded update is waiting. The automatic shutdown waits up to four hours for the installation, except at a low battery voltage. Restarting openpilot during the installation stops it; press the button again to go on with it.
- If the web settings cannot be opened because the screen stays dark, turn the power off and on repeatedly, or run `python3 /data/openpilot/scripts/c3_agnos20.py off` over SSH. If openpilot hangs while it starts and the command only tells you to wait, add ` --now`. If openpilot stopped in a drive, turn the comma's power off and on first. More is in [the C3 AGNOS 20.8 trial](../../c3_agnos20_trial_20261227.md) (Korean).

### Flash the comma pedal

In a car with a comma pedal, **Tools → Comma pedal** says whether there is firmware made for that car, with a button to flash it and one to calibrate the pedal. Tap the card to see whether the two sensors agree. There is no need to take the pedal out, and no DFU key or computer: the comma flashes it over the car's CAN. Cars without a pedal do not show this item.

So far only the Bolt EUV 2022-23 and the Traverse 2022-23 can be flashed. The Bolt EUV was only checked as sold in Korea; the North American one cannot be flashed yet. The firmware is picked from the model and year the car itself reports, so there is nothing to choose. While the car is off, the card names the firmware for the model driven last and adds **VIN not checked yet**. The year is checked once the car is on, and the flash button does not work before that. A car of the same model from another year, such as an older Bolt EV, loses that name then. Other cars show **There is no verified firmware for this car** and no flash button. Those can be fitted with **Calibrate the comma pedal** below. In a car with a verified firmware you can choose either.

1. In P, turn the car's power on without starting the engine. With the car off the pedal has no power and cannot be flashed.
2. Press **Flash the firmware** and confirm. Keep your foot off the accelerator. In a Traverse it took a little over 10 seconds.
3. When it is done, turn the car off and on again. In P, press the accelerator slowly to the end.
4. If the engine warning light is on, read the codes with an OBD scanner. **P2122 and P2127** (accelerator sensor voltage low) can be left from the flash, when the pedal signal was gone. Clear them, turn the power off and on, and press the accelerator to the end: the light has to stay off. If it comes back, or with any other code, do not drive.

Good to know:

- The comma cannot read the firmware that is on the pedal. What the pedal came with is therefore not kept, and going back to it takes the original file and a DFU flash. The verified firmware and the ones made by the calibration can be flashed again here at any time.
- While it flashes, the accelerator does nothing and openpilot stops and starts again. The car may store this as a pedal fault and turn on the engine warning light, which does not go off right away when you turn the car off and on. A Traverse kept P2122 and P2127, and the light went off once they were cleared.
- If the flash is cut off, the pedal's bootloader is still there and the same page can flash it again. The accelerator does nothing until that is finished.
- It does not flash out of P, with the engine running, with the battery below 11 V, or when the model and year do not fit. The comma checks all of this in the car before flashing, and P, engine and battery once more right before erasing.
- A pedal whose bootloader does not take this firmware is left alone: it stops before erasing.
- Above 10% difference between the two sensors the car may report a pedal fault.

### Calibrate the comma pedal

> This is new and has not been tried in a real car yet, only with a simulated car and pedal. When it is done, do not go straight onto the road: try it slowly on level ground without other cars, ready to brake. If the car moves off with your foot off the pedal, the pedal is much stronger than before, or the engine light comes on, take the comma pedal out and go back to the car's own connector.

In a Chevrolet with a comma pedal, the pedal card shows **Calibrate the pedal** at the bottom. It measures the car's own accelerator through the OBD scanner, then builds and flashes firmware that makes the comma pedal give the same voltages. The page leads you through 20 steps, one at a time. It takes about 10 minutes.

A car with a verified firmware, such as the Bolt EUV and the Traverse, shows both **Flash the firmware** and the calibration. Try the flash first: it takes about 10 seconds, and that firmware was checked in a real car. If the engine light still comes on or the pedal feels different from the car's own, calibrate it.

It works with a comma pedal of any make. You need an OBD scanner that is set up in Carrot Web. Park on level ground in P. The engine stays off all the way, only the power is turned on.

1. **Getting ready**: turn the car off and take the comma pedal out completely: the connector coming from the car, the connector on the accelerator and the cable to the harness box. Then plug the connector coming from the car straight into the accelerator.
2. **Measuring the car's own pedal**: turn only the power on. It measures with your foot off, pressed to the floor and pressed halfway.
3. **Connecting the comma pedal**: turn the power off and put the comma pedal back on all three connectors. With the power on, firmware for measuring is flashed.
4. **Measuring the comma pedal**: press the same positions again.
5. **Flashing**: the firmware for this car is built and flashed.
6. **Checking the result**: trouble codes that came from the pedal are cleared by themselves, then you press the same positions once more. If it differs from the car's own accelerator it is fitted again, otherwise the two readings are shown next to each other. It also checks that the presses bring no trouble codes back and that the pedal returns when you let go.

Good to know:

- **Do not drive** between the first flash and the end. The page and the pedal card keep saying so. If you stop in the middle, you can go on from there. If the comma pedal goes off and on during the check, the page asks whether it is still the one that was just flashed. If you put in another one, press **Start over**.
- When it asks you to press all the way, keep the mat clear and press **to the floor**. Measured short of that, the readings of the two pedals do not fit together and it asks you to measure again. Press to the floor in the last check too: a wrong measurement before it mostly shows there. Press and let up slowly then. Too fast, and it cannot see what is in between and asks you to press again.
- When it asks you to take your foot off, take it off completely. A mat or a foot that rests on the pedal shifts the result by that much, so it asks you to measure again.
- If the power goes off or the pedal falls silent while the comma pedal is measured or flashed, the measuring firmware is flashed again first, since it might be another pedal by then.
- In cars where the comma goes off with the power, the page shows the rest of the steps at once and goes on by itself when the power is back. Do not close the page meanwhile.
- If the car's own accelerator reads almost the same as it did with the comma pedal, you are asked once whether the comma pedal is really off.
- If the two measurements do not fit together, nothing is flashed and you are asked to measure again.
- For BearTech's pedals for the Bolt and the Traverse the board was measured before, which makes up for a slightly short press. A pedal seen for the first time is fitted only from what is measured now. It is therefore measured once more and has to give the same values before anything is built, and pressing to the floor each time matters more.
- Some pedals cannot be fitted. If the bootloader does not take custom firmware, it stops before anything is erased. If its readings cannot be told from a short press of one of those two pedals, or it cannot reach the voltages this car needs, the fitted firmware is not flashed.
- It has not been tried yet with a pedal that is not BearTech's. On a board with other parts than comma's published pedal design, it may show only after the original firmware was erased that the measuring firmware does not run. Check before you start that you can get that pedal's original firmware file. If it does not run, take the comma pedal out, go back to the car's own connector, and flash its original firmware file by DFU before using it again.
- If the comma pedal is not completely out, the car's connector is not in, or the engine is running, that step stops and says what to do. If the accelerator's sensors are not like those of other Chevrolets, it ends before the pedal is touched.
- If there are trouble codes that have nothing to do with the pedal, it asks once before clearing.
- Other features that use the OBD scanner, such as the turn signals, pause meanwhile.
- The firmware can only be flashed in the car it was made for.
- To give up a calibration in a car with a verified firmware, flash that one again with **Flash the firmware** on the pedal card.

**Keeping the fitted firmware and putting it back**

- Firmware that passed the last check is kept on the comma by itself. The opened pedal card lists it with its date, up to the last 5 for each car. Resetting the comma erases it too.
- **Put back** flashes it again and has you press the accelerator to see that it still matches the car's own. The comma pedal stays in, and it takes 6 steps. The first page says when the firmware was made and that what is on the pedal now is erased, and only **Flash** there flashes it. You need the OBD scanner. Do not drive until the check is done.
- Use it only for the pedal it was made for. With another pedal the last check says that it differs, and you can go on to measure and fit that one. The check needs a press to the floor: short of that, another pedal may not show and can end up a little stronger than the car's own.
- **Flashed last** means the firmware this comma flashed most recently. The comma cannot tell whether the pedal was changed after that.
- Firmware whose saved data is damaged is not listed.

### Jetson update

With a paired Jetson, **Tools → Jetson** shows an update row. A comma update also brings the matching Jetson programs (model server, cluster display, USB link). When the Jetson runs different ones, the row says **A new version for the Jetson**.

- **Get** sends them over USB and installs them. It takes a few minutes, during which the Jetson model and a display on the Jetson are off. The Jetson restarts once if it has to. It only works while parked, and not while the Jetson is preparing a driving model.
- **It also installs itself (since 2026-12-30).** After a comma update and its restart, 30 seconds after the ignition goes off, the comma looks at the Jetson and updates it if it is different. In a car where the Jetson or the comma loses power with the ignition, it happens the next time the car is held in P for a minute with the ignition on (the comma knows this once its power was cut, so from the next start after the update); the others also after 10 minutes in P. It never begins while driving. Right before the Jetson's programs are replaced it looks at the car once more, and if the car moved meanwhile it stops and tries again at the next stop. If you drive off after that look it goes on to the end, so the Jetson's screen and model may be away for some minutes. The row says when it will be. It happens once for every comma version; after three failed installations press **Get** yourself.
- While the Jetson is being updated, `Auto update` neither fetches a new comma version nor restarts the comma.
- **Update history** below it shows when the Jetson was last updated. Press it for past updates (up to 10) and what they changed on the Jetson: the cluster, the model server and the connection. From before 2026-12-30 only the last one is known.
- The update becomes permanent once the new programs run and the comma has logged in again. Otherwise, or after a power cut, the Jetson goes back to the previous version by itself.
- Models stored on the Jetson, its pairing, operating system and firmware are not changed.

### Shortcuts

- `Car Select`: choose the vehicle maker and model.
- For the 2026 electric Staria, select `Hyundai Staria EV 2026`. Its accelerator and gear decoding differs from `Hyundai Staria 2023`; an existing selection is not migrated automatically. Reboot after selecting it, then check gear/pedal indications and CAN errors while parked.
- `Language`: change the Carrot Web language.
- `Web Settings`: configure the Drive layout, video, HUD, AR, and other web-only display options.
- `Info`: view and copy the device type, branch, commit, identifiers, and network information.
- `Bluetooth` (remotes and phones): Bluetooth remote mappings, and pairing a phone for the Bluetooth navigation link (Navigation Input `Bluetooth`) that reads phone navigation without a Navdy. See [Bluetooth navigation input in the settings guide](settings.md) for the pairing steps.
- `Navigation map`: download the road map of Korea for the navigation models, and see whether the route reaches the model. The destination is set in the navigation app of the phone. See [Following the navigation route](#following-the-navigation-route-noo).
- `Theme`: `Automatic (follow the phone)`, `Light` or `Dark`. The choice is saved in that browser only, so a phone and a PC can differ. Drive and Terminal always stay dark.

### Update

- `Get update` (git pull): fetch and integrate new commits for the current branch. The right side shows how many commits are waiting (`New 3`), or `✓` when up to date. When an update is waiting, `What's in this update` below it lists what changes in plain language (Korean, or English where written). The notes come from `openpilot/selfdrive/carrot/update_notes.json` in the repository; commits without a note are listed by their subject under `N changes without a description`.
  - The comma looks for a new update every 30 minutes (about 7 KB each time) and at once when you open Carrot Web (from 2026-12-24). It downloads only when there is one. A slow download gets up to 5 minutes; after a failure the next try waits 30 minutes, then 1 hour, 2 hours and so on, at most once a day. Opening Carrot Web tries again once 10 minutes have passed since the last failure.
  - `Automatic update` uses the same check, so it can take about 30 minutes to pick up a new update. When the same update keeps failing it waits longer each time, from 5 minutes up to 6 hours.
  - An update downloads only what changed after that device was installed. A lock file (`WIP-FR.lock`) left when the power went off during a download is cleared at the next check. `git pull 가능` on the external cluster only shows the result of this check and uses no data of its own.
  - If updates keep failing on a version from before 2026-12-24, run `cd /data/openpilot && rm -f .git/refs/remotes/origin/*.lock && git fetch --depth=1 origin WIP-FR && git reset --hard FETCH_HEAD` in the `Terminal` screen and reboot. Do this while parked, and only on a device that uses the `WIP-FR` branch. Settings stay as they are, but code you changed and commits you made yourself are lost. On another branch it overwrites that branch with `WIP-FR`.
  - After the updated comma has restarted, a page that is still open on a phone or PC opens itself again within a few seconds and goes back to the menu you were in (from 2026-12-25). It waits while a dialog is open, something is typed or chosen but not sent or applied yet, a setting was just changed, the terminal or full screen is in use, or web sound is on in that browser, and does it afterwards. For something typed or chosen it waits five minutes at most after you last touched it. A page opened in a version without this has to be reloaded by hand once.
- `Update history`: when the comma was last updated. Press it for past updates (up to 10) and what they changed (since 2026-12-30). It includes `Auto update`, `Get update`, `Sync`, branch changes and updates made in a terminal.
- `Sync` (git sync): synchronize with the remote branch; local work may be cleaned up.
- `Change log` (git log): inspect commits and choose a commit or branch.
- `Change branch`: choose a local or remote branch.

### Device

- `Screen recording`: a switch that starts and stops screen recording; the elapsed time is shown while recording.
- `Reboot`: reboot the device (asks first).
- `Save tmux log`: capture the current tmux log and download it through the browser.
- `Send tmux log`: request a server-log upload.

CAN diagnostics are uploaded automatically only when a currently received `carState` or `radarState` from the present onroad session reports a real CAN error. A timeout left over from the previous drive is not used, and capture is delayed for five seconds after detection so the log includes the immediate aftermath. In an automatic diagnostic log, `CarrotException can_error queued` means the upload was queued; the preceding `current onroad CAN error detected from ...` line identifies the source used for the decision.

### Settings backup and restore

`Backup`/`Restore` (file), `QR Backup`/`QR Restore`, `Copy` (setting values) and `View` (all values). Compare current and backup values before restoring. A backup from another vehicle or an older branch can have different meaning or recommended ranges even when parameter names match.

### Can't be undone

The red items sit apart at the bottom. Each one asks again before it runs.

- `Discard local changes (git reset)`: move code back to a selected reference (hard/mixed/soft).
- `Reset calibration`: clear camera calibration and start calibration again; the device reboots.
- `Rebuild everything`: rebuild and restart the software.
- `Delete all videos`: delete screen recordings.
- `Delete all logs`: delete stored driving logs.
- `Reset repository` (reset repo): forcibly reset repository remotes and branch state.

> [!CAUTION]
> `Sync`, `Discard local changes`, and `Reset repository` can discard local code changes. If you do not understand the action, do not run it. For a support request, read the current branch and commit from `Info` instead.

After deleting logs or videos, Carrot Web cannot replay or upload them for analysis. Complete any support upload first.

### System command field

The `Command` field (just above the actions that can't be undone) accepts only server-allowlisted Git management or inspection commands and diagnostics such as `df`, `free`, and `uptime`. Type a command and press `Run`; the output appears in the notification panel (tap the status line under the title to open it). Prefer the prepared buttons for routine device operations.

## Logs page

Logs has `Dashcam` and `Screen Record` tabs.

### Dashcam

One drive is one card (from 2026-12-24). You watch the whole drive in one go instead of one-minute segments.

- **The line on a card** runs from the start of the drive to its end: green where cruise was on, blue where only steering was assisted, grey where you drove yourself. The marks above it are what came up then: red `Critical`, yellow `Warning`, purple `Hard brake`, grey for notices, with their counts below. Tap a mark or the line to play from that moment.
- The comma makes the marks by reading the drive's log (`qlog`), once, and keeps the result. It does not read logs while driving; the card then says that the marks fill in once the car is in P.
- **The player** plays the whole drive without a break. Drag along the line, jump to the previous or next mark, or go 10 s back or forward. While an alert was up, its text is shown on the video. The list below (on the right on a wide screen) says what came up at which second; tap an entry to go there, and use the buttons above it to see one kind only.
- **`Send this scene`** asks how much to upload, with the size of each: `This scene` is the minute you are looking at, the five before it and the one after it; `The whole drive` is all of it. Either way, that moment goes along as when the problem happened.
- **`Share`** shares the same 30 s on both sides (60 s) with its driving data as a link. Sharing works only with the ignition off or the car in P, and stops when it moves off.
- **The drive menu (`⋮`):** `Drive summary` summarizes assisted/manual driving time, distance, speed, hard acceleration/deceleration, interventions, and warnings. `Send this whole drive` uploads all of its logs, which hold the whole way you drove. `Show minute by minute` lists the segments as before, with checkboxes, Select all, range selection, and `Upload selected`. In the player the menu also has the minute on screen (recorded-drive replay, log upload, and `qcamera`, `rlog`, or `qlog` download).
- The top-right Logs menu provides sorting and quick upload of the newest 2, 5, or 10 completed logs.

See [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for the complete problem-selection and upload procedure.

### Screen Record

The newest files appear first with name, saved time, and size. Select a row to play it or use the download button on the right to save the original. This tab displays existing recordings; start and stop recording with `Record` on the Drive page.

## Terminal page

Terminal connects to the device's `carrot-terminal` tmux session. It provides reconnect, clear display, `Ctrl+C`, arrows, Tab, and other mobile-friendly helper keys.

Terminal commands run immediately on the device and can have a much wider impact than prepared Tools actions. Do not enter a command you do not understand. If disconnected, try `Reconnect` first. `Clear` only clears the visible terminal display; it does not delete device files.

### Remote support

`Support` creates a time-limited terminal session for an external helper.

1. Enter a short symptom note.
2. Choose only the required duration—normally 15 minutes, 30 minutes, or one hour.
3. Prefer `Approve each` for command permission.
4. Send the support link and PIN only to the designated helper.
5. Read every command shown on the device and approve only what is required.
6. Select `Stop` as soon as support is complete.

Use `Allow all` or an unlimited session only if you understand the risk and will monitor the entire session. Never post the link or PIN in a public channel.

## What this comma tells the branch maintainer

A comma running WIP-FR tells the branch maintainer's server (`https://dash.hyuklee.cc`) that it is installed, once it is online. The maintainer uses this to see which devices use their servers (the HLINK cloud, remote access, log upload, clip sharing) and to stop a device that causes trouble from using them.

- **When:** after the first install, when something it reports has changed (such as the version or the car), and otherwise once a day.
- **What is sent:** the device ID (DongleId), device type, car model, the installed repository, branch and commit, the install date, and a signature showing it is this comma. The signature is a four-minute token made with the comma device key; the maintainer's server uses it only to ask comma's server for this comma's public key.
- **What is not sent:** location, drives, video, VIN, Wi-Fi, accounts and setting values.
- Driving and Carrot Web work the same when the server cannot be reached; the comma tries again later.
- A device the maintainer has blocked cannot use its HLINK key, remote access, log upload to the maintainer's server, or clip sharing. Driving functions and Carrot Web are not affected. When the block is lifted, the same key and address work again.
- The code is in `openpilot/selfdrive/carrot/server/services/hello.py`.

## Connection and display troubleshooting

1. Confirm that the browser and device are on the same network.
2. Check whether the device IP address changed.
3. Confirm the `http://device-IP:7000` address format.
4. Check whether a public Wi-Fi network blocks traffic between clients.
5. Refresh the page. If needed, reboot the device and wait for its services to start.
6. Include device type, vehicle, branch, commit, occurrence time, and exact error text in a support request.

A device with a SIM (cellular data) parked at the edge of a saved Wi-Fi keeps joining and dropping that Wi-Fi, which breaks its Tailscale connection. So while cellular data works and the saved Wi-Fi's signal is below 30, the device rests Wi-Fi autoconnect (the saved networks and passwords stay). It reconnects automatically once the signal holds at 45 or more for 10 s, or once no saved Wi-Fi has been in sight for 30 s. After 3 failed attempts within 5 minutes, even at a usable signal, it rests 5 minutes and then tries again. When cellular data is not working (nothing received over it for 2 minutes) it never rests, and a Wi-Fi you pick on the device screen still connects. A reboot turns autoconnect back on.

If only video is missing, check whether another browser owns the stream, whether the device is ready to provide camera/driving data, and whether the browser supports the required video codec and WebRTC.

## Related guides

- [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md)
- [Understanding Settings](settings.md)
- [Buttons and Presets](buttons-presets.md)
- [Speed and Deceleration](speed-deceleration.md)
- [Cruise and Following Gap](cruise-gap.md)
- [Radar Tracks and Corner Radar](radar.md)
