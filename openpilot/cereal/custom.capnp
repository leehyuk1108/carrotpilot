using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

# you can rename the struct, but don't change the identifier
struct CarrotMan @0x81c2f05a394cf4af {
	activeCarrot @0 : Int32;
	nRoadLimitSpeed @1 : Int32;
	remote @2 : Text;
	xSpdType @3 : Int32;
	xSpdLimit @4 : Int32;
	xSpdDist @5 : Int32;
	xSpdCountDown @6 : Int32;
	xTurnInfo @7 : Int32;
	xDistToTurn @8 : Int32;
	xTurnCountDown @9 : Int32;
	atcType @10 : Text;
	vTurnSpeed @11 : Int32;
	szPosRoadName @12 : Text;
	szTBTMainText @13 : Text;
	desiredSpeed @14 : Int32;
	desiredSource @15 : Text;
	carrotCmdIndex @16 : Int32;
	carrotCmd @17 : Text;
	carrotArg @18 : Text;
	xPosLat @19 : Float32;
	xPosLon @20 : Float32;
	xPosAngle @21 : Float32;
	xPosSpeed @22 : Float32;
	trafficState @23 : Int32;
	nGoPosDist @24 : Int32;
	nGoPosTime @25 : Int32;
	szSdiDescr @26 : Text;
	naviPaths @27 : Text;
	leftSec @28 : Int32;
	vehicleNaviActive @29 : Bool;
	vehicleNaviSpeed @30 : Int32;
	vehicleNaviSectionActive @31 : Bool;
	vehicleNaviAvailable @32 : Bool;
	positionFixMonoTime @33 : UInt64;
	positionMonoTime @34 : UInt64;
	positionSource @35 : Text;
	positionHeadingValid @36 : Bool;
	externalNavigationSource @37 : Text;
	externalNavigationActive @38 : Bool;
	routeTrafficTotalMeters @39 : UInt32;
	routeTrafficSegments @40 : List(RouteTrafficSegment);
	roadLimitSpeedValid @41 : Bool;
	decelerationCandidates @42 : List(DecelerationCandidate);
	laneEstimate @43 : LaneEstimate;
	# TMAP turn code of the coming maneuver (the one xTurnInfo is made from); display only, the external HUD's turn icon.
	# -1 none.
	nTBTTurnType @44 : Int32 = -1;
	# The maneuver after that one: its TMAP code (-1 none) and how far after the coming one it is (m). Display only.
	nTBTTurnTypeNext @45 : Int32 = -1;
	nTBTDistNext @46 : Int32;
	# The road the car is on and the route's destination as the navigation app names them, without szPosRoadName's
	# debug text; display only, the external HUD's road pill. Empty when the app does not send them.
	routeRoadName @47 : Text;
	routeDestinationName @48 : Text;
	# The safety sign ahead for the external HUD (display only; xSpd* stay the control inputs): its TMAP/Carrot SDI
	# code (-1 none: a camera Carrot slows for, else the navigation's own SDI slot such as a bus lane or a bump), the
	# distance to it (m) and its posted limit (km/h, 0 none).
	sdiType @49 : Int32 = -1;
	sdiDist @50 : Int32;
	sdiSpeedLimit @51 : Int32;
	# Original monotonic time of a positive current-link highway/expressway report
	# from the selected navigation source. Zero for ordinary, expired or unknown roads.
	currentHighwayMonoTime @52 : UInt64;
	# E2E longitudinal control's set speed cap (km/h, whole): the lowest speed camera, section, police, Waze or school
	# zone, lifted only by an accelerator floor that camera's own control mode allows (source 'gas'). 250 none; 0 not
	# published (logs before 2026-12-21).
	speedCameraKph @53 : Float32;
	speedCameraSource @54 : Text;
	vehicleNaviAtcRequiresLong @55 : Bool;
	vehicleNaviAtcBlocked @56 : Bool;

	# Current-lane estimate (selfdrive/carrot/lane_index.py), for logs; of control only AutoTurnControl 4 looks at laneFromLeft and at
	# the lane guidance it is made from (selfdrive/carrot/atc_highway.py). 0 means unknown.
	struct LaneEstimate {
		laneFromLeft @0 : Int8;      # 1 = leftmost lane (3 s vote)
		laneFromRight @1 : Int8;     # 1 = rightmost lane
		laneCount @2 : Int8;         # camera + edge when both are known, else the navi through lanes unless they conflict
		leftSource @3 : Text;        # 'camera', 'navi+edge' or ''
		rightSource @4 : Text;       # 'edge', 'navi+camera' or ''
		agreement @5 : Int8;         # 1 camera, edge and navi through lanes agree; -1 navi conflicts with a sensor; 0 not comparable
		cameraLeftLane @6 : Int8;    # this frame's camera line rule: 1, 2 or 0
		edgeRightLanes @7 : Int8 = -1; # this frame's lanes right of ours from the radar edge: 0..2, 3 = 3 or more, -1 none
		naviExport @8 : Bool;        # the Navdy-edition navi app (TMAP or Naver) exports lanes (laneExport 1), even with no lane now
		naviPresent @9 : Bool;       # navi holds fresh lane guidance
		navi @10 : NaviLane;
		naviAhead @11 : List(NaviLane);
		naviThroughLanes @12 : Int8; # navi lanes checked against the sensors (100-300 m before the point, Naver pockets taken off); 0 none
	}

	# Navi lane guidance as sent: TMAP CarrotUiStateData (RGData nLaneCount, nLaneDist, nCurrentLane, ...) or Naver Map
	# (no currentLane; turnInfo / etcInfo with Naver's own bits, see provider).
	struct NaviLane {
		count @0 : Int8;
		distanceM @1 : Int32;        # to the lane guidance point; -1 unknown
		currentLane @2 : Int32;      # TMAP nCurrentLane as sent (meaning unverified)
		turnCode @3 : Int32;         # -1 also when not sent
		roadCategory @4 : Int32;     # -1 also when not sent
		visible @5 : Bool;
		lanePlay @6 : Bool;
		available @7 : List(Int32); # per lane from the left
		turnInfo @8 : List(Int32);
		etcInfo @9 : List(Int32);
		hasCurrentLane @10 : Bool;
		provider @11 : Text;         # 'naver' from the Naver Map export; '' when not sent (TMAP lane4 sends none)
		guideColor @12 : Int8;       # TMAP: the route's colored guide line there: 0 none, 1 pink, 2 green, 3 blue, 4 yellow, 5 light green, ... (Naver: etcInfo >> 16)
	}

	# Display-only observations; never inputs to speed control.
	struct DecelerationCandidate {
		source @0 : Text;
		speedKph @1 : Float32;
		targetKph @2 : Float32; # zero means the endpoint is unknown
		distanceM @3 : Float32; # negative means unavailable
	}

	struct RouteTrafficSegment {
		endM @0 : UInt32;
		status @1 : Text;
	}
}

struct CarrotNaviState @0xaedffd8f31e7b55d {
	schemaVersion @0 :UInt16;
	generation @1 :UInt64;
	sessionId @2 :Text;
	publishMonoTimeNanos @3 :UInt64;
	connected @4 :Bool;
	vehicle @5 :Vehicle;
	guidanceCurrent @6 :Guidance;
	guidanceNext @7 :Guidance;
	laneCurrent @8 :Lane;
	laneAhead @9 :List(Lane);
	speed @10 :Speed;
	trafficSignal @11 :TrafficSignal;
	crossroad @12 :Crossroad;
	route @13 :Route;
	navigationStatus @14 :NavigationStatus;

	struct ItemMeta {
		present @0 :Bool;
		sequence @1 :UInt64;
		sourceTimestampMillis @2 :UInt64;
		receivedMonoTimeNanos @3 :UInt64;
	}

	struct Vehicle {
		meta @0 :ItemMeta;
		latitude @1 :Float64;
		longitude @2 :Float64;
		headingDeg @3 :Float32;
		speedKph @4 :Float32;
		roadName @5 :Text;
		virtualGps @6 :Bool;
	}

	struct Guidance {
		meta @0 :ItemMeta;
		distanceM @1 :Int32;
		timeSec @2 :Int32;
		turnType @3 :Int32;
		roadName @4 :Text;
		mainText @5 :Text;
		nearDirection @6 :Text;
		midDirection @7 :Text;
		farDirection @8 :Text;
		pointValid @9 :Bool;
		latitude @10 :Float64;
		longitude @11 :Float64;
	}

	struct Lane {
		meta @0 :ItemMeta;
		count @1 :Int16;
		distanceM @2 :Int32;
		visible @3 :Bool;
		lanePlay @4 :Bool;
		currentLane @5 :Int16;
		turnCode @6 :Int32;
		turnInfo @7 :List(Int16);
		etcInfo @8 :List(Int16);
		available @9 :List(Int16);
		guideLineColor @10 :Int16;
		roadCategory @11 :Int16;
		voiceCode @12 :Int16;
		roadCategoryValid @13 :Bool; # explicit source field, not the default zero
	}

	struct Speed {
		meta @0 :ItemMeta;
		currentKph @1 :Float32;
		roadLimitValid @2 :Bool;
		roadLimitKph @3 :Int16;
		sdiPresent @4 :Bool;
		sdiType @5 :Int32;
		sdiDistanceM @6 :Int32;
		sdiSpeedLimitKph @7 :Int16;
		sectionPresent @8 :Bool;
		sectionActive @9 :Bool;
		sectionSpeedLimitKph @10 :Int16;
		sectionAverageKph @11 :Float32;
		sectionOverallAverageKph @12 :Float32;
		sectionRemainingDistanceM @13 :Float32;
		sectionRemainingTimeSec @14 :Int32;
		sectionProgress @15 :Float32;
		sectionSuspended @16 :Bool;
		sectionOffRoute @17 :Bool;
		sdiSectionType @18 :Int32;
		sdiBlockType @19 :Int32;
		sdiBlockSpeedKph @20 :Int16;
		sdiBlockDistanceM @21 :Int32;
		secondarySdiPresent @22 :Bool;
		secondarySdiType @23 :Int32;
		secondarySdiDistanceM @24 :Int32;
		secondarySdiSpeedLimitKph @25 :Int16;
		secondarySdiSectionType @26 :Int32;
		secondarySdiBlockType @27 :Int32;
		secondarySdiBlockSpeedKph @28 :Int16;
		secondarySdiBlockDistanceM @29 :Int32;
	}

	struct TrafficSignal {
		meta @0 :ItemMeta;
		visible @1 :Bool;
		distanceM @2 :Int32;
		source @3 :Text;
		redValid @4 :Bool;
		redOn @5 :Bool;
		redRemainSec @6 :Int16;
		leftValid @7 :Bool;
		leftOn @8 :Bool;
		leftRemainSec @9 :Int16;
		greenValid @10 :Bool;
		greenOn @11 :Bool;
		greenRemainSec @12 :Int16;
		rightValid @13 :Bool;
		rightOn @14 :Bool;
		rightRemainSec @15 :Int16;
		uturnValid @16 :Bool;
		uturnOn @17 :Bool;
		uturnRemainSec @18 :Int16;
		uiCounterValid @19 :Bool;
		uiCounterRemainSec @20 :Int16;
	}

	struct Crossroad {
		meta @0 :ItemMeta;
		visible @1 :Bool;
		distanceM @2 :Int32;
		imageCode @3 :Int32;
		imageUrl @4 :Text;
	}

	struct Coordinate {
		latitude @0 :Float64;
		longitude @1 :Float64;
	}

	struct Route {
		meta @0 :ItemMeta;
		remainingDistanceM @1 :Int32;
		remainingTimeSec @2 :Int32;
		movedDistanceM @3 :Int32;
		movedTimeSec @4 :Int32;
		totalDistanceM @5 :Int32;
		polyline @6 :List(Coordinate);
	}

	struct NavigationStatus {
		meta @0 :ItemMeta;
		mode @1 :Text;
		guidanceActive @2 :Bool;
		offRoute @3 :Bool;
		routePresent @4 :Bool;
	}
}

struct CarrotNaviMedia @0xf35cc4560bbf6ec2 {
	schemaVersion @0 :UInt16;
	sessionId @1 :Text;
	kind @2 :Text;
	name @3 :Text;
	sequence @4 :UInt64;
	sourceTimestampMillis @5 :UInt64;
	receivedMonoTimeNanos @6 :UInt64;
	present @7 :Bool;
	messageType @8 :UInt8;
	formatOrReason @9 :UInt8;
	flags @10 :UInt16;
	width @11 :UInt16;
	height @12 :UInt16;
	reason @13 :Text;
	payload @14 :Data;
}

struct CustomReserved3 @0xda96579883444c35 {
}

struct CustomReserved4 @0x80ae746ee2596b11 {
}

struct CustomReserved5 @0xa5cd762cd951a455 {
}

struct CustomReserved6 @0xf98d843bfd7004a3 {
}

struct CustomReserved7 @0xb86e6369214c01c8 {
}

struct CustomReserved8 @0xf416ec09499d9d19 {
}

struct CustomReserved9 @0xa1680744031fdb2d {
}

struct RoadMarks @0xcb9fd56c7057593a {
  # The road as a tidy drawing, made on the Jetson from the road camera's recording (tools/jetlink/hud_marks.py): parallel lanes
  # of one width, and what is painted or stands on the road set straight into them. For drawing. For control AutoTurnControl 4 alone
  # reads lines, laneCount, laneIndex, posts, guides and beside (selfdrive/carrot/road_view.py): where the car is, which line it may cross,
  # and to hold a lane change back.
  # Positions are in modelV2's frame (metres; x forward from the camera, y to the right) at timestampEof.
  frameId @0 :UInt32;
  timestampEof @1 :UInt64;
  valid @2 :Bool;
  speed @3 :Float32;         # m/s and rad/s (positive turns left) at that moment, so a screen can move the drawing on
  yawRate @4 :Float32;       # between two messages
  marks @5 :List(Mark);
  lines @6 :List(Line);      # the lines of the road from left to right. Empty: not known, then modelV2's own are all there is
  laneCount @7 :UInt8;       # lanes in the driving direction, 0: not sure
  laneIndex @8 :UInt8;       # the one the car is in, 1: the leftmost (at the center line), 0: not sure
  posts @9 :List(Post);      # posts standing on the road (lane delineators, bollards)
  laneWidth @10 :Float32;    # metres, the same for all lanes
  center @11 :List(Float32); # the middle of the car's lane: x0, y0, x1, y1, ...
  open @12 :List(Float32);   # where no line is drawn (crosswalks): from x0 to x1, from x2 to x3, ...
  leftEdge @13 :List(Float32);       # how far the road reaches (its kerb) to the left of the center, in metres at each of the center's
  leftEdgeAlpha @14 :List(Float32);  # points, and how much of that is to be drawn there, 0..1: nothing where a side street opens
  rightEdge @15 :List(Float32);      # to the right, positive too
  rightEdgeAlpha @16 :List(Float32);
  sides @17 :List(Side);             # roads that go off to a side, also while there is no center (the car turns)
  leftOpen @18 :List(Float32);       # where no left kerb is drawn, as open for the lines: the corners of the sides are there
  rightOpen @19 :List(Float32);
  roadEnd @20 :Float32;              # so far ahead the road ends at the far kerb of the one it meets, 0: it goes on
  others @21 :List(Other);           # who else is on the road, as a small network has found them in one picture (tools/jetlink/hud_cars.py).
  othersEof @22 :UInt64;             # The same ones come again until it has looked at the next one. When that one was taken, 0: it does not look
  besideEof @23 :UInt64;             # these four: only in recordings of 2026-12-28 to 30, when the Jetson looked through the windows for cars
  leftBeside @24 :Bool;              # beside us (docs/window_cars_20261228.md: why they went). Nobody writes or reads them now
  rightBeside @25 :Bool;
  driverCamera @26 :Bool;
  guides @27 :List(Guide);           # the colored bands along the middle of a lane that lead to an exit or fork
  leftPosts @28 :Bool;               # orange posts stand along our lane's left line farther ahead (up to 60 m), before each one of them
  rightPosts @29 :Bool;              # can be told (posts); by day

  struct Guide {
    id @0 :UInt32;           # stays the same while it is followed
    color @1 :GuideColor;
    y @2 :Float32;           # metres to the right of the middle of our lane
    lane @3 :Int8;           # it is painted in: 0 ours, 1 the next one to the right, -1 to the left
    alpha @4 :Float32;       # 0..1, fades in and out
  }
  enum GuideColor { pink @0; green @1; }

  struct Other {
    id @0 :UInt32;           # stays the same while he is followed
    kind @1 :Who;
    x @2 :Float32;           # his near end, metres ahead of the camera at othersEof (within about 5 %, 10 % beyond 50 m)
    y @3 :Float32;           # to the right
    speed @4 :Float32;       # m/s over the ground along our way, below 0: toward us
    across @5 :Float32;      # and across it, to the right
    faces @6 :Int8;          # 1: he goes our way, also when he stands just now, -1: toward us, 0: across it, or a person
  }
  struct Mark {
    id @0 :UInt32;           # stays the same while the mark is followed
    kind @1 :Kind;
    color @2 :Color;
    alpha @3 :Float32;       # 0..1, fades in and out
    xy @4 :List(Float32);    # a closed outline: x0, y0, x1, y1, ...
  }
  struct Line {
    place @0 :Int8;          # 0: the left line of the car's lane, 1: its right line, 2: the next one to the right, -1: ... It
                             # runs (place - 0.5) * laneWidth to the right of the center
    style @1 :Style;
    color @2 :Color;
    alpha @3 :Float32;       # 0..1, fades in and out
    edge @4 :Bool;           # the road ends here
    begin @5 :Float32;       # it is there from so many metres ahead
    end @6 :Float32;         # up to there, as far as a lane begins or ends; both 0: all along
    bends @7 :List(Float32); # x0, x1, y0, y1, ...: up to x0 it runs y0 metres to the right of its place, from x1 on y1, and straight over
                             # in between, as where a lane opens beside it; the next four go on from there. Empty: always in its place
    seen @8 :Bool;           # its paint was seen within the last second: style and color are not assumed. In the dark, of a
                             # dashed one beside our lane: its strokes come at even steps, as snow lets a solid one show in pieces, too.
                             # Of the others nobody looks at that
  }
  struct Post {
    id @0 :UInt32;           # stays the same while the post is followed
    x @1 :Float32;           # its foot
    y @2 :Float32;
    height @3 :Float32;      # metres
    alpha @4 :Float32;       # 0..1, fades in and out
    striped @5 :Bool;        # red (orange) with white bands; otherwise plain grey
  }
  struct Side {
    id @0 :UInt32;           # stays the same while it is followed
    alpha @1 :Float32;       # 0..1, fades in and out
    near @2 :List(Float32);  # its kerb on the near side: x0, y0, x1, y1, ... from this road's kerb round the corner and out
    far @3 :List(Float32);   # that on the far side, as many points; the ground is between the two. Beyond the last but one it fades
    centerLine @4 :Bool;     # a road for both directions, large enough for a yellow line in its middle
    inner @5 :List(Float32); # x0, y0, x1, y1: on the middle of this road, before and behind the junction. While there is no center the
                             # ground is drawn from there on
  }
  enum Who { car @0; truck @1; moto @2; ped @3; }
  enum Kind { crosswalk @0; stopLine @1; arrow @2; symbol @3; hatch @4; }   # hatch: a stripe, or the rim, of ground nobody may drive on
  enum Color { white @0; yellow @1; blue @2; }
  enum Style { solid @0; dashed @1; doubleSolid @2; solidDashed @3; dashedSolid @4; }   # left to right
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}

# BLE ELM327 OBD dongle (selfdrive/carrot/obd/obdd.py, param ObdBleDongle). Display/logging only, never read by controls.
struct ObdTire {
  pressurePsi @0 :Float32;
  temperatureC @1 :Float32;
}

# One ELM327 response payload after the 62 xx xx echo, so old logs can be re-decoded when an offset is corrected.
struct ObdRaw {
  ecu @0 :UInt16;       # request header, e.g. 0x7A0
  did @1 :UInt16;       # UDS 0x22 data identifier, e.g. 0xC00B; 0xF400 | pid = OBD Mode 01 PID from 0x7E0 (non-EV cars)
  data @2 :Data;
  monoTime @3 :UInt64;  # monotonic ns when the response arrived
}

struct ObdData @0xa4f1eb3323f5f582 {
  state @0 :Text;            # off | waiting (car not identified yet) | radio | searching | connecting | polling | error:<why>
  connected @1 :Bool;
  tires @2 :List(ObdTire);   # FL, FR, RL, RR; empty until the first read
  tiresMonoTime @3 :UInt64;  # monotonic ns of the last good 7A0 22C00B
  # Unknown or unread values are NaN and lists are empty (cellVoltageMaxNo/MinNo: 0, cells count from 1).
  socBms @4 :Float32;
  socDisplay @5 :Float32;
  soh @6 :Float32;
  packVoltage @7 :Float32;   # V
  packCurrent @8 :Float32;   # A, + discharge
  packPower @9 :Float32;     # kW
  battTempMax @10 :Float32;
  battTempMin @11 :Float32;
  battHeaterTemp @12 :Float32;
  moduleTemps @13 :List(Float32);
  availChargePower @14 :Float32;     # kW
  availDischargePower @15 :Float32;  # kW
  cellVoltageMax @16 :Float32;
  cellVoltageMaxNo @17 :UInt8;
  cellVoltageMin @18 :Float32;
  cellVoltageMinNo @19 :UInt8;
  cellVoltages @20 :List(Float32);
  cumEnergyCharged @21 :Float32;     # kWh
  cumEnergyDischarged @22 :Float32;  # kWh
  cumChargeAh @23 :Float32;
  cumDischargeAh @24 :Float32;
  operatingHours @25 :Float32;
  isolationKohm @26 :Float32;
  auxBatteryVoltage @27 :Float32;
  motorRpmFront @28 :Float32;
  motorRpmRear @29 :Float32;
  motorTorque @30 :Float32;          # Nm
  dcLinkVoltage @31 :Float32;
  inverterCapVoltage @32 :Float32;
  mcuTemp @33 :Float32;
  remainingEnergy @34 :Float32;      # kWh
  indoorTemp @35 :Float32;
  outdoorTemp @36 :Float32;
  requestedChargeCurrent @37 :Float32;
  raw @38 :List(ObdRaw);     # every response received since the previous message
  # 7E4 220135/220136 per-module figure in %, as the owner's logger (det_m01..32): 100.0 = new, lower = more worn.
  moduleDeterioration @39 :List(Float32);  # modules 1..32 (6 cells each); NaN for a half not read
  deteriorationMax @40 :Float32;           # highest module % (least worn)
  deteriorationMaxCellNo @41 :UInt8;       # 220105 byte 30 (Torque "Minimum Deterioration Cell No"); 0 unknown
  deteriorationMin @42 :Float32;           # lowest module % (most worn)
  deteriorationMinCellNo @43 :UInt8;       # 220105 byte 27 (Torque "Maximum Deterioration Cell No"); 0 unknown
  # Read set by car (obdd profile_of, from CarParams): "ev" = Hyundai/Kia EV (fields above), "ice" = every other car
  # (SAE J1979 Mode 01 from 0x7E0 below, plus tires/indoor/outdoor); "" before the first connect.
  profile @44 :Text;
  engineRpm @45 :Float32;             # rpm
  coolantTemp @46 :Float32;           # degC
  engineLoad @47 :Float32;            # % (calculated load)
  intakeAirTemp @48 :Float32;         # degC
  fuelLevel @49 :Float32;             # %
  controlModuleVoltage @50 :Float32;  # V
  ambientAirTemp @51 :Float32;        # degC
}
