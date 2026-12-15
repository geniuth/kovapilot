"""KOVA lane change mode (steering.lane_change_mode): 0 off, 1 on steering input (nudge), 2 automatic.

0 (off): openpilot does not change lanes: a turn signal does not start the stock lane change, the car
keeps its lane and the driver changes lanes by hand.

The cruise MAIN off (carState.cruiseState.available false: the driver turned the openpilot MAIN off, or the car does not
offer cruise; janpoo 2026-12-01 00:43, 00:52) works like 0 in every mode: always-on steering keeps the car in its lane, a
turn signal (the driver's or the nudge) starts no lane change, a pending one (preLaneChange) ends, and the cluster lane
change icon shows no lane change (kovapilot/hud/lane_display.py reads the same lane_change_disabled). A lane change that
has already started when the MAIN goes off is finished (decision 2 A): turning the MAIN off then is not a cancel.

1 (on steering input) and 2 (automatic) start a lane change only when the side lane is clear by every side-lane source
(side_lane_clear): the car blind-spot monitor is present, its frame is fresh and that side has been clear for
BLINDSPOT_CLEAR_TIME (BLINDSPOT_CLEAR_TIME_NO_RADAR without radar data), the model has seen a lane there for
SIDE_LANE_HOLD, and on cars whose radar is used
(CarParams.radarUnavailable False) the radar has seen no object in that lane near or closing and no moving car ahead in
it within the side front gap (RadarTrackSource, below) for RADAR_CLEAR_TIME, nor (kova_frontcell_1209) a car in the
trusted stock front cell of that side within the same gap (FrontCellSource, below). 1 starts when the driver nudges the wheel
that way, as stock openpilot. 2 also starts without the nudge
a start delay after the driver turns on one blinker (by driving personality, kovapilot/config/personality_weights.py
LANE_CHANGE_START_DELAY_S: 0.7 / 1.0 / 1.3 / 1.5 s for distance levels 1-4, standard 1.0 s; the side-lane checks do not
follow the personality) when

  * openpilot is engaged (cruise; not always-on steering alone),
  * the speed is at least AUTO_LANE_CHANGE_MIN_SPEED,
  * the side lane is clear (above),
  * the navigation app does not report the leftmost lane going left or the rightmost lane going right (kovaNavigation
    laneCount / currentLane within 2 s, nav_blinker.nav_edge; janpoo 2026-11-30 10:46: a camera or navigation outermost
    lane blocks, the camera through the model lane check above; without lane info only the camera and radar decide;
    selfdrived shows 'Outermost Lane'; the nudge and the driver's own lane change are not changed; the lane line camera
    that could allow it, steering.lane_camera_nav_edge, is removed by kova_frontcell_1209: this block always holds,
    as with that setting 0 before; KOVA: 차선 카메라(내비 끝 차로 허용) 뺌 — 내비 끝 차로는 늘 차단),
  * driver monitoring is off, or on and not warning,
  * the driver has not braked or steered the other way since the blinker came on, and this blinker has not already
    started an automatic lane change (one automatic lane change per blinker) nor taken the car into the next lane
    (by hand too; back in the original lane it is judged again, below).

Vehicles without a blind-spot monitor keep the stock nudge in 1 and 2 (a radar object still blocks it, below). Before the
car has crossed into the new lane, a blind-spot warning or a radar object on the target side, braking, steering the other
way, disengaging (not by the cruise MAIN off, above) or a stale blind-spot frame cancels an automatic lane change and steers back to the centre of the original
lane (ReturnPath, below); once it has crossed (more than half: the car centre CROSSED_PAST past the line, or the model
relabels the lines), the lane change is left to finish in the new lane, also when the turn signal goes off then (a turn
signal going off never cancels a lane change, before or after crossing; janpoo 2026-11-30 21:13). A lane change the driver
started with the nudge (1 and 2, cars with a blind-spot monitor) is watched the same way after it starts (janpoo
2026-11-29 19:50, safety decision): before crossing, a blind-spot warning, a radar object or a rear cell car on the target
side, or the driver steering the other way, cancels it and steers back; braking, a stale blind-spot frame and driving
without cruise do not (the driver drives it). The driver wins (driver_pushes): while the driver keeps steering towards the
target side (steeringPressed with the torque that way, DRIVER_PUSH_HOLD_TIME across a short release) a side car does not
cancel either lane change, and a return to the original lane ends when the driver steers back towards the target side, so
openpilot never pulls against the driver (2026-11-28 IONIQ 9 drive 0000079f segment 58: the driver kept pushing through a
blind-spot warning that came on during the change and finished it). Before 2026-11-29 the nudge lane change was not
watched after it started, as in stock openpilot, carrot and sunnypilot.

One lane per turn signal (janpoo 2026-11-30 21:13 1A, DesireHelper): when a lane change ends with the turn signal still on
(the stalk held), the car keeps the new lane with the signal on; the next lane change needs the signal off and on again,
for the nudge and the automatic start alike (before: DesireHelper went straight back to preLaneChange and a held stalk
changed lanes again; 2026-11-30 drive 000007ba segment 11, 676-703 s).

Crossed with the signal on (kova_crossblinker_1204, janpoo 2026-12-04 22:32 'A', plan 22:40): a signal that has taken
the car into the next lane while it waits in preLaneChange (the driver crossing by hand while a side car or the start
delay holds the automatic start: blinker_crossed, watch_blinker_crossing) starts no automatic lane change any more
(block_reason 'used', engaged as well as on engaging), so the car does not go on into the lane after it (before: on
keeping the signal on, about 2 s after the blind-spot warning went off the automatic start took the car one lane more).
The nudge that way is unchanged (the driver asks for it), and so are the signal off and on again (a new signal) and an
automatic lane change the signal has already started (used). Back in the original lane (the same two signs the other
way: no model relabelling towards the signal side left and the car centre CROSSED_PAST inside that line again) the
signal is judged again: blinker_crossed clears, used does not.

Engaging with the turn signal on (kova_blinkerresume_1204, janpoo 2026-12-04 20:47 "깜빡이를 켜둔 상태에서 다시 악셀을
밟아 크루즈가 켜지면 자동 차선 변경조건를 확인하고 변경 가능하다면 진입", decision 2 A at 21:02; pedal_resume no longer keeps the
accelerator from starting with the signal on): on cars whose lane changes are judged (1 and 2 with a blind-spot
monitor) the model frame where openpilot engages (carControl.enabled false to true: the accelerator, SET / RES or the
first start alike) with one turn signal on counts as that signal coming on (renew in update, blinker_renewed): the start
delay counts again from then, a brake or opposite steering before it (cancelled) is forgotten, and DesireHelper goes
from off to preLaneChange with the speed floor of the signal coming on (AUTO_LANE_CHANGE_MIN_SPEED engaged in 2,
LANE_CHANGE_SPEED_MIN otherwise; below it this signal changes no lane, also when the car is faster later; the signal
off and on again is a new one). A signal whose lane change has crossed into the next lane (automatic, nudge or by hand:
track_crossing, or the model relabelling the lines towards it or the car centre CROSSED_PAST over that line,
watch_blinker_crossing) changes no lane again then (used stays); one that started and ended before crossing (cancel,
return), or that came back into the original lane before engaging (kova_crossblinker_1204), is judged again. Braking or
steering the other way after engaging cancels as before; during a lane change,
disengaging, the MAIN off, the setting 0, cars without the judged lane change and engaging without a turn signal are
unchanged. The side-lane checks, the driver monitoring, the outermost lane and the setting 1 nudge are as above.

The return to the original lane (janpoo 2026-11-30 21:13 2A, 21:19): one state from the cancel on (ReturnPath: where the
original lane is; ReturnPlan: where the car should be over time) and one row of RETURN_PROFILES for all of it. Normally
the car is back in about RETURN_PROFILES['normal'].time_s with the
steering wheel angle changing at most rate_deg_s (ReturnPlan: never faster than time_s, longer when the angle rate needs
it, as for a large offset at low speed); when a car comes from behind on the side of the cancelled lane change (the stock rear
cell of that side, the values the lane change block uses: closing faster than RETURN_URGENT_CLOSING, or reaching the car
within RETURN_URGENT_TIME at its closing speed, for REAR_CELL_HOLD_FRAMES) the urgent row (half the time, twice the angle
rate) is used from then on, with a new plan from where the car is then. The original lane is followed through the model
relabelling its lane lines: the path is
dead-reckoned from the car curvature and matched to the model lane nearest to it (RETURN_TRACK_GATE). While the driver
steers back towards the original lane the return follows the car instead of holding it to the plan, and plans again from
where the driver leaves it. Until 2026-11-30
the return steered to the model's current lane at once with the 2 m/s^2 limit; drive 000007ba segment 25 (1540.35 s,
51 km/h): the car drifted 0.24 m past the line after the cancel, the model then called the target lane current
(1540.55 s) and the return turned from 20.0 degrees left to 13.6 degrees right while the driver pushed left.

The new-lane settle (kova_lcsettle_1204, janpoo 2026-12-04 10:15 'B', plan 11:07 / 11:08): once a lane change has crossed
(the car centre CROSSED_PAST past the line or the model relabelling the lines, track_crossing) the new lane is followed
like the original lane in a return (a ReturnPath on the lane beyond the crossed line: the model's current lane once it has
relabelled the lines, the next pair before that). While the lane change goes on, and
for SETTLE_WINDOW_S after it ends, the car is steered to the centre of that new lane (the same ReturnPlan, feedback and
RETURN_PROFILES rows as the return, only the target is the new lane) when (a) the model path SETTLE_PATH_T ahead is past
the far line of the new lane (the line to the next lane) SETTLE_PATH_WAIT_S after the model has relabelled the lines, (b) the car is more than
SETTLE_PAST_CENTRE past the new lane
centre and still moving toward the next lane, or (c) the lane change started with the car centre within SETTLE_LATE_LINE
of the line it crossed (from the crossing on). The normal row is used, the urgent row for (c) and when the normal plan
comes within SETTLE_URGENT_MARGIN of the far line. It hands back to the model as a return does (within RETURN_DONE_OFFSET
of the new lane centre for RETURN_DONE_TIME with the model lane change probability below RETURN_DONE_PROB), after
RETURN_TIME_MAX at most, going over to the model curvature at the row's steering wheel angle rate (SETTLE_JOIN_S at
most); also when the new lane is lost (matched to no model lane for SETTLE_LOST_S), and it starts only with both lines of
the new lane seen (SETTLE_LINE_PROB). The driver steering toward the next lane (SETTLE_HAND_*: |torque| over SETTLE_HAND_TORQUE that way
for more than SETTLE_HAND_TIME, or a push from before the crossing going on SETTLE_HAND_CARRY_TIME past it) ends it at once
and keeps it from starting (the curvature sent then follows the car, then goes over to the model's); steering toward the new
lane centre keeps it, following the car as a return does. The turn
signal coming on again, a new lane change (the nudge or automatic), lateral control off (DesireHelper.stopped) and the car
past the far line before it starts end it; one per lane change. Lane changes before crossing, cancels and the return are
unchanged. modelV2.meta.kovaAutoLaneChange shows it (settlePath / settlePathUrgent (a), settlePast / settlePastUrgent (b),
settleLate (c)); lane_centering waits as for a return. Drive 000007d1 segment 40 (2026-12-03 20:02:12, 45 km/h, a merge
to the left that started 0.15 m from the line): after crossing the model path 4 s ahead went 1.58 m past the far line, the
driver held the wheel against it 3.65 s at up to 646 and the car still went 0.64 m past the new lane centre; drive
000007cf segment 15 (07:35:59, 65 km/h, started 0.2 m from the line, no hands): 0.81 m past it, the probability back at
0.95 after the lane change ended (kova_mergelc2_1204: the 3 lane changes started 0.15-0.38 m from the line all went on or
were held by the driver, the 3 started 1.05-1.79 m from it settled).

The new-lane settle on dim lines (kova_lc2lanefix_1207, janpoo 2026-12-07 07:17:15 'A', 14:18:10): a lane change whose new
lane was seen as it crossed (both lines of the followed pair at SETTLE_LINE_PROB or more in a frame within SETTLE_PATH_WAIT_S
of the crossing, settle_clear) may start the settle with both lines at SETTLE_DIM_LINE_PROB or more after that; one whose new
lane was dim at the crossing (drive 000007d1 19:56:42) needs SETTLE_LINE_PROB as before. Before it starts, the car within
SETTLE_FAR_LINE_MARGIN of the far line of the new lane (or past it) ends the watch, for every lane change. Once started it is
as before. Drive 000007e6 segment 17 (2026-12-07 06:18:22, a merge to the left at 51-63 km/h at night on a wet road, no
hands): one lane change crossed two lines (06:18:23.96 and 06:18:28.22); the new lane was seen at the first crossing
(0.54-0.87) but both its lines were under 0.5 (0.01-0.36) from 06:18:24.91, when the model path 4 s ahead went past the far
line, until the second crossing, where the settle started with the car 0.00 m from the far line and pulled it back to the
first new lane (settlePastUrgent).

The blind-spot start (kova_bsmlcfix_1204 3 A, janpoo 2026-12-04 20:48; taken alone by kova_bsmlcstart_1205, janpoo
2026-12-05 07:02 'A': the start only. Drive 000007d5 segment 74, 19:24:00: the automatic lane change started 1.95 s after the
blind-spot warning went off, the car that had been in the blind spot 20 m behind in the rear cell, and its warning came back
1.5 s later): a start, automatic or by the nudge, needs the blind spot clear for BLINDSPOT_CLEAR_TIME (3.0 s, was 2.0 s;
BLINDSPOT_CLEAR_TIME_NO_RADAR the same) and, with trusted rear cells, no car in the rear cell of that side within
REAR_CELL_FAR_DIST, closing or not (it waits, rear_cells_wait; with untrusted cells the blind spot alone, as before). The car
within REAR_CELL_FAR_DIST does not cancel a lane change in progress. The cancel, the return (its rows, the driver's hand, the
hand-back to the model), the lane change steering and one start per turn signal are as before. The speed side,
kovapilot/longitudinal/lane_change_speed.py, is as before (kova_bsmlcstart2_1205, janpoo 2026-12-05 08:04): it slows
only for a car in the side lane ahead, to go in behind it, also while the start waits for a car behind.

The one-touch hold (kova_lcfix_1206, steering.lane_change_one_touch_hold, off by default; janpoo 2026-12-06 lcclear: with
a one-touch turn signal the car waited and the signal went off before the side lane was clear; plan 3/3 11:39,
decisions 3 B and 4 A with no answer): with it running (selectable only with the lane change 2 and the automatic turn
signal 2 on a car with the blind-spot monitor whose turn signal openpilot lights, config/setting_conditions.py; and this
session can light it, nav_blinker.nav_blinker_session_output) a one-touch (the driver's stalk back within
ONE_TOUCH_STALK_S, carState.blinkerStalkFresh) towards an automatic lane change waiting in preLaneChange (engaged, this
signal not cancelled, used or crossed, in Drive) makes openpilot keep that turn signal on at once (one_touch_hold,
nav_blinker.NavBlinker: the request starts before the stock 7 flashes end and the lamp stays the driver's for
DesireHelper and this class, so the wait goes on with its start delay, used and cancelled). It ends when the lane change
starts (the lane change turn signal goes on from there), ONE_TOUCH_HOLD_MAX_S after the one-touch press, or on anything
that ends the wait: braking or steering the other way (cancelled), disengaging, the MAIN off, the setting or the mode,
out of Drive, the stalk value unknown, the stalk touched again (the same side: a one-touch holds anew; the other side,
also briefly, ends it: drive 000007df 20:36:32.45), the other turn signal, a crossing by hand (used) or the wait ending.
Then the request ends: past the stock flashes its dying lamp is openpilot's (nav_blinker mask tail), DesireHelper goes
off and no new turn signal comes from it; sooner (nav_blinker ONE_TOUCH_LAMP_S) the stock one-touch may still flash and
that lamp is the driver's as without the hold, the wait going on as before until it is off. A held stalk, a lamp without the
driver's stalk (the navigation turn signal), hazards, the setting off and cars that cannot light it are as before.

The cancel press (kova_blinkcancel_1209, janpoo 2026-12-09 19:52 'SPAS 깜빡이 취소 로직', 23:24 decisions 1 A, 2 A, 3 A;
plan kova_retap2_1209): the driver's stalk (either side, a one-touch or held) while openpilot's turn signal is lit or within
its tail (nav_blinker: the navigation turn signal, the lane change turn signal or the one-touch hold; comma_lamp of the
driver view), or while the block of an earlier one holds, cancels it: openpilot's turn signal ends and does not come back
for that (as before), the wait of that turn signal is cancelled as braking cancels it (cancelled), and until both lamps
have been off TAP_BLOCK_LAMPS_OFF_S (at most TAP_BLOCK_MAX_S from the last press) no automatic lane change starts
('tap_cancel', whatever side the car lights from the press: the stock one-touch flashes about 5.2 s) and no one-touch hold
begins. The driver's nudge changes lanes as before meanwhile (decision 3 A). During a lane change before crossing a cancel
press the other way cancels it and steers back as steering the other way does ('opposite_stalk', decision 2 A); the same
way the lane change goes on (its turn signal ends, the block follows). With decision 1 (one_touch_tap_off: no switch yet,
off on the car; kova_adrvhold2_1209: the labs switch steering.lane_change_one_touch_tap_off, off by default) a one-touch the
same way during a hold is a cancel press too; off, it holds anew as before. Without
openpilot's turn signal (cars without the SPAS turn signal, the automatic turn signal off or 1 in a lane change, no session
flag), the stalk value unknown or hazards nothing changes.
KOVA: 콤마 깜빡이 중 레버 = 취소 누름(기다림 취소, 램프가 꺼질 때까지 자동 시작·새 원터치 유지 차단, 핸들 밀기는 허용),
선 넘기 전 반대쪽 = 반대 핸들처럼 취소. ① 은 스위치 없이 늘 끔.

A radar object blocks the nudge exactly as a blind-spot warning does in stock openpilot (DesireHelper stays in
preLaneChange, selfdrived shows the stock laneChangeBlocked alert through modelV2.meta.kovaLaneChangeBlocked) on every car
whose radar is used. An object standing still (RADAR_STATIONARY_SPEED: guard rails, tunnel walls, parked cars) blocks only
while it is within RADAR_NEAR_DIST of the front bumper; moving objects also while closing in. Cars without radar tracks, or
with stale or faulted radar data, use the other sources only. The front radar sees the side lane ahead of and beside the
front of the car only; behind it is the blind-spot monitor. A side-lane track the radar loses while it is near has moved
beside the car, between the radar and the blind-spot monitor: the side stays occupied until the blind-spot warning on that
side comes on or for the time it needs to fall behind (RADAR_LOST_*, 2026-11-29 IONIQ 9 drive 000007ab segment 18).

The side front gap (kova_sidegap_1205; janpoo 2026-12-05 13:35: the car slowed for the car ahead in the side lane but
started the lane change still close to it; 15:49 'A'): a start, automatic or by the nudge, also waits while a moving car
ahead in that lane (not standing still, not coming the other way) is nearer than max(RADAR_FRONT_GAP_MIN,
RADAR_FRONT_GAP_TIME x the own speed) now or RADAR_FRONT_GAP_HORIZON from now at its relative speed
(radar_front_gap_short), for RADAR_HOLD_FRAMES, and RADAR_CLEAR_TIME after it no longer is (radar_tracks_wait; 80 km/h:
22.2 m, 100 km/h: 27.8 m, 10 m below 36 km/h). Before, only the near or closing rule above (3 m, 3 s) held the start: at
80 km/h a car 8 m ahead at the same speed (0.36 s) let it start 1 s after the turn signal. The gap only keeps the start
waiting: the side is not occupied, so it shows no laneChangeBlocked alert, does not cancel a lane change in progress and
is not the blind-spot input of DesireHelper. Objects standing still or coming the other way, cars without radar tracks
and stale or faulted radar data are as before. The speed side, kovapilot/longitudinal/lane_change_speed.py, is as before:
while the start waits it slows for that car, to go in behind it (openpilot longitudinal only; stock cruise does not).

On cars that send the stock camera's surrounding-vehicle cells (carState.sideCells, Hyundai CAN-FD CCNC_0x162, flag
CANFD_SIDE_CELLS) the rear cell of the target side also blocks like a blind-spot warning (RearCellSource): a car in it
within REAR_CELL_NEAR_DIST at any speed, or closing in to REAR_CELL_CLOSE_DIST within REAR_CELL_HORIZON at the closing
speed from the cell distance, for REAR_CELL_HOLD_FRAMES, and stays occupied REAR_CELL_KEEP_TIME after that, also while
the cells stop being trusted (the stock HDA icon flickers 0/3 every few tenths of a second, 2026-11-29 drive 000007ab).
The cells are trusted only while the stock HDA is on (CCNC_0x161 HDA_ICON >= 1) and both frames are fresh (0.2 s): with
the stock HDA off the camera leaves them empty even with a car there (IONIQ 9 rlogs 2026-11-28; comma rlogs 000007aa~
000007af 2026-11-29: on roads the car navigation reports as LINK_CLASS 0 / 2 / 5 the HDA icon was off in 99.5% or more
of the frames and the rear cells empty in every frame, 33,249 side frames of them with the blind-spot warning on; on
LINK_CLASS 1 a warning frame had the cell filled in 99.6% left / 98.7% right). On other roads the camera turns its HDA on
only for the highway copy of the road class (steering.stock_hda_road_override, setting off on every recorded drive): its
cells then block like on a highway (a block is the safe side) but are not known to be complete there, so the lane change
speed does not raise for them (side_cells_on_stock_highway).
An empty cell never counts as a clear side, the front cells only keep a start waiting (below), and fast cars from behind
stay with the blind-spot monitor. Untrusted or missing cells change no decision (janpoo 2026-11-28 23:35, 11-29 01:07).

The side front cell (kova_frontcell_1209; janpoo 2026-12-09 14:01 'add whether a car is in that lane to the automatic lane
change block'): on cars that send the cells and whose radar is used, a start, automatic or by the nudge, also waits while
the trusted front cell of the target side (carState.sideCells leftFront / rightFront, CCNC_0x162 LEAD_LEFT / LEAD_RIGHT,
status 1) has a car nearer than the side front gap of the radar, max(RADAR_FRONT_GAP_MIN, RADAR_FRONT_GAP_TIME x the own
speed), now or RADAR_FRONT_GAP_HORIZON from now at the closing speed from the cell distance (front_cell_gap_short; the
closing speed as rear_cell_closing, REAR_CELL_RATE_FRAMES and REAR_CELL_JUMP), for REAR_CELL_HOLD_FRAMES, and
RADAR_CLEAR_TIME after it no longer has, also once the cells stop being trusted (FrontCellSource; 80 km/h: 22.2 m,
100 km/h: 27.8 m, 10 m below 36 km/h). The cell distance is used as the camera reports it: in 207 recorded segments
(2026-12-03 to 12-09, IONIQ 9) its difference to the nearest moving radar car of that lane at 0-40 m was 0.0 m (median),
0.4 m (median of the size) and 2.2 m (90th percentile of the size) over 72,775 frames. It only keeps the start waiting, as
the radar side front gap: the side is not occupied (no laneChangeBlocked alert, no cancel of a lane change in progress, not
the blind-spot input of DesireHelper), it reports as radar_tracks_wait so the screen and the cluster show the same state,
and the lane change speed does not slow for a car only the cell sees. An empty cell, a status other than 1, untrusted
cells, cars without the cells and cars whose radar is not used are as before.
KOVA: 순정 옆앞 칸(옆 차로 앞차)도 레이더 측전방 간격과 같은 기준으로 시작만 기다림 — 칸 믿을 때만, 경고·취소·감속 0.

The steering pause (KOVA kova_teslasoftovimpl_1211, janpoo 12/11 18:44:20, 글 1580882925530914840): on the Tesla Model Y HW4.5 a hard
steering override pauses openpilot steering instead of disengaging (carState.kovaSteerPause, opendbc car/tesla/carstate.py);
carControl.latActive stays true, so DesireHelper goes on through it, where before the disengage ended a lane change
(lateral_active false). On this car a lane change is the turn signal and the nudge only (no blind-spot monitor read: not
judged, no automatic start, nothing watched after the start) (until 2부c). (1) A pause from steering toward the lane change in progress
(laneChangeStarting) keeps it going: nothing to do, the model finishes it once openpilot steers again (or follows the new lane
if the car is over). (2) A pause from steering against it - the torque of the model frame the pause starts in is against the
lane change side - or the driver steering against it (steeringPressed that way) for more than PAUSE_OPPOSITE_STEER_TIME in a
row during the pause ends it as the old disengage did (DesireHelper off and stopped(): no return to the original lane on
this car, the model follows its lane), and that turn signal starts no new one until it goes off and on (prev_one_blinker,
as after a cancel). (3) While the pause lasts no lane change starts, by the nudge or automatically (steer_paused); after it
the nudge starts one again. The cluster availability (hud/lane_display.lane_change_available) follows (3). False on every
other car (the field is false there): nothing changes there.
KOVA: 테슬라 핸들 쉼 중 차선 변경 — ① 같은 쪽 힘으로 쉼 = 그대로 이어 감(코드 0) ② 반대쪽 힘으로 쉼 오름·쉼 중 반대쪽 steeringPressed
0.2초 넘게 = 예전 해제처럼 차선 변경 끝(되돌아가기 없음·그 깜빡이로 다시 안 함, 껐다 켜면 다시) ③ 쉼 동안 시작 차단(밀기·자동), 끝나면 허용 ·
다른 차 0.

The hold (KOVA kova_teslasoftovimpl_1211 4차, janpoo 12/11 20:09:26 'A', 글 1580904340313481348): after (2) openpilot does not
take the wheel back until the model ends that lane change too - it decides the end itself (DesireHelper gives the desire
only while laneChangeStarting) and could still steer into the side lane the driver gave up. end_with_steer_hold() is that end
with the hold (stopped() and steer_hold, one function for every such end); modeld publishes it (modelV2.meta.kovaSteerHold),
controlsd passes it in CarControl.kovaSteerHold with latActive, and the Tesla car controller steers as in the pause
(DAS_steeringControl NONE, carState.kovaSteerPause true: the alert's 3 s and (3) see it). latActive stays true, so that turn
signal still starts no new lane change. It ends on the first of: the model lane change probability below STEER_HOLD_END_PROB
once LANE_CHANGE_START_TIME has passed since the start (the model end DesireHelper uses), LANE_CHANGE_TIME_MAX since the
start, openpilot steering off (carControl.latActive false: disengaged, lateral paused, a fault). Then the pause rule takes the
wheel back as before (at once with the slow start when the driver has let go for 1.0 s already). Never on other cars.
KOVA 4차: ② 뒤 붙듦 — 모델 차선 변경 확률 < 0.02(시작 뒤 0.5초 지나서)·시작 뒤 10초·콤마 조향 끝 가운데 먼저 오는 때까지 다시 안 잡음,
그동안 쉼과 같은 조향 0·kovaSteerPause 참 · 다른 차 0.
'Automatic' on the Tesla (KOVA kova_teslasettingsimpl_1212 2부, janpoo 12/12 14:17:39 '승인할께 진행해', 글 1581178197377159190;
정할 것 2 A 12:28:02, 글 1581150613675442277; plan 글 1581152935012733114): the Model Y HW4.5 now reads its blind-spot frame 0x399
with carState.blindspotFresh (opendbc car/tesla/carstate.py), and in 'Automatic' (2) only (tesla_auto_lane_change_supported) its lane
changes are judged as on the cars above: the automatic start with the same rules (no start during the steering pause or the hold:
carState.kovaSteerPause, (3)), every start needing side_lane_clear (the blind spot clear and fresh, the model lane; this car has no radar
tracks and no side cells, those sources have no data), and before crossing a blind-spot warning, braking, steering the other way and the
other cancels steer back to the original lane (ReturnPath). Two Tesla values: steering the other way is TESLA_OPPOSITE_STEER_TORQUE Nm or
more against it in TESLA_OPPOSITE_STEER_FRAMES model frames in a row, not counted during the pause or the hold; and before crossing also
means the car centre has not come within TESLA_NEAR_LINE of the target-side line (tesla_near: this model relabels the lines over 3-7
frames, track_crossing alone comes late). 'On steering input' (1) and Off (0) are as before on this car (the stock blind-spot check of
DesireHelper at the nudge, nothing watched; 1 until 2부c), and so are the pause rules (1)-(3) and the hold.
KOVA 2부: 테슬라 HW4.5 — 사각지대 신호 살아 있음(blindspotFresh)으로 '자동'(2)에서만 현대 길 그대로(자동 시작·차단·선 넘기 전 취소+원래 차로로),
반대 핸들 = 1.0 Nm 이상 모델 장 6(쉼·붙듦 중 셈 0), '선 넘기 전' = track_crossing 전 ∧ 그쪽 선 0.5 m 넘게 남음 · '조향 개입 시'(2부c 까지)·'끔'·쉼 규칙 그대로.
The Tesla gate for the assist and every return as well (KOVA kova_teslasettingsimpl_1212 2부b, janpoo 12/12 16:12:31 '1.A 2.B',
글 1581207106931920937): once the car centre has come within TESLA_NEAR_LINE of the target-side line (tesla_near) the curve assist
ramps out as after crossing (assist_curvature), and a lane change DesireHelper drops (stopped(): steering paused or off, cruise off,
LANE_CHANGE_TIME_MAX, (2) of the pause rule) starts no return to the original lane: it just ends (no desire, the model keeps its lane).
The cancels used the gate already (abort_reason). Other cars: tesla_near is never set, nothing changes.
KOVA 2부b: 테슬라 — 0.5 m 문이 닫힌 뒤엔 커브 보탬도 0 으로 빠지고(넘은 뒤처럼) DesireHelper 가 떨어뜨려도(쉼 ②·해제·10초) 원래 차로로 안 돌아감.
'On steering input' on the Tesla as on the cars above (KOVA kova_teslasettingsimpl_1212 2부c, janpoo 12/12 17:07:04 'A 현대기아랑
같은 방법이면되', 글 1581220832192110684; the 12/11 tests 'A' 17:18:33, 글 1581223724072439919): on the Model Y HW4.5 lane changes are
judged in 'On steering input' (1) too (judged()), only the automatic start stays 'Automatic' (2) (enabled): the turn signal alone
starts none, the nudge starts one only with side_lane_clear (the blind spot clear for BLINDSPOT_CLEAR_TIME and fresh, the model lane;
no radar tracks and no side cells, those sources have no data), and the lane change it started is watched until it crosses as a nudge
on the cars above (abort_reason: steering the other way, a cancel press the other way, the blind spot on that side unless the driver
keeps steering into it, with the Tesla torque and the near-line gate above) and steers back to the original lane when cancelled;
braking, disengaging and a stale signal do not cancel it, and a drop (stopped()) starts no return. The assist (with the gate), the
new-lane settle, the waiting state and the lane change availability follow judged() as there. Off (0), the pause rules (1)-(3) and
the hold are as before; other cars: nothing changes.
KOVA 2부c: 테슬라 HW4.5 '조향 개입 시'(1)도 현대처럼 — 밀 때 그쪽 사각지대 3초·신호 살아 있음·모델 옆 차로를 봄(깜빡이만으론 안 감,
자동 시작은 '자동'만), 시작 뒤 선 넘기 전 반대 핸들(1.0 Nm 0.3초)·반대 취소 누름·그쪽 사각지대 → 취소+원래 차로로(브레이크·해제·신호
끊김 취소 0) · '끔'·쉼 규칙·붙듦·다른 차 그대로.
"""
from collections import deque
from dataclasses import dataclass

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.personality_weights import LANE_CHANGE_START_DELAY_S, personality_value
from openpilot.kovapilot.lateral.lane_centering import LANE_CHANGE_HOLD_S
from openpilot.kovapilot.longitudinal.stopped_scc_lead import is_scc_track, without_scc_points
from openpilot.kovapilot.navigation.nav_blinker import comma_lamp, nav_blinker_session_output, nav_edge, nav_lane
from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_START_TIME, LANE_CHANGE_TIME_MAX  # KOVA kova_teslasoftovimpl_1211 4차

LANE_CHANGE_MODE_KEY = "steering.lane_change_mode"
MODE_OFF, MODE_NUDGE, MODE_AUTO = 0, 1, 2
MODE_DEFAULT = MODE_NUDGE  # the catalog default, also when the store cannot be read
AutoState = log.KovaAutoLaneChange
LaneChangeDirection = log.LaneChangeDirection
LaneChangeState = log.LaneChangeState
DmDisableReason = log.DriverMonitoringState.DisableReason

AUTO_LANE_CHANGE_MIN_SPEED = 30 * CV.KPH_TO_MS  # one constant, to be tuned after car tests
# s the blind spot must have been clear. 1.0 s until 2026-11-29; 2.0 s as carrot (desire_helper update_obstacles
# bsd_hold_sec=2.0, carrot-wip befd9965) by the janpoo 2026-11-29 19:50 safety decision; 3.0 s by kova_bsmlcfix_1204 (janpoo
# 2026-12-04 20:48 3 A, kova_bsmlcstart_1205 janpoo 2026-12-05 07:02: drive 000007d5 segment 74, 19:24:00, the automatic lane
# change started 1.95 s after the warning went off, the car that had been in the blind spot 20 m behind in the rear cell,
# and its warning came back 1.5 s later)
# KOVA: 후측방 경고가 꺼진 뒤 3초(2초에서 늘림) 지나야 시작.
BLINDSPOT_CLEAR_TIME = 3.0
# without radar data (CarParams.radarUnavailable, or stale or faulted radar tracks) nothing sees a car that has just left
# the blind spot ahead of the mirror; the same as BLINDSPOT_CLEAR_TIME
BLINDSPOT_CLEAR_TIME_NO_RADAR = 3.0  # s
# The driver keeps steering towards the lane change side: steeringPressed with that torque sign within this time (bridges
# a short release of the steering-pressed flag while the driver holds the wheel)
DRIVER_PUSH_HOLD_TIME = 0.2  # s
SIDE_LANE_MIN_WIDTH = 2.5  # m from the current lane line to the next line and to the road edge
SIDE_LANE_HOLD = 0.2  # s
SIDE_LANE_LOOKAHEAD = 1.0  # s ahead
SIDE_EDGE_LOOKAHEAD = 2.0  # s ahead, road edge only
SETTING_POLL_FRAMES = int(1.0 / DT_MDL)

# Side-lane radar objects (radarTracks). Values from the 2026-11-28 IONIQ 9 drive 0000079f (front radar group 3): of the
# 14 lane changes the driver made, the tightest side-lane objects were 3.5 m ahead moving away at 2.6 m/s and 10 m ahead
# closing at 2.0 m/s; cars beside the front of the car (0-2 m) and slow traffic closing at 7-11 m/s were blocked.
RADAR_TO_CAMERA = 1.52  # m, the radar is ahead of the model frame origin (selfdrive/controls/radard.py)
RADAR_LANE_MIN = 0.5  # m: the object centre is at least this far past the current lane line towards that side
RADAR_LANE_EXTRA = 1.0  # m: and at most the current lane width plus this past the line
RADAR_LANE_WIDTH_MIN, RADAR_LANE_WIDTH_MAX = 2.5, 4.5  # m, clip of the current lane width used for the side lane
RADAR_NEAR_DIST = 3.0  # m from the front bumper to the object rear (0 = beside the car)
RADAR_HORIZON = 3.0  # s: blocks when nearer than RADAR_NEAR_DIST now or, at its relative speed, within this time
RADAR_HOLD_FRAMES = 3  # model frames (0.15 s) one track must keep blocking before it counts
RADAR_CLEAR_TIME = 1.0  # s the side must have been clear of radar objects before a start, as the blind spot
# A side-lane object standing still (speed over the ground |vEgo + vRel| below this) blocks only within RADAR_NEAR_DIST,
# not for closing in within RADAR_HORIZON: at 100 km/h that reaches 86 m ahead, guard rails, tunnel walls and parked cars
# included. 2026-11-28 IONIQ 9 drives (108 worker rlogs, side-lane tracks seen 10 frames or more): the track medians of
# |vEgo + vRel| reach 1.8 m/s on the impossible negative side (going backwards), so objects that stand still read up
# to about 2 m/s; these drives stay below 80 km/h.
RADAR_STATIONARY_SPEED = 2.0  # m/s
# kova_lcfix_1203 (janpoo 12/03 09:27, cancel B): an object coming the other way over the ground (vEgo + vRel below
# -RADAR_ONCOMING_SPEED) blocks only within RADAR_NEAR_DIST, like one standing still, not for closing in within
# RADAR_HORIZON. Drive 000007cf segment 28 (07:48:51, 50 km/h, 0.75 m before the line): track 1501 93 m ahead, 10 m left
# (radar yRel), vRel -31.8 m/s = -18 m/s over the ground, put in the target lane by the model lane 93 m ahead, cancelled
# the lane change; other tracks there at 20-200 m read -11 to -18 m/s over the ground (the other carriageway).
# The same margin as standing still (objects standing still read up to about 2 m/s).
# KOVA: 땅 기준 맞은편에서 오는 물체는 서 있는 물체처럼 3m 안일 때만 막음(다가옴으로 안 막음).
RADAR_ONCOMING_SPEED = RADAR_STATIONARY_SPEED  # m/s
# A side-lane track lost while near. 2026-11-29 IONIQ 9 drive 000007ab segment 18 (83 km/h): a car 3.5 m/s slower in the
# left lane came to dRel 0.0 m and the radar lost it at 1115.63 s; the car blind-spot warning came on only at 1116.57 s and
# the automatic lane change started at 1116.58 s, the radar side having been clear for 1.0 s. The lost track keeps the
# side occupied until the blind-spot warning on that side comes on (it takes over) or for the time it needs to fall
# RADAR_LOST_PASS_DIST behind at its last relative speed, at least RADAR_LOST_KEEP_MIN unless it stood still.
RADAR_LOST_NEAR_DIST = 10.0  # m dRel at which a lost track has moved beside the car, not away
RADAR_LOST_SEEN_FRAMES = RADAR_HOLD_FRAMES  # model frames in a row in the side lane before a loss counts (not one-frame ghosts)
RADAR_LOST_PASS_DIST = 15.0  # m: the car length, its length and a margin
RADAR_LOST_KEEP_MIN, RADAR_LOST_KEEP_MAX = 2.0, 8.0  # s
# kova_sidegap_1205 (janpoo 2026-12-05 13:35 'the side front car is close and it still changes lanes', 15:49 'A'): the side
# front gap. A moving car ahead in the side lane (not standing still, not coming the other way) nearer than
# max(RADAR_FRONT_GAP_MIN, RADAR_FRONT_GAP_TIME x vEgo) now, or RADAR_FRONT_GAP_HORIZON from now at its relative speed,
# for RADAR_HOLD_FRAMES keeps a start waiting until it has not been for RADAR_CLEAR_TIME (radar_front_gap_short). Not
# occupied: no laneChangeBlocked alert, no cancel of a lane change in progress (abort_reason reads occupied only). Before
# only RADAR_NEAR_DIST / RADAR_HORIZON (3 m, 3 s) held the start: at 80 km/h a car 8 m ahead at the same speed (0.36 s)
# or 15 m ahead 1 m/s slower (0.68 s) let it start 1 s after the turn signal. 50 km/h: 13.9 m, 80 km/h: 22.2 m,
# 100 km/h: 27.8 m, 10 m below 36 km/h; 80 km/h with a car 15 m ahead 3 m/s slower: 9 m 2 s from now, it waits.
# KOVA: 옆 차로 앞차(움직이는 차)와의 간격이 지금이나 2초 뒤 max(10 m, 1.0초 x 내 속도)보다 짧으면 시작 차단(기다림), 벗어나고 1초 뒤 허용.
# KOVA: 차 있음(occupied)이 아니라 경고·진행 중 취소는 그대로, 서 있는 물체·맞은편 차는 지금처럼 3 m 안일 때만.
RADAR_FRONT_GAP_TIME = 1.0  # s at the own speed
RADAR_FRONT_GAP_MIN = 10.0  # m from the front bumper to the car rear, as RADAR_NEAR_DIST
RADAR_FRONT_GAP_HORIZON = 2.0  # s

# Going back to the original lane
# Stock rear cells (RearCellSource). The rear cell has no speed and its distance ends at 25.0 m; the closing speed is the
# distance change over REAR_CELL_RATE_FRAMES with the cell detected in every frame (0.5 s, so 0.65 s with the hold).
# Thresholds from the IONIQ 9 replay of 108 segments (vault 2026-11-28-CORNER-RADAR-PLAN G): 3 m, 3 s, 0.15 s; the near
# distance raised to 10 m and the 1 s keep on 2026-11-29 (vault 2026-11-29-LANE-CHANGE-SAFETY).
REAR_CELL_HDA_MIN = 1  # CCNC_0x161 HDA_ICON: 0 = stock HDA off, the cells are not filled
NAV_LINK_CLASS_HIGHWAY = 1  # NAV_0x4A3 LINK_CLASS of a controlled-access road (opendbc stock_hda_road.py)
# 2026-11-29 drive 000007ab segment 18: the car beside was in the left rear cell at 0.0-4.1 m, falling back at 2.5 m/s,
# when the automatic lane change started; 3 m did not block it. A car this near in the rear cell blocks whatever its speed
# (carrot blocks a rear corner object nearer than 7 m the same way; 10 m is 0.45 s at 80 km/h).
REAR_CELL_NEAR_DIST = 10.0  # m as the stock camera reports it
REAR_CELL_CLOSE_DIST = 3.0  # m a closing car must not reach within REAR_CELL_HORIZON
REAR_CELL_KEEP_TIME = 1.0  # s the side stays occupied after the rear cell stops blocking or stops being trusted
REAR_CELL_HORIZON = 3.0  # s
REAR_CELL_HOLD_FRAMES = 3  # model frames (0.15 s)
REAR_CELL_RATE_FRAMES = 10  # model frames (0.5 s)
# kova_lcfix_1203 (janpoo 12/03 09:27, cancel B): a rear cell distance that jumps by more than this from one model frame to
# the next (40 m/s, faster than any car closes in) is a new reading, not motion: the closing speed starts over from it
# and needs REAR_CELL_RATE_FRAMES readings in a row again (the near distance still blocks at once). Drive 000007cf segment
# 49 (08:09:40, 0.10 m before the line): the left rear cell read 25.0 m (its end) for 1 s, then 20.1 m and 20.1-21.2 m
# after it (falling back); the 25.0 -> 20.1 m step read as closing at 9.8 m/s and cancelled the lane change.
# KOVA: 뒤 칸 거리가 한 장에 2m 넘게 바뀌면 새 값으로 보고 가까워지는 속도를 다시 셈(10장 잇따라 맞아야 받음).
REAR_CELL_JUMP = 2.0  # m per model frame
# kova_bsmlcfix_1204 (janpoo 2026-12-04 20:48 3 A; kova_bsmlcstart_1205): a car in the trusted rear cell nearer than this
# keeps a start waiting (rear_cells_wait) whether it closes in or not, for REAR_CELL_HOLD_FRAMES and REAR_CELL_KEEP_TIME
# after, as the block above; it does not cancel a lane change in progress. The cell distance ends at 25.0 m: 25.0 is a car
# that far or farther (received qlogs 000007d5 70-84: 57% of the left rear cell readings with a car were 25.0, and the
# blind-spot warning came on with the cell at 25.0 for closing cars), so it does not keep the start waiting.
# KOVA: 믿을 수 있는 뒤칸에 25m 안 차가 보이면 가까워지지 않아도 시작을 기다림(진행 중 취소는 안 함).
# kova_lcfix_1206 (janpoo 2026-12-06 lcclear 'the side lane was clear and it did not change lanes'; decision 1 with no answer
# -> A of the plan 3/3 11:39): 24.9 m (raw 249) is an end value as well. In the received rlogs 25.0 m (raw 250) is the
# largest reading and 24.9 m stays fixed up to 28.5 s (07db right rear; no other reading over 2.94 s), while a car closing
# in passes 24.9 m in 0.1 s (median, 0.3 s at most, 97 times): kova_lcclear2_1206 RESULT2 1 [measured]. So 24.8 m (raw 248)
# and nearer keep the start waiting as before, 24.9 and 25.0 m do not (a closing car is held 0.3 s later at most).
# KOVA: 뒤칸 24.9 m(원값 249)도 끝값으로 봄 — 24.8 m 이하만 기다림(janpoo 정할 것 1 답 없음 → A, 근거 lcclear2 RESULT2 1절).
REAR_CELL_FAR_DIST = 24.85  # m: 24.9 and 25.0 m are far, 24.8 m waits
CROSSED_JUMP = 1.5  # m: the current-lane centre jumps by about a lane width when the model relabels the lines
CROSSED_OFFSET = 0.5  # m past the line towards the target lane
# m the car centre is past the line it crosses (the target-side line of the original lane) before the model relabels:
# more than half of the car is over (janpoo 2026-11-30 21:13), with a margin for the model line noise (drive 000007ba
# segment 25: the line read -0.01 m for one frame at 1540.25 s and +0.05 to +0.16 m around it before the cancel)
CROSSED_PAST = 0.3
# kova_lcfix_1203 (janpoo 12/03 09:27, cancel B): steering the other way cancels a lane change in progress only with the
# driver torque OPPOSITE_STEER_TORQUE or more against it (steeringPressed alone: 250 on CAN-FD) for OPPOSITE_STEER_TIME in
# a row. Drive 000007cf segment 59 (08:19:39, 0.25-0.37 m before the line): while the wheel turned back right at
# 48-56 deg/s at the end of the left lane change, the torque read -135 to -373 and steeringPressed came on at 3551.16 s;
# the next model frame (3551.22 s) cancelled the lane change. Before a lane change starts any opposite steeringPressed still
# keeps the automatic start from coming (cancelled, as before). The driver steering against the lane change has the
# wheel anyway: the angle carcontroller lowers its torque ceiling with the driver torque (kova_handover_1201).
# KOVA: 차선 변경 중 반대 토크는 300 이상이 0.5초 이어져야 취소(시작 전 막음은 그대로).
OPPOSITE_STEER_TORQUE = 300
OPPOSITE_STEER_TIME = 0.5  # s
# KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20): during the steering pause (module docstring) steeringPressed against the lane
# change in progress for more than this many seconds in a row (model frames: from the 5th, 0.2 s after the first) ends it.
# KOVA: 쉼 중 반대쪽 steeringPressed 가 이만큼 넘게 이어지면 차선 변경 끝(모델 장 5번째부터)
PAUSE_OPPOSITE_STEER_TIME = 0.2  # s
STEER_HOLD_END_PROB = 0.02  # KOVA kova_teslasoftovimpl_1211 4차: the model end of DesireHelper (lane_change_prob below it)
# KOVA kova_teslasettingsimpl_1212 2부 (module docstring): the Tesla steering the other way, torque in Nm (OPPOSITE_STEER_TORQUE is the
# Hyundai scale and never reached there): 0 of 6 lane changes in the 12/10 logs held it before crossing (kova_teslalcimpl_1211 RESULT1 2,
# also 0.7 Nm 0.2 s); and the near-line gate of the cancels (RESULT1 3: before the line relabelling in the 4 lane changes that crossed)
# KOVA 2부: 테슬라 반대 핸들 1.0 Nm 이상 모델 장 6(0.3 s, 12/10 기록 잘못 걸림 0/6) · 취소는 차 가운데가 그쪽 선 0.5 m 안에 들기 전까지만
TESLA_OPPOSITE_STEER_TORQUE = 1.0  # Nm
TESLA_OPPOSITE_STEER_FRAMES = 6  # model frames in a row (0.3 s)
TESLA_NEAR_LINE = 0.5  # m from the car centre to the target-side line of the current lane

# kova_lcfix_1206 steering.lane_change_one_touch_hold (module docstring; janpoo 2026-12-06 lcclear, plan 3/3 11:39, decisions
# 3 B and 4 A with no answer, kova_lcclear2_1206 RESULT2 8-3 A: on at once after the one-touch). Received rlogs (RESULT2 6
# [measured]): the stalk (0x3C1) of a one-touch is back after 0.11-0.27 s (27 times), a held one after 3.45-47.7 s (18
# times); the stock one-touch flashes 7 times, 5.2 s from the first flash (carState 5.64-5.70 s).
# KOVA: 원터치(레버가 0.5초 안에 돌아옴)로 자동 차선 변경을 기다리면 우리 방향지시등으로 이어 켜 기다림을 이어 감(최대 20초, 기본 끔).
ONE_TOUCH_HOLD_KEY = "steering.lane_change_one_touch_hold"
# KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ①A '추천대로'): labs '원터치 다시 누르면 끄기' (decision 1 of
# kova_blinkcancel_1209, off by default; only with the one-touch hold on). KOVA kova_adrvhold2_1209: ① 실험실 스위치(기본 끔).
ONE_TOUCH_TAP_OFF_KEY = "steering.lane_change_one_touch_tap_off"
ONE_TOUCH_STALK_S = 0.5  # s: the driver's stalk back within this is a one-touch
ONE_TOUCH_STALK_FRAMES = round(ONE_TOUCH_STALK_S / DT_MDL)
ONE_TOUCH_HOLD_MAX_S = 20.0  # s from the one-touch press (decision 3 B)
ONE_TOUCH_HOLD_MAX_FRAMES = round(ONE_TOUCH_HOLD_MAX_S / DT_MDL)

# KOVA kova_blinkcancel_1209 (janpoo 12/09 19:52 취소 로직, 23:24 ①A·②A·③A): the block after a cancel press (module
# docstring) ends once both lamps have been off this long, or this long after the last cancel press. Received rlogs
# (kova_retap2_1209): the stock flashes the car lights from a press last about 5.2 s (carState 5.64-5.70 s).
# KOVA: 취소 누름 차단은 양쪽 램프 1초 꺼짐 또는 마지막 누름부터 7초에 끝남(차가 켜는 순정 7번 약 5.2초).
TAP_BLOCK_LAMPS_OFF_S = 1.0
TAP_BLOCK_MAX_S = 7.0
TAP_BLOCK_LAMPS_OFF_FRAMES = round(TAP_BLOCK_LAMPS_OFF_S / DT_MDL)
TAP_BLOCK_MAX_FRAMES = round(TAP_BLOCK_MAX_S / DT_MDL)

# kova_lcfix_1203 (janpoo 12/03 09:27, curve A): before the car crosses, in a curve, a curvature toward the centre of the
# target lane is added to the model's, only where the model steers less that way than pure pursuit to the target lane
# centre ASSIST_LOOKAHEAD_S ahead would (never against the model, never more than ASSIST_LAT_ACCEL_MAX, changing at most
# ASSIST_RATE_DEG_S of steering wheel angle). The controls' own curvature and rate limits still apply after it. Drive
# 000007cf segment 26 (07:47:11, 53 km/h, right lane change in a 153-226 m right curve): the command followed the curve
# (model 4.36-5.05e-3, limited 4.44-5.15e-3, actual 4.42-5.01e-3, no saturation) and moved the car 0.43 m toward the line
# in 3 s; the lane changes in the 374-650 m curves of that drive crossed in 2.4-3.1 s and the straight ones in 3.1-4.6 s,
# so roads straighter than ASSIST_ROAD_RADIUS get nothing. A side source that blocks or the driver steering the other way
# takes it out (ramped), and a cancel steers back as before (ReturnPath overwrites).
# KOVA: 커브(반지름 400m 아래)에서 선 넘기 전에만 목표 차로 가운데 쪽으로 모자라는 만큼(최대 0.5 m/s^2) 더함.
ASSIST_ROAD_RADIUS = 400.0  # m
ASSIST_LOOKAHEAD_S = 4.0  # s
ASSIST_LOOKAHEAD_MIN, ASSIST_LOOKAHEAD_MAX = 20.0, 100.0  # m
ASSIST_LAT_ACCEL_MAX = 0.5  # m/s^2 added at most
ASSIST_RATE_DEG_S = 5.0  # steering wheel deg/s the added curvature changes at most (in and out)


@dataclass(frozen=True)
class ReturnProfile:
  """One row of the return to the original lane: about time_s to the lane centre, the steering wheel angle changing at most
  rate_deg_s, pure pursuit lookahead_s ahead, lateral acceleration at most lat_accel."""
  time_s: float
  rate_deg_s: float
  lookahead_s: float
  lat_accel: float


# janpoo 2026-11-30 21:13 2A: about 2 s, 10 degrees per second; 21:19 'B only when the car behind is far too fast' (urgent:
# 1 s, the angle rate raised as much). lookahead_s ~ time_s / 2.5: pure pursuit to the lane centre settles (5%) in about
# 3 x lookahead_s; the angle rate limit makes large offsets at low speed slower than time_s (tests: return times).
# lat_accel: normal as before (2.0, below the controls' own limit), urgent up to the ISO 11270 3.0 m/s^2 the controls use.
RETURN_PROFILES = {
  "normal": ReturnProfile(time_s=2.0, rate_deg_s=10.0, lookahead_s=0.8, lat_accel=2.0),
  "urgent": ReturnProfile(time_s=1.0, rate_deg_s=20.0, lookahead_s=0.4, lat_accel=3.0),
}
RETURN_MAX_LAT_ACCEL = RETURN_PROFILES["normal"].lat_accel  # m/s^2
RETURN_URGENT_CLOSING = 30 * CV.KPH_TO_MS  # m/s faster than the car (janpoo 21:19 A)
RETURN_URGENT_TIME = 3.0  # s to reach the car at its closing speed (janpoo 21:19 A)
RETURN_LOOKAHEAD_MIN, RETURN_LOOKAHEAD_MAX = 5.0, 40.0  # m
RETURN_TRACK_GATE = 0.5  # m: a model lane centre this near the dead-reckoned original lane centre is that lane
RETURN_LANE_FIT_X = 30.0  # m of lane centre fitted for its heading and curvature
RETURN_PLAN_RATE_SHARE = 0.9  # of the angle rate for the plan, the rest for the tracking feedback
RETURN_PLAN_STEP = 0.1  # s
RETURN_FEEDBACK_KP, RETURN_FEEDBACK_KD = 1.0, 2.0  # 1/s^2, 1/s: critically damped at 1 rad/s around the plan
# steering wheel degrees to curvature without a vehicle model (tests, CarParams without the vehicle values)
STEER_RATIO_DEFAULT, WHEELBASE_DEFAULT = 14.0, 3.0
RETURN_DONE_OFFSET = 0.3  # m from the lane centre
RETURN_DONE_TIME = 1.0  # s
RETURN_DONE_PROB = 0.02  # model lane change probability, as DesireHelper
RETURN_TIME_MAX = 10.0  # s

# kova_lcsettle_1204 (janpoo 2026-12-04 10:15 B): the new-lane settle after crossing (module docstring). Lane changes that
# settled (kova_mergelc2_1204, 61 lane changes 12/02-12/04): 35 of 38 without hands had the model path 4 s ahead more than
# 0.43 m inside the far line, 33 of 38 went less than 0.5 m past the new lane centre, all started 1.05 m or more from the line.
# KOVA: 선 넘은 뒤 (가) 모델 4초 앞 길이 먼 선 밖 (나) 가운데 0.5m 넘게 지나 계속 감 (다) 선 0.4m 안에서 늦게 시작 -> 새 차로 가운데로.
SETTLE_PATH_T = 4.0  # s: (a) the model path this far ahead past the far line of the new lane
# (a) counts from this long after the model has relabelled the lines (the new lane its current lane, the far line its line
# on the change side): kova_mergelc2_1204 measured the 4 s path from 0.5 s after the relabel; the first replay of the 61
# lane changes saw (a) right at the crossing in settled ones (the outer line before the relabel, 60-90 m ahead)
SETTLE_PATH_WAIT_S = 0.5
SETTLE_PAST_CENTRE = 0.5  # m: (b) the car this far past the new lane centre and still moving toward the next lane
SETTLE_LATE_LINE = 0.4  # m: (c) the car centre this near the line when the lane change started: from the crossing, urgent
SETTLE_URGENT_MARGIN = 0.5  # m: the normal plan coming this near the far line of the new lane takes the urgent row
SETTLE_WINDOW_S = LANE_CHANGE_HOLD_S  # s after the lane change ends that it may still start (lane_centering waits as long)
# the driver steering toward the next lane (kova_mergelc2_1204: in 28 lane changes without hands the largest opposite torque
# had a median of 114 and was 412 at most as a tremor changing sign every 50 ms, which never holds one side)
SETTLE_HAND_TORQUE = 100.0  # |carState.steeringTorque| that way
SETTLE_HAND_TIME = 0.3  # s in a row, more than
SETTLE_HAND_CARRY_TIME = 0.5  # s a push from before the crossing must go on past it, more than
# the new lane must be seen: both of its lines at laneLineProbs SETTLE_LINE_PROB or more for a start, and matched to a model
# lane (ReturnPath, RETURN_TRACK_GATE) at least every SETTLE_LOST_S: otherwise it is lost and the settle ends (drive 000007d1
# 19:56:42: lines at 0.01-0.05 gave a crossing that was not one, then the dead-reckoned lane met the original lane after 2.4 s)
SETTLE_LINE_PROB = 0.5
SETTLE_LOST_S = 0.5  # s
# kova_lc2lanefix_1207 (janpoo 2026-12-07 07:17:15 A): a lane change whose new lane was seen as it crossed (both lines of the
# followed pair at SETTLE_LINE_PROB or more in a frame within SETTLE_PATH_WAIT_S of the crossing) may start with both lines at
# SETTLE_DIM_LINE_PROB or more after that; before it starts, the car within SETTLE_FAR_LINE_MARGIN of the far line ends the
# watch (drive 000007e6 06:18:22, kova_lc2lane_1207: lines at 0.01-0.36 from 0.95 s after the first crossing kept it off until
# the second crossing, where it started 0.00 m from the far line)
# KOVA: 넘을 때 새 차로 두 선이 0.5 넘게 보였던 변경은 그 뒤 0.3 넘게만 보여도 잡기를 켬, 켜기 전 먼 선 0.3 m 안이면 안 켬(000007e6 06:18:22 합류).
SETTLE_DIM_LINE_PROB = 0.3
SETTLE_FAR_LINE_MARGIN = 0.3  # m
SETTLE_WINDOW_FRAMES = int(round(SETTLE_WINDOW_S / DT_MDL))
SETTLE_PATH_WAIT_FRAMES = int(round(SETTLE_PATH_WAIT_S / DT_MDL))
SETTLE_HAND_FRAMES = int(round(SETTLE_HAND_TIME / DT_MDL))
SETTLE_HAND_CARRY_FRAMES = int(round(SETTLE_HAND_CARRY_TIME / DT_MDL))
SETTLE_LOST_FRAMES = int(round(SETTLE_LOST_S / DT_MDL))
# handing back to the model (centred, RETURN_TIME_MAX or the new lane lost): the curvature sent goes over to the model's at the
# row's steering wheel angle rate, for this long at most (it does not jump from the settle curvature to the model's; the
# replay of 000007d1 20:01:11 needed more than 1 s)
SETTLE_JOIN_S = 2.0
SETTLE_JOIN_FRAMES = int(round(SETTLE_JOIN_S / DT_MDL))


def auto_lane_change_supported(CP) -> bool:
  """Vehicles whose blind-spot monitor is read by the car port (Hyundai, Kia, Genesis with HAS_BSM)."""
  if CP.brand != "hyundai" or CP.passive or CP.dashcamOnly or CP.notCar:
    return False
  from opendbc.car.hyundai.values import HyundaiFlags
  return bool(CP.flags & HyundaiFlags.HAS_BSM)


def tesla_auto_lane_change_supported(CP) -> bool:
  """KOVA kova_teslasettingsimpl_1212 2부: the Tesla Model Y HW4.5 (the Gen2 layout with its panda param, as always-on lateral), whose
  blind-spot frame opendbc reads with carState.blindspotFresh: its lane changes are judged in 'Automatic' (2) only (module docstring)
  (until 2부c; 2부c, janpoo 12/12 17:07:04 'A', 글 1581220832192110684: in 'On steering input' (1) and 'Automatic' (2)).
  KOVA 2부: 테슬라 HW4.5 — '자동'에서만 현대 BSM 길(2부c 까지). KOVA 2부c: '조향 개입 시'·'자동' 모두."""
  if CP.brand != "tesla" or CP.passive or CP.dashcamOnly or CP.notCar:
    return False
  from openpilot.kovapilot.vehicle.always_lateral import tesla_always_on_lateral
  return tesla_always_on_lateral(CP)


def read_lane_change_mode(params) -> int:
  """Display and runtime reader: never raises, a missing or broken store means MODE_DEFAULT."""
  try:
    # KOVA kova_setlite_1207 (janpoo 12/07 07:05:21 'C'): one cache per Params (kova_params_cache.kova_values), same values
    # KOVA: Params 하나에 캐시 하나(설정 목록은 한 번, 저장 값은 바뀔 때만 풂), 값은 앞과 같음
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[LANE_CHANGE_MODE_KEY]
    return value if type(value) is int and value in (MODE_OFF, MODE_NUDGE, MODE_AUTO) else MODE_DEFAULT
  except Exception:
    return MODE_DEFAULT


def read_one_touch_hold(params) -> int:
  """kova_lcfix_1206: the saved steering.lane_change_one_touch_hold (0 off, 1 on). Never raises: a missing or broken store
  means 0."""
  try:
    from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
    value = KovaParamsStore(ParamsKovaParamsBackend(params)).values()[ONE_TOUCH_HOLD_KEY]
    return value if type(value) is int and value in (0, 1) else 0
  except Exception:
    return 0


def read_one_touch_tap_off(params) -> int:
  """KOVA kova_adrvhold2_1209: the saved steering.lane_change_one_touch_tap_off (0 off, 1 on). Never raises: 0 then."""
  try:
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[ONE_TOUCH_TAP_OFF_KEY]
    return value if type(value) is int and value in (0, 1) else 0
  except Exception:
    return 0


def running_one_touch_tap_off(params, CP) -> bool:
  """KOVA kova_adrvhold2_1209: the switch runs on this car by the one judgement of the definition (the labs switch, the one-touch
  hold 1, the blind-spot monitor and turn signal output), as KovaLink shows it. Never raises: off then."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import car_effective
    return car_effective(bundled_setting(ONE_TOUCH_TAP_OFF_KEY), kova_values(params), CP, params) == 1
  except Exception:
    return False


def running_one_touch_hold(params, CP) -> bool:
  """kova_lcfix_1206: the hold runs on this car: the saved value while its conditions hold, by the one judgement of the
  definition (config/setting_conditions.py: the blind-spot monitor, the lane change 'Automatic' (2), turn signal output, and
  the value 1 only with the automatic turn signal 2), as KovaLink shows it. Never raises: off then."""
  try:
    # KOVA kova_setlite_1207 (janpoo 12/07 07:05:21 'C'): one cache per Params (kova_params_cache.kova_values), same values
    # KOVA: Params 하나에 캐시 하나(설정 목록은 한 번, 저장 값은 바뀔 때만 풂), 값은 앞과 같음
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import car_effective
    values = kova_values(params)
    return car_effective(bundled_setting(ONE_TOUCH_HOLD_KEY), values, CP, params) == 1
  except Exception:
    return False


def _in_drive(CS) -> bool:
  """carState.gearShifter is Drive (True without the field: tests)."""
  gear = getattr(CS, "gearShifter", None)
  return gear is None or str(gear) == "drive"


def current_personality(sm):
  """selfdriveState.personality once selfdrived has published it; None (standard) before that or without it."""
  seen = getattr(sm, "seen", None)
  try:
    if seen is not None and not seen["selfdriveState"]:
      return None
    return sm["selfdriveState"].personality
  except KeyError:
    return None


def _side(direction) -> int:
  return 0 if direction == LaneChangeDirection.left else 1


@dataclass(frozen=True)
class SideReport:
  """What one side-lane source says about one side. available False: the source has no current data (ignored,
  except that the blind-spot monitor is required). occupied True: it blocks a lane change to that side."""
  source: str
  available: bool
  occupied: bool = False
  ready: bool = True  # available and clear long enough to start


class BlindSpotSource:
  name = "blindspot"

  def __init__(self, supported: bool):
    self.supported = supported
    self.clear_frames = [0, 0]
    self.clear_time = BLINDSPOT_CLEAR_TIME  # AutoLaneChange sets it from the radar (blindspot_clear_time)

  def update(self, CS) -> None:
    fresh = self.supported and CS.blindspotFresh
    for i, occupied in enumerate((CS.leftBlindspot, CS.rightBlindspot)):
      self.clear_frames[i] = self.clear_frames[i] + 1 if fresh and not occupied else 0

  def report(self, CS, side: int) -> SideReport:
    if not (self.supported and CS.blindspotFresh):
      return SideReport(self.name, False)
    occupied = (CS.leftBlindspot, CS.rightBlindspot)[side]
    return SideReport(self.name, True, occupied, not occupied and self.clear_frames[side] * DT_MDL >= self.clear_time)


def blindspot_clear_time(radar_available: bool) -> float:
  """How long the blind spot must have been clear: BLINDSPOT_CLEAR_TIME with radar data, BLINDSPOT_CLEAR_TIME_NO_RADAR
  without (no radar tracks, or stale or faulted). Runs at the same time as the start delay after the turn signal."""
  return BLINDSPOT_CLEAR_TIME if radar_available else BLINDSPOT_CLEAR_TIME_NO_RADAR


def side_lane_width(model, side: int, v_ego: float) -> tuple[float, float, float]:
  """(lane width, road edge distance, road edge distance farther ahead) in m on that side from the current lane line:
  the lane width is the distance to the next lane line or the road edge, whichever is nearer, SIDE_LANE_LOOKAHEAD
  ahead; the far edge distance is SIDE_EDGE_LOOKAHEAD ahead (carrot lane_math.calculate_lane_width). modelV2
  lateral positions grow to the right."""
  lines, edges = model.laneLines, model.roadEdges
  if len(lines) < 4 or len(edges) < 2:
    return 0.0, 0.0, 0.0
  inner, outer, edge = (lines[1], lines[0], edges[0]) if side == 0 else (lines[2], lines[3], edges[1])
  if len(inner.x) == 0 or len(outer.x) == 0 or len(edge.x) == 0:
    return 0.0, 0.0, 0.0
  x = max(v_ego * SIDE_LANE_LOOKAHEAD, 5.0)
  # KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31): each line as float arrays once (np.interp made the same arrays from
  # the capnp lists at every call) and both distances in one np.interp (the same per element), the same values.
  # KOVA: 선 목록을 한 번만 배열로, 두 거리를 한 번에(값 그대로).
  x_far = max(v_ego * SIDE_EDGE_LOOKAHEAD, 10.0)
  y_inner, y_inner_far = np.interp([x, x_far], np.asarray(inner.x, dtype=float), np.asarray(inner.y, dtype=float)).tolist()
  y_edge, y_edge_far = np.interp([x, x_far], np.asarray(edge.x, dtype=float), np.asarray(edge.y, dtype=float)).tolist()
  to_edge = abs(y_inner - y_edge)
  width = min(abs(y_inner - float(np.interp(x, outer.x, outer.y))), to_edge)
  to_edge_far = abs(y_inner_far - y_edge_far)
  return width, to_edge, to_edge_far


def side_lane_seen(model, side: int, v_ego: float) -> bool:
  """A lane wide enough to the next line and the edge, or a road edge far enough now and farther ahead (carrot
  side_state lane_available / edge_available). The outer line probability is not used: on the 2026-11-27 IONIQ 9
  drive it was 0.02-0.28 at 6 of 7 turn signals the driver used for lane changes."""
  width, to_edge, to_edge_far = side_lane_width(model, side, v_ego)
  return width > SIDE_LANE_MIN_WIDTH or (to_edge > SIDE_LANE_MIN_WIDTH and to_edge_far > SIDE_LANE_MIN_WIDTH)


class ModelLaneSource:
  name = "model_lane"

  def __init__(self):
    self.seen_frames = [0, 0]

  def update(self, model, v_ego: float) -> None:
    for side in (0, 1):
      self.seen_frames[side] = self.seen_frames[side] + 1 if side_lane_seen(model, side, v_ego) else 0

  def report(self, CS, side: int) -> SideReport:
    seen = self.seen_frames[side] * DT_MDL >= SIDE_LANE_HOLD
    return SideReport(self.name, True, False, seen)


def radar_points(sm):
  """radarTracks points when they are current and the radar reports no error; None otherwise."""
  try:
    tracks = sm["radarTracks"]
  except KeyError:
    return None
  alive = getattr(sm, "alive", None)
  if alive is not None and not alive.get("radarTracks", False):
    return None
  errors = tracks.errors
  if errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary:
    return None
  # kova_stopaeb2_1206: without the stock camera SCC point (straight ahead at yRel 0, radard's standing lead only)
  return without_scc_points(tracks.points)


def side_radar_objects(points, model, side: int) -> list[tuple[int, float, float, float]]:
  """(trackId, dRel, vRel, lateral) of the points in the lane on that side of the current lane at their distance;
  lateral is m past the current lane line towards that side. Radar yRel grows to the left, modelV2 y to the right."""
  lines = model.laneLines
  if len(lines) < 4 or len(lines[1].x) == 0 or len(lines[2].x) == 0:
    return []
  towards = -1.0 if side == 0 else 1.0
  # KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31): both lines at all points' distances in one np.interp each (np.interp
  # made the line arrays from the capnp lists for each point; per element it is the same), and the width clip in plain
  # floats: the same values (also NaN, inf). KOVA: 점마다 하던 선 보간·배열 바꾸기를 한 번에(값 그대로).
  side_points = [point for point in points if not is_scc_track(point.trackId)]  # kova_stopaeb2_1206: not the SCC point
  if not side_points:
    return []
  xs = np.array([point.dRel + RADAR_TO_CAMERA for point in side_points], dtype=float)
  lefts = np.interp(xs, np.asarray(lines[1].x, dtype=float), np.asarray(lines[1].y, dtype=float)).tolist()
  rights = np.interp(xs, np.asarray(lines[2].x, dtype=float), np.asarray(lines[2].y, dtype=float)).tolist()
  objects = []
  for point, left, right in zip(side_points, lefts, rights, strict=True):
    width = float(min(max(abs(right - left), RADAR_LANE_WIDTH_MIN), RADAR_LANE_WIDTH_MAX))
    lateral = towards * (-point.yRel - (left if side == 0 else right))
    if RADAR_LANE_MIN <= lateral <= width + RADAR_LANE_EXTRA:
      objects.append((point.trackId, point.dRel, point.vRel, lateral))
  return objects


def radar_object_stationary(v_rel: float, v_ego: float) -> bool:
  """The object speed over the ground (vEgo + vRel) is below RADAR_STATIONARY_SPEED."""
  return abs(v_ego + v_rel) < RADAR_STATIONARY_SPEED


def radar_object_oncoming(v_rel: float, v_ego: float) -> bool:
  """The object comes the other way over the ground (vEgo + vRel below -RADAR_ONCOMING_SPEED)."""
  return v_ego + v_rel < -RADAR_ONCOMING_SPEED


def radar_object_blocks(d_rel: float, v_rel: float, v_ego: float | None = None) -> bool:
  """Nearer than RADAR_NEAR_DIST now, or, unless it stands still (radar_object_stationary) or comes the other way
  (radar_object_oncoming), at this relative speed within RADAR_HORIZON (time to RADAR_NEAR_DIST). Without v_ego every
  object counts as moving the same way."""
  if d_rel < RADAR_NEAR_DIST:
    return True
  if v_ego is not None and (radar_object_stationary(v_rel, v_ego) or radar_object_oncoming(v_rel, v_ego)):
    return False
  return v_rel < 0.0 and d_rel + v_rel * RADAR_HORIZON < RADAR_NEAR_DIST


def radar_front_gap_short(d_rel: float, v_rel: float, v_ego: float | None) -> bool:
  """kova_sidegap_1205: a moving side-lane car ahead too near to start towards it: min(d_rel, d_rel + v_rel x
  RADAR_FRONT_GAP_HORIZON) below max(RADAR_FRONT_GAP_MIN, RADAR_FRONT_GAP_TIME x v_ego), d_rel from the front bumper to its
  rear. Never without v_ego, nor for an object standing still (radar_object_stationary) or coming the other way
  (radar_object_oncoming): those keep radar_object_blocks only."""
  if v_ego is None or radar_object_stationary(v_rel, v_ego) or radar_object_oncoming(v_rel, v_ego):
    return False
  return min(d_rel, d_rel + v_rel * RADAR_FRONT_GAP_HORIZON) < max(RADAR_FRONT_GAP_MIN, RADAR_FRONT_GAP_TIME * v_ego)


def _v_ego(sm) -> float | None:
  try:
    return float(sm["carState"].vEgo)
  except (KeyError, AttributeError, TypeError, ValueError):
    return None


def _blindspot_on(sm) -> tuple[bool, bool]:
  """(left, right) car blind-spot warnings in a fresh frame; (False, False) without them."""
  try:
    CS = sm["carState"]
    fresh = bool(getattr(CS, "blindspotFresh", False))
    return bool(CS.leftBlindspot) and fresh, bool(CS.rightBlindspot) and fresh
  except (KeyError, AttributeError, TypeError, ValueError):
    return False, False


def radar_lost_keep(v_rel: float, v_ego: float | None) -> float:
  """s a side-lane track lost near keeps the side occupied: the time to fall RADAR_LOST_PASS_DIST behind at v_rel, within
  RADAR_LOST_KEEP_MIN (not for objects standing still) and RADAR_LOST_KEEP_MAX; RADAR_LOST_KEEP_MIN for a track that was
  moving ahead (v_rel > 0: it does not fall back beside the car, the radar dropped it)."""
  if v_rel > 0.0:
    return RADAR_LOST_KEEP_MIN
  keep = RADAR_LOST_PASS_DIST / max(-v_rel, RADAR_LOST_PASS_DIST / RADAR_LOST_KEEP_MAX)
  if v_ego is None or not radar_object_stationary(v_rel, v_ego):
    keep = max(keep, RADAR_LOST_KEEP_MIN)
  return min(keep, RADAR_LOST_KEEP_MAX)


class RadarTrackSource:
  """Side-lane objects from the car radar (radarTracks) on cars whose radar is used. A side is occupied while one track
  in that lane has been near or closing (radar_object_blocks; near only when it stands still) for RADAR_HOLD_FRAMES;
  ready once it has been clear for RADAR_CLEAR_TIME and (kova_sidegap_1205) no track there has had a short side front gap
  (radar_front_gap_short) for RADAR_HOLD_FRAMES within RADAR_CLEAR_TIME: that gap keeps the side not ready (a start
  waits) but not occupied (no alert, no cancel). Without radar, or with stale or faulted radar data, it has no data and
  changes no decision."""
  name = "radar_tracks"

  def __init__(self, has_radar: bool = False):
    self.has_radar = has_radar
    self.available = False
    self.hold: list[dict[int, int]] = [{}, {}]  # trackId -> model frames it has blocked in a row
    self.seen: list[dict[int, tuple[float, float, int]]] = [{}, {}]  # trackId -> (dRel, vRel, frames in a row) last frame
    self.lost_frames = [0, 0]  # model frames the side stays occupied for a track lost near (radar_lost_keep)
    self.prev_blindspot = [False, False]
    self.occupied = [False, False]
    self.clear_frames = [0, 0]
    # kova_sidegap_1205: the side front gap (radar_front_gap_short), held like the block and cleared like it, ready only
    self.gap_hold: list[dict[int, int]] = [{}, {}]  # trackId -> model frames its gap has been short in a row
    self.gap_wait = [False, False]
    self.gap_clear_frames = [0, 0]

  def update(self, sm, model=None) -> None:
    points = radar_points(sm) if self.has_radar and model is not None else None
    self.available = points is not None
    v_ego = _v_ego(sm)
    blindspot = _blindspot_on(sm)
    for side in (0, 1):
      hold, seen, gap_hold = {}, {}, {}
      if points is not None:
        for track_id, d_rel, v_rel, _ in side_radar_objects(points, model, side):
          seen[track_id] = (d_rel, v_rel, self.seen[side].get(track_id, (0.0, 0.0, 0))[2] + 1)
          if radar_object_blocks(d_rel, v_rel, v_ego):
            hold[track_id] = self.hold[side].get(track_id, 0) + 1
          if radar_front_gap_short(d_rel, v_rel, v_ego):
            gap_hold[track_id] = self.gap_hold[side].get(track_id, 0) + 1
      # a near track gone this frame (also when the radar data stops) has moved beside the car
      for track_id, (d_rel, v_rel, frames) in self.seen[side].items():
        if track_id not in seen and d_rel < RADAR_LOST_NEAR_DIST and frames >= RADAR_LOST_SEEN_FRAMES:
          self.lost_frames[side] = max(self.lost_frames[side], round(radar_lost_keep(v_rel, v_ego) / DT_MDL))
      if blindspot[side] and not self.prev_blindspot[side]:
        self.lost_frames[side] = 0  # the blind-spot warning has it now and keeps blocking while it is on
      self.prev_blindspot[side] = blindspot[side]
      self.seen[side] = seen
      self.hold[side] = hold
      lost = self.lost_frames[side] > 0
      self.lost_frames[side] = max(self.lost_frames[side] - 1, 0)
      self.occupied[side] = lost or any(frames >= RADAR_HOLD_FRAMES for frames in hold.values())
      self.clear_frames[side] = self.clear_frames[side] + 1 if self.available and not self.occupied[side] else 0
      self.gap_hold[side] = gap_hold
      self.gap_wait[side] = any(frames >= RADAR_HOLD_FRAMES for frames in gap_hold.values())
      self.gap_clear_frames[side] = self.gap_clear_frames[side] + 1 if self.available and not self.gap_wait[side] else 0

  def report(self, CS, side: int) -> SideReport:
    occupied = self.occupied[side]
    if not self.available:
      # no radar data: only a track lost near just before still counts
      return SideReport(self.name, True, True, False) if occupied else SideReport(self.name, False)
    # kova_sidegap_1205: the side front gap keeps it not ready (radar_tracks_wait), never occupied
    ready = (not occupied and self.clear_frames[side] * DT_MDL >= RADAR_CLEAR_TIME and
             self.gap_clear_frames[side] * DT_MDL >= RADAR_CLEAR_TIME)
    return SideReport(self.name, True, occupied, ready)


def side_cells_trusted(CS) -> bool:
  """carState.sideCells can be used: the car sends them, both frames are fresh and the stock HDA is on."""
  cells = getattr(CS, "sideCells", None)
  if cells is None:
    return False
  try:
    return bool(cells.available) and bool(cells.fresh) and int(cells.hdaIcon) >= REAR_CELL_HDA_MIN
  except (AttributeError, TypeError, ValueError):
    return False


def side_cells_on_stock_highway(CS) -> bool:
  """The car's own navigation reports a controlled-access road (carState.sideCells.navLinkClass 1, a frame within 1 s): there
  the camera fills the cells by itself and they matched the blind-spot monitor (comma rlogs 2026-11-29). False on other
  roads (also with the highway copy to the camera), without the road class and on logs before the field."""
  cells = getattr(CS, "sideCells", None)
  try:
    return bool(getattr(cells, "navValid", False)) and int(getattr(cells, "navLinkClass", 0)) == NAV_LINK_CLASS_HIGHWAY
  except (AttributeError, TypeError, ValueError):
    return False


def rear_cell(CS, side: int):
  """The stock rear cell on that side (0 left, 1 right)."""
  cells = CS.sideCells
  return cells.leftRear if side == 0 else cells.rightRear


def rear_cell_closing(distances) -> float:
  """m/s the rear cell car closes in, from the first and last of REAR_CELL_RATE_FRAMES + 1 distances in a row; 0 before."""
  if len(distances) < REAR_CELL_RATE_FRAMES + 1:
    return 0.0
  return (distances[0] - distances[-1]) / (REAR_CELL_RATE_FRAMES * DT_MDL)


def rear_cell_blocks(distances) -> bool:
  """Within REAR_CELL_NEAR_DIST now (whatever its speed), or closing in to REAR_CELL_CLOSE_DIST within REAR_CELL_HORIZON."""
  if not distances:
    return False
  distance = distances[-1]
  closing = rear_cell_closing(distances)
  return distance <= REAR_CELL_NEAR_DIST or (closing > 0.0 and distance - closing * REAR_CELL_HORIZON <= REAR_CELL_CLOSE_DIST)


def rear_cell_fast(distances) -> bool:
  """The rear cell car comes far too fast for the normal return (janpoo 2026-11-30 21:19 A): closing faster than
  RETURN_URGENT_CLOSING, or reaching the car within RETURN_URGENT_TIME at its closing speed. False before the closing
  speed is known (REAR_CELL_RATE_FRAMES)."""
  if len(distances) < REAR_CELL_RATE_FRAMES + 1:
    return False
  closing = rear_cell_closing(distances)
  return closing > RETURN_URGENT_CLOSING or (closing > 0.0 and distances[-1] <= closing * RETURN_URGENT_TIME)


def front_cell(CS, side: int):
  """KOVA kova_frontcell_1209: the stock front cell on that side (0 left, 1 right), the car ahead in that lane."""
  cells = CS.sideCells
  return cells.leftFront if side == 0 else cells.rightFront


def front_cell_gap_short(distances, v_ego: float) -> bool:
  """KOVA kova_frontcell_1209 (janpoo 12/09 14:01 '차로의 차량 존재 여부를 더하자·차선 카메라 제거'): the side front gap
  of radar_front_gap_short from the stock front cell: min(d, d - closing x RADAR_FRONT_GAP_HORIZON) below
  max(RADAR_FRONT_GAP_MIN, RADAR_FRONT_GAP_TIME x v_ego), d the last cell distance as the camera reports it and closing the
  rear_cell_closing of the distances (+ closing in, 0 before REAR_CELL_RATE_FRAMES readings in a row).
  KOVA: 옆앞 칸 거리가 지금이나 2초 뒤 max(10 m, 1.0초 x 내 속도)보다 짧으면 참(레이더 측전방 간격과 같은 기준)."""
  if not distances:
    return False
  distance = distances[-1]
  closing = rear_cell_closing(distances)
  return min(distance, distance - closing * RADAR_FRONT_GAP_HORIZON) < max(RADAR_FRONT_GAP_MIN, RADAR_FRONT_GAP_TIME * v_ego)


class RearCellSource:
  """The stock rear cells (carState.sideCells) on cars that send them. A side is occupied while its rear cell has blocked
  (rear_cell_blocks) for REAR_CELL_HOLD_FRAMES. Only blocks: an empty cell is not a clear side (ready follows the
  other sources). Without trusted cells (side_cells_trusted) it has no data and changes no decision. A car in it nearer than
  REAR_CELL_FAR_DIST for REAR_CELL_HOLD_FRAMES keeps a start waiting (not ready, REAR_CELL_KEEP_TIME after; no cancel)."""
  name = "rear_cells"

  def __init__(self):
    self.available = False
    self.distances = [deque(maxlen=REAR_CELL_RATE_FRAMES + 1), deque(maxlen=REAR_CELL_RATE_FRAMES + 1)]
    self.hold = [0, 0]
    self.keep = [0, 0]  # model frames left of REAR_CELL_KEEP_TIME
    self.occupied = [False, False]
    self.fast_frames = [0, 0]  # model frames in a row rear_cell_fast
    # kova_bsmlcfix_1204 (3 A): a car within REAR_CELL_FAR_DIST keeps a start waiting (not ready), held and kept as the block
    self.far_hold = [0, 0]
    self.far_keep = [0, 0]
    self.waiting = [False, False]

  def update(self, CS) -> None:
    self.available = side_cells_trusted(CS)
    for side in (0, 1):
      blocks = fast = far = False
      if self.available and rear_cell(CS, side).detected:
        distance = float(rear_cell(CS, side).distance)
        if self.distances[side] and abs(distance - self.distances[side][-1]) > REAR_CELL_JUMP:
          self.distances[side].clear()  # a new reading (REAR_CELL_JUMP): the closing speed starts over
        self.distances[side].append(distance)
        blocks = rear_cell_blocks(self.distances[side])
        fast = rear_cell_fast(self.distances[side])
        far = distance < REAR_CELL_FAR_DIST
      else:
        self.distances[side].clear()
      self.fast_frames[side] = self.fast_frames[side] + 1 if fast else 0
      self.hold[side] = self.hold[side] + 1 if blocks else 0
      if self.hold[side] >= REAR_CELL_HOLD_FRAMES:
        self.keep[side] = round(REAR_CELL_KEEP_TIME / DT_MDL)
      self.occupied[side] = self.keep[side] > 0
      self.keep[side] = max(self.keep[side] - 1, 0)
      self.far_hold[side] = self.far_hold[side] + 1 if far else 0
      if self.far_hold[side] >= REAR_CELL_HOLD_FRAMES:
        self.far_keep[side] = round(REAR_CELL_KEEP_TIME / DT_MDL)
      self.waiting[side] = self.far_keep[side] > 0
      self.far_keep[side] = max(self.far_keep[side] - 1, 0)

  def fast(self, side: int) -> bool:
    """rear_cell_fast for REAR_CELL_HOLD_FRAMES in a row on that side (trusted cells only)."""
    return self.fast_frames[side] >= REAR_CELL_HOLD_FRAMES

  def report(self, CS, side: int) -> SideReport:
    occupied = self.occupied[side]
    waiting = self.waiting[side]  # kova_bsmlcfix_1204: a car within REAR_CELL_FAR_DIST, not ready (no cancel)
    if not self.available:
      # untrusted now: a car the cell held just before still counts
      if occupied:
        return SideReport(self.name, True, True, False)
      return SideReport(self.name, True, False, False) if waiting else SideReport(self.name, False)
    return SideReport(self.name, True, occupied, not occupied and not waiting)


class FrontCellSource:
  """KOVA kova_frontcell_1209 (janpoo 12/09 14:01 '차로의 차량 존재 여부를 더하자·차선 카메라 제거'): the stock front
  cells (carState.sideCells leftFront / rightFront) on cars that send them and whose radar is used. A side is not ready (a
  start waits) while its trusted front cell has a car (status 1) with a short side front gap (front_cell_gap_short) for
  REAR_CELL_HOLD_FRAMES, and RADAR_CLEAR_TIME after that, also once the cells stop being trusted. Never occupied: no
  laneChangeBlocked alert, no cancel, not the blind-spot input of DesireHelper. It reports as the radar side front gap wait
  (RadarTrackSource.name, radar_tracks_wait) so the screen and the cluster show the same state (display_state,
  hud/lane_display.py). An empty cell is not a clear side; without a wait it has no data and changes no decision.
  KOVA: 순정 옆앞 칸 차가 가까우면 시작만 기다림(경고·취소 0), 화면은 레이더 간격 기다림과 같은 글자."""
  name = "front_cells"

  def __init__(self, has_radar: bool = False):
    self.has_radar = has_radar
    self.distances = [deque(maxlen=REAR_CELL_RATE_FRAMES + 1), deque(maxlen=REAR_CELL_RATE_FRAMES + 1)]
    self.hold = [0, 0]  # model frames in a row the gap has been short
    self.keep = [0, 0]  # model frames left of RADAR_CLEAR_TIME
    self.waiting = [False, False]

  def update(self, CS) -> None:
    trusted = self.has_radar and side_cells_trusted(CS)
    for side in (0, 1):
      short = False
      if trusted and front_cell(CS, side).detected:
        distance = float(front_cell(CS, side).distance)
        if self.distances[side] and abs(distance - self.distances[side][-1]) > REAR_CELL_JUMP:
          self.distances[side].clear()  # a new reading (REAR_CELL_JUMP): the closing speed starts over
        self.distances[side].append(distance)
        short = front_cell_gap_short(self.distances[side], float(CS.vEgo))
      else:
        self.distances[side].clear()
      self.hold[side] = self.hold[side] + 1 if short else 0
      if self.hold[side] >= REAR_CELL_HOLD_FRAMES:
        self.keep[side] = round(RADAR_CLEAR_TIME / DT_MDL)
      self.waiting[side] = self.keep[side] > 0
      self.keep[side] = max(self.keep[side] - 1, 0)

  def report(self, CS, side: int) -> SideReport:
    if self.waiting[side]:
      return SideReport(RadarTrackSource.name, True, False, False)
    return SideReport(self.name, False)


def side_lane_clear(reports) -> tuple[bool, str]:
  """Combine the sources for one side. (start allowed, reason). The blind-spot monitor must have data; any
  available source that says occupied blocks; every available source must be ready."""
  by_name = {report.source: report for report in reports}
  blindspot = by_name.get(BlindSpotSource.name)
  if blindspot is None or not blindspot.available:
    return False, "no_blindspot"
  for report in reports:
    if report.available and report.occupied:
      return False, report.source
  for report in reports:
    if report.available and not report.ready:
      return False, report.source + "_wait"
  return True, "clear"


def lane_change_blocked_alert(CS, meta) -> bool:
  """selfdrived laneChangeBlocked during preLaneChange: the stock blind-spot check, or the side radar (modeld)."""
  direction = meta.laneChangeDirection
  return bool((CS.leftBlindspot and direction == LaneChangeDirection.left) or
              (CS.rightBlindspot and direction == LaneChangeDirection.right) or meta.kovaLaneChangeBlocked)


def lane_centre_offset(model) -> float | None:
  """Lateral position (m, right positive) of the current lane centre at the car."""
  lines = model.laneLines
  if len(lines) < 4 or len(lines[1].y) == 0 or len(lines[2].y) == 0:
    return None
  return (float(lines[1].y[0]) + float(lines[2].y[0])) / 2.0


def path_past_line(model, line, towards: float, t_ahead: float = SETTLE_PATH_T) -> float | None:
  """How far (m) the model path t_ahead s ahead is past that lane line toward `towards` (+1 right, -1 left; negative =
  inside), None without the path or the line."""
  position = getattr(model, "position", None)
  if position is None or len(position.t) < 2 or len(position.x) != len(position.t) or len(line.x) < 2:
    return None
  t = np.asarray(position.t, dtype=float)
  x = float(np.interp(t_ahead, t, np.asarray(position.x, dtype=float)))
  y = float(np.interp(t_ahead, t, np.asarray(position.y, dtype=float)))
  past = towards * (y - float(np.interp(x, line.x, line.y)))
  return past if np.isfinite(past) else None


def return_lookahead(v_ego: float, profile: ReturnProfile) -> float:
  """m ahead for the pure pursuit to the lane centre."""
  return float(np.clip(v_ego * profile.lookahead_s, RETURN_LOOKAHEAD_MIN, RETURN_LOOKAHEAD_MAX))


def pursuit_curvature(y_ahead: float, look: float, v_ego: float, lat_accel: float) -> float:
  """Curvature to a point y_ahead m right, look m ahead, limited to lat_accel."""
  limit = lat_accel / max(v_ego, 1.0) ** 2
  return float(np.clip(2.0 * y_ahead / look ** 2, -limit, limit))


def lane_pair_centre(model, pair) -> tuple[np.ndarray, np.ndarray] | None:
  """(x, y) of the centre of the lane between modelV2 laneLines[pair[0]] and laneLines[pair[1]]."""
  lines = model.laneLines
  a, b = pair
  if len(lines) < 4 or len(lines[a].x) == 0 or len(lines[b].x) == 0:
    return None
  x = np.asarray(lines[a].x, dtype=float)
  return x, (np.asarray(lines[a].y, dtype=float) + np.interp(x, lines[b].x, lines[b].y)) / 2.0


def return_curvature(model, v_ego: float, profile: ReturnProfile = RETURN_PROFILES["normal"]) -> float | None:
  """modelV2.action.desiredCurvature that steers to the centre of the model's current lane: pure pursuit to the lane
  centre profile.lookahead_s ahead, limited to profile.lat_accel (ReturnPath uses the original lane instead).
  openpilot curvature grows to the right like the modelV2
  lateral positions (the plan yaw in the device frame, selfdrive/controls/lib/drive_helpers.get_curvature_from_plan;
  controlsd curvature = -VehicleModel.calc_curvature(steering angle, left positive)). Until 2026-11-29 this had the
  opposite sign and steered into the target lane: drive 000007ab segment 18, -0.0038 (the limit) for 3 s, the car
  crossed into the lane of the car the blind-spot monitor warned about."""
  centre = lane_pair_centre(model, (1, 2))
  if centre is None:
    return None
  look = return_lookahead(v_ego, profile)
  return pursuit_curvature(float(np.interp(look, *centre)), look, v_ego, profile.lat_accel)


class ReturnPath:
  """The original lane while returning: its centre offset e at the car (m, right positive), the car heading psi relative
  to it (rad, right positive) and its curvature. Each model frame it is dead-reckoned from the car curvature, then matched
  to the model lane (laneLines pairs 0-1, 1-2, 2-3) whose centre is within RETURN_TRACK_GATE of it; without a match it
  stays predicted. The model relabels its lines when the car crosses a line, after a cancel too, so the model's current
  lane is not always the original lane."""
  PAIRS = ((0, 1), (1, 2), (2, 3))

  def __init__(self, e: float, psi: float, curvature: float = 0.0):
    self.e, self.psi, self.curvature = e, psi, curvature
    self.pair: tuple[int, int] | None = (1, 2)  # the matched model lane this frame, None while predicted

  @staticmethod
  def fit(model, pair) -> tuple[float, float, float] | None:
    """(offset, car heading relative to the lane, lane curvature) of that model lane, from a fit over RETURN_LANE_FIT_X."""
    centre = lane_pair_centre(model, pair)
    if centre is None:
      return None
    x, y = centre
    keep = x <= RETURN_LANE_FIT_X
    if int(np.count_nonzero(keep)) < 3:
      return None
    a2, a1, a0 = np.polyfit(x[keep], y[keep], 2)
    return float(a0), float(-a1), float(2.0 * a2)

  @classmethod
  def start(cls, model) -> "ReturnPath | None":
    """At the cancel, before crossing: the model's current lane is the original lane."""
    fit = cls.fit(model, (1, 2)) if model is not None else None
    return cls(*fit) if fit is not None else None

  def update(self, model, v_ego: float, car_curvature: float, dt: float = DT_MDL, settled: bool = False) -> None:
    """settled: the model lane change is over (probability below RETURN_DONE_PROB); a model current lane centred on
    the car is then taken as the original lane also outside RETURN_TRACK_GATE (the car is in a lane the model agrees on)."""
    self.psi += (car_curvature - self.curvature) * v_ego * dt
    self.e -= v_ego * self.psi * dt
    best = None
    for pair in self.PAIRS:
      fit = self.fit(model, pair)
      if fit is not None and (best is None or abs(fit[0] - self.e) < abs(best[1][0] - self.e)):
        best = (pair, fit)
    current = self.fit(model, (1, 2)) if settled else None
    if best is not None and abs(best[1][0] - self.e) < RETURN_TRACK_GATE:
      self.pair, (self.e, self.psi, self.curvature) = best
    elif current is not None and abs(current[0]) < RETURN_DONE_OFFSET:
      self.pair, (self.e, self.psi, self.curvature) = (1, 2), current
    else:
      self.pair = None


class ReturnPlan:
  """The lateral offset from the original lane centre over time (m, right positive): a quintic from the state at the
  cancel (offset, lateral speed, lateral acceleration) to the lane centre at rest in T s. T is the shortest from
  profile.time_s on (RETURN_PLAN_STEP) that keeps the steering wheel angle rate within RETURN_PLAN_RATE_SHARE of
  profile.rate_deg_s (the rest is room for the tracking feedback) and the lateral acceleration within profile.lat_accel,
  RETURN_TIME_MAX at most. With the angle rate limit a large offset at low speed takes longer than time_s."""

  def __init__(self, y0: float, yd0: float, ydd0: float, v_ego: float, profile: ReturnProfile, per_degree: float):
    v2 = max(v_ego, 1.0) ** 2
    rate = profile.rate_deg_s * RETURN_PLAN_RATE_SHARE * per_degree * v2  # m/s^3 of lateral jerk
    T = profile.time_s
    while True:
      c = self.coefficients(y0, yd0, ydd0, T)
      t = np.linspace(0.0, T, 41)
      jerk = 6.0 * c[3] + 24.0 * c[4] * t + 60.0 * c[5] * t ** 2
      accel = 2.0 * c[2] + 6.0 * c[3] * t + 12.0 * c[4] * t ** 2 + 20.0 * c[5] * t ** 3
      if (np.max(np.abs(jerk)) <= rate and np.max(np.abs(accel)) <= profile.lat_accel) or T >= RETURN_TIME_MAX:
        break
      T = min(T + RETURN_PLAN_STEP, RETURN_TIME_MAX)
    self.T, self.c = T, c

  @staticmethod
  def coefficients(p0: float, v0: float, a0: float, T: float) -> tuple[float, ...]:
    return (p0, v0, a0 / 2.0, -(20.0 * p0 + 12.0 * v0 * T + 3.0 * a0 * T ** 2) / (2.0 * T ** 3),
            (30.0 * p0 + 16.0 * v0 * T + 3.0 * a0 * T ** 2) / (2.0 * T ** 4), -(12.0 * p0 + 6.0 * v0 * T + a0 * T ** 2) / (2.0 * T ** 5))

  def at(self, t: float) -> tuple[float, float, float]:
    """(offset, lateral speed, lateral acceleration) of the plan t s after it started; the lane centre after T."""
    if t >= self.T:
      return 0.0, 0.0, 0.0
    c = self.c
    return (c[0] + c[1] * t + c[2] * t ** 2 + c[3] * t ** 3 + c[4] * t ** 4 + c[5] * t ** 5,
            c[1] + 2.0 * c[2] * t + 3.0 * c[3] * t ** 2 + 4.0 * c[4] * t ** 3 + 5.0 * c[5] * t ** 4,
            2.0 * c[2] + 6.0 * c[3] * t + 12.0 * c[4] * t ** 2 + 20.0 * c[5] * t ** 3)


def vehicle_model(CP):
  """opendbc VehicleModel for the steering wheel angle rate of the return; None without the vehicle values."""
  try:
    from opendbc.car.vehicle_model import VehicleModel
    return VehicleModel(CP)
  except Exception:
    return None


def curvature_per_degree(vm, v_ego: float) -> float:
  """Curvature (1/m) of one steering wheel degree at v_ego."""
  if vm is not None:
    try:
      return abs(float(vm.calc_curvature(np.radians(1.0), max(v_ego, 1.0), 0.0)))
    except Exception:
      pass
  return float(np.radians(1.0)) / (STEER_RATIO_DEFAULT * WHEELBASE_DEFAULT)


def lane_change_assist(model, direction, v_ego: float, model_curvature: float) -> float:
  """The curvature to add toward the target lane centre (ASSIST_*, right positive), 0.0 on a road straighter than
  ASSIST_ROAD_RADIUS, without the lane lines or where the model already steers that way at least as much as pure
  pursuit to the target lane centre: the target-side line of the current lane plus half the current lane width beyond
  it, ASSIST_LOOKAHEAD_S ahead."""
  if direction not in (LaneChangeDirection.left, LaneChangeDirection.right) or not np.isfinite(model_curvature):
    return 0.0
  fit = ReturnPath.fit(model, (1, 2))
  if fit is None or abs(fit[2]) * ASSIST_ROAD_RADIUS < 1.0:
    return 0.0
  lines = model.laneLines
  towards = -1.0 if direction == LaneChangeDirection.left else 1.0
  look = float(np.clip(v_ego * ASSIST_LOOKAHEAD_S, ASSIST_LOOKAHEAD_MIN, ASSIST_LOOKAHEAD_MAX))
  left, right = float(np.interp(look, lines[1].x, lines[1].y)), float(np.interp(look, lines[2].x, lines[2].y))
  width = float(np.clip(abs(right - left), RADAR_LANE_WIDTH_MIN, RADAR_LANE_WIDTH_MAX))
  y_target = (right if towards > 0 else left) + towards * width / 2.0
  pursuit = 2.0 * y_target / (look ** 2 + y_target ** 2)
  limit = ASSIST_LAT_ACCEL_MAX / max(v_ego, 1.0) ** 2
  return towards * float(np.clip(towards * (pursuit - model_curvature), 0.0, limit))


class AutoLaneChange:
  """State for DesireHelper. update() once per model frame before DesireHelper.update()."""

  def __init__(self, CP, params=None, enabled: bool | None = None, mode: int | None = None, one_touch_hold: int | None = None,
               one_touch_tap_off: int | None = None):
    # mode fixes the setting (tests, replays); enabled is the old on / off: on = MODE_AUTO, off = MODE_NUDGE
    # one_touch_hold fixes steering.lane_change_one_touch_hold as it runs (tests, replays: 1 on, 0 off)
    # KOVA kova_blinkcancel_1209 (janpoo 12/09 19:52 취소 로직, 23:24 ①A·②A·③A): one_touch_tap_off fixes decision 1 (tests, replays: 1 on)
    # KOVA: ① 고정값(시험·재생만, 차에서는 스위치 없이 늘 끔).
    if mode is None and enabled is not None:
      mode = MODE_AUTO if enabled else MODE_NUDGE
    self.params = params
    self.trailer_blocked = False
    self.supported = auto_lane_change_supported(CP)
    # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:07:04 'A', 글 1581220832192110684): judged in 1 and 2
    # (the '2 only' at the end of the line below: until 2부c). KOVA 2부c: '조향 개입 시'·'자동' 모두 judged(아래 줄 끝 '자동'에서만 = 2부c 까지)
    self.tesla_bsm = tesla_auto_lane_change_supported(CP)  # KOVA kova_teslasettingsimpl_1212 2부: judged in 2 only. KOVA 2부: '자동'에서만
    self.fixed = mode
    if mode is not None:
      self.setting = mode
    else:
      self.setting = read_lane_change_mode(params) if params is not None else MODE_DEFAULT
    self.mode = self.setting
    self.enabled = (self.supported or self.tesla_bsm) and self.mode == MODE_AUTO  # automatic start without the nudge
    self.poll_frame = 0
    self.blindspot = BlindSpotSource(self.supported or self.tesla_bsm)
    self.model_lane = ModelLaneSource()
    self.radar = RadarTrackSource(not getattr(CP, "radarUnavailable", True))
    self.rear_cells = RearCellSource()
    # KOVA kova_frontcell_1209: the stock front cells keep a start waiting like the radar side front gap (FrontCellSource)
    # KOVA: 순정 옆앞 칸 출처 더함(레이더 쓰는 차만).
    self.front_cells = FrontCellSource(not getattr(CP, "radarUnavailable", True))
    self.sources = (self.blindspot, self.model_lane, self.radar, self.rear_cells, self.front_cells)
    self.CS = None
    self.engaged = False
    self.main_on = False  # carState.cruiseState.available (lane_change_disabled)
    self.dm_ok = False
    self.v_ego = 0.0
    self.blinker_frames = 0
    self.blinker_dir = LaneChangeDirection.none
    self.start_delay = personality_value(LANE_CHANGE_START_DELAY_S, None)  # s after the blinker comes on
    self.used = False  # this blinker started an automatic lane change
    self.cancelled = False  # braking or opposite steering since this blinker came on
    # kova_blinkerresume_1204: engaging with the turn signal on renews it (module docstring)
    # this blinker's lane change crossed into the next lane (also by hand); kova_crossblinker_1204: the automatic start
    # reads it as well and back in the original lane it clears (watch_blinker_crossing)
    self.blinker_crossed = False
    self.blinker_relabels = 0  # kova_crossblinker_1204: net model relabels towards this blinker's side since it came on
    self.blinker_prev_offset: float | None = None  # lane_centre_offset of the last frame with this blinker on
    self.renewed = False  # engaged this frame with this blinker on (DesireHelper: the signal coming on)
    self.reason = ""
    # the automatic lane change in progress
    self.active_dir = LaneChangeDirection.none
    self.active_auto = False  # started automatically (False: by the nudge)
    self.crossed = False
    self.tesla_near = False  # KOVA kova_teslasettingsimpl_1212 2부: within TESLA_NEAR_LINE since the start (track_crossing). KOVA 2부: 선 0.5 m 안
    self.prev_offset = None
    self.push_frames = [0, 0]  # model frames since the driver last steered towards that side (driver_pushes)
    self.opposite_frames = 0  # model frames in a row of opposite_steer_held torque (OPPOSITE_STEER_*)
    self.assist_out = 0.0  # the curvature added toward the target lane (assist_curvature)
    self.returning = False
    self.return_dir = LaneChangeDirection.none  # the side of the cancelled lane change while returning
    self.return_frames = 0
    self.centred_frames = 0
    self.return_urgent = False  # RETURN_PROFILES['urgent'] for this return (a car from behind far too fast)
    self.path: ReturnPath | None = None  # the original lane while returning
    self.plan: ReturnPlan | None = None  # the return over time, from the cancel or from turning urgent
    self.plan_urgent = False
    self.plan_frame = 0
    self.return_out: float | None = None  # the last return curvature sent
    # kova_lcsettle_1204: the new-lane settle (module docstring)
    self.start_line: float | None = None  # m from the car centre to the line to cross when this lane change started
    self.hand_frames = [0, 0]  # model frames in a row of |torque| over SETTLE_HAND_TORQUE toward that side
    self.settle_dir = LaneChangeDirection.none  # the side of the crossed lane change while the settle may start or runs
    self.settle_lane: ReturnPath | None = None  # the new lane, followed from the crossing
    self.settle_late = False  # (c): the lane change started within SETTLE_LATE_LINE of the line
    self.settle_window: int | None = None  # model frames left to start after the lane change ended (None while it goes on)
    self.settle_cross_frames = 0  # model frames since the crossing
    self.settle_pair_frames = 0  # model frames in a row the new lane has been the model's current lane (laneLines 1-2)
    self.settle_lost_frames = 0  # model frames in a row the new lane has matched no model lane
    self.settle_far: float | None = None  # m from the new lane centre to its far line, at the car
    self.settling = False
    self.settle_reason = ""  # "path" (a), "past" (b), "late" (c)
    self.settle_urgent = False
    self.settle_plan: ReturnPlan | None = None
    self.settle_plan_frame = 0
    self.settle_frames = 0
    self.settle_centred_frames = 0
    self.settle_out: float | None = None  # the last settle curvature sent
    self.settle_end = ""  # why the last settle ended (replays, tests)
    self.settle_join = 0  # model frames left to go over to the model curvature after handing back
    self.settle_join_urgent = False
    self.settle_join_car = False  # the first join frame starts from the car curvature (the driver let go of it)
    self.model = None  # this frame's modelV2 (begin_return)
    self.car_curvature: float | None = None  # controlsState.curvature, None without it
    self.vm = vehicle_model(CP)
    self.lane_change_prob = 0.0
    self.nav_lane = None  # (lane count, current lane) from the navigation app, None unknown (nav_blinker.nav_lane)
    # KOVA kova_frontcell_1209 (janpoo 12/09 14:01 '차로의 차량 존재 여부를 더하자·차선 카메라 제거'): the lane line camera
    # setting (steering.lane_camera_nav_edge, kova_laneguardfix_1203) is removed.
    # KOVA: 차선 카메라 설정·모드·결과 칸 지움(내비 끝 차로 차단은 늘).
    self.state = AutoState.none
    # kova_lcfix_1206 steering.lane_change_one_touch_hold (module docstring)
    self.hold_cp = CP
    self.hold_fixed = one_touch_hold
    if one_touch_hold is not None:
      self.hold_on = one_touch_hold == 1
    else:
      self.hold_on = running_one_touch_hold(params, CP) if params is not None else False
    self.blinker_output = nav_blinker_session_output(CP)  # this session can light the turn signal (nav_blinker)
    self.stalk_frames = [0, 0]  # model frames in a row the driver's stalk has been on that side (blinkerStalkFresh)
    self.hold_dir = LaneChangeDirection.none  # the one-touch turn signal openpilot keeps on while the start waits
    self.hold_frames = 0  # model frames since its one-touch was pressed
    self.hold_end = ""  # why the last hold ended (replays, tests)
    self.hold_ended = False  # it ended this model frame: no automatic start in that frame
    # KOVA kova_blinkcancel_1209 (janpoo 12/09 19:52 취소 로직, 23:24 ①A·②A·③A): the cancel press (update_tap); decision 1
    # has no switch yet (a new KovaParams key fails the old setting list tests, RESULT decision 1): off on the car
    # KOVA: 취소 누름 칸. ① 은 스위치 없음(옛 설정 목록 시험) → 차에서는 늘 끔.
    # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ①A '추천대로'): decision 1 now follows the labs switch
    # steering.lane_change_one_touch_tap_off (read every second with the hold); one_touch_tap_off still fixes it.
    # KOVA kova_adrvhold2_1209: ① 은 이제 실험실 스위치를 따름(1초마다), 고정값은 그대로 시험·재생용.
    self.tap_off_fixed = one_touch_tap_off
    if one_touch_tap_off is not None:
      self.tap_off_on = one_touch_tap_off == 1
    else:
      self.tap_off_on = running_one_touch_tap_off(params, CP) if params is not None else False
    self.tap_frames: int | None = None  # model frames since the last cancel press while its block holds (None: no block)
    self.tap_lamps_off = 0  # model frames in a row with both lamps of carState off during the block
    self.tap_now = False  # a cancel press started this model frame
    self.tap_side = -1  # its side: 0 left, 1 right
    self.tap_end = ""  # why the last block ended (replays, tests)
    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20): carState.kovaSteerPause this model frame, it started this frame, the torque then,
    # model frames in a row of steeringPressed toward each side during it (0 left, 1 right)
    # KOVA: 쉼·이 장에 쉼 오름·그때 비틀림·쉼 중 쪽마다 민 장 수
    self.steer_paused = False
    self.pause_rose = False
    self.pause_torque = 0.0
    self.pause_push_frames = [0, 0]
    # KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A'): the hold after (2), the time since that lane change started,
    # why the last one ended (replays, tests)
    # KOVA 4차: 붙듦·그 차선 변경 시작부터 시간·마지막 붙듦이 끝난 까닭
    self.steer_hold = False
    self.steer_hold_time = 0.0
    self.steer_hold_end = ""

  # ---- inputs
  def poll_setting(self, lane_change_off: bool) -> None:
    if self.fixed is not None or self.params is None:
      return
    self.poll_frame += 1
    if self.poll_frame >= SETTING_POLL_FRAMES:
      self.poll_frame = 0
      self.setting = read_lane_change_mode(self.params)
      if self.hold_fixed is None:  # kova_lcfix_1206: steering.lane_change_one_touch_hold applies at once
        self.hold_on = running_one_touch_hold(self.params, self.hold_cp)
      if self.tap_off_fixed is None:  # KOVA kova_adrvhold2_1209: the labs switch ① applies at once. KOVA: ① 스위치 1초마다
        self.tap_off_on = running_one_touch_tap_off(self.params, self.hold_cp)
    if lane_change_off:  # a change applies outside a lane change
      self.mode = self.setting
      self.enabled = (self.supported or self.tesla_bsm) and self.mode == MODE_AUTO  # KOVA 2부: + the Tesla. KOVA 2부: 테슬라 더함

  def update(self, sm, model, lane_change_state, lane_change_prob: float = 0.0, CS=None, now_ns: int | None = None) -> None:
    # CS: carState with the lamp openpilot lights taken out (nav_blinker.NavBlinker.driver_blinkers); sm carState otherwise
    CS = sm["carState"] if CS is None else CS
    self.CS = CS
    self.model = model
    self.v_ego = CS.vEgo
    try:
      self.car_curvature = float(sm["controlsState"].curvature)
    except (KeyError, AttributeError, TypeError, ValueError):
      self.car_curvature = None
    self.lane_change_prob = lane_change_prob
    self.nav_lane = self.read_nav_lane(sm, now_ns)
    self.poll_setting(lane_change_state == LaneChangeState.off and not self.returning)
    engaged_before = self.engaged
    self.engaged = bool(sm["carControl"].enabled)
    self.main_on = bool(CS.cruiseState.available)
    self.start_delay = personality_value(LANE_CHANGE_START_DELAY_S, current_personality(sm))
    dm = sm["driverMonitoringState"]
    self.dm_ok = dm.disableReason != DmDisableReason.none or dm.alertLevel == log.DriverMonitoringState.AlertLevel.none
    for source in self.sources:
      if source is self.blindspot or source is self.rear_cells or source is self.front_cells:  # KOVA kova_frontcell_1209
        source.update(CS)
      elif source is self.model_lane:
        source.update(model, CS.vEgo)
      else:
        source.update(sm, model)
    self.blindspot.clear_time = blindspot_clear_time(self.radar.available)

    one_blinker = CS.leftBlinker != CS.rightBlinker
    # A held signal cannot start a maneuver on disconnection or a cruise re-engagement.
    trailer_attached = str(getattr(CS, "trailerState", "unknown")) in ("connected", "staleConnected")
    self.trailer_blocked = trailer_attached or (self.trailer_blocked and (CS.leftBlinker or CS.rightBlinker))
    direction = (LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right) if one_blinker else LaneChangeDirection.none
    new_blinker = one_blinker and direction != self.blinker_dir  # the turn signal on again (kova_lcsettle_1204)
    if not one_blinker or direction != self.blinker_dir:
      self.blinker_frames, self.used, self.cancelled = 0, False, False
      self.blinker_crossed, self.blinker_prev_offset, self.blinker_relabels = False, None, 0
    self.blinker_dir = direction
    # kova_blinkerresume_1204 (janpoo 12/04 20:47, decision 2 A): engaging (carControl.enabled false -> true, by the
    # accelerator, SET / RES or the first start) with this blinker on renews it as the signal coming on: the start delay
    # counts again from now, a brake or opposite steering before is forgotten, and it may start a lane change again
    # unless it has crossed into the next lane already (used stays then). A lane change in progress goes on as it was.
    # KOVA: 깜빡이 켠 채 다시 켜지면 깜빡이를 새로 켠 것처럼(기다림 다시 셈·취소 지움, 이미 선을 넘은 깜빡이는 다시 안 함).
    self.renewed = False
    if (one_blinker and not new_blinker and self.engaged and not engaged_before and self.judged() and
        lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)):
      self.blinker_frames, self.cancelled = 0, False
      self.used = self.blinker_crossed
      self.renewed = not self.blinker_crossed
    if one_blinker:
      self.blinker_frames += 1
      if CS.brakePressed or self.opposite_steer(direction):
        self.cancelled = True
      self.watch_blinker_crossing(model)
    # KOVA kova_blinkcancel_1209 (janpoo 12/09 19:52 취소 로직, 23:24 ①A·②A·③A): a cancel press cancels this turn signal's
    # wait as braking does; before the one-touch hold counts the stalk (update_tap reads the frame before)
    # KOVA: 취소 누름 = 이 깜빡이 기다림 취소(브레이크와 같은 칸), 원터치 유지가 레버를 세기 전에 봄.
    self.update_tap(CS, sm["carState"])
    if self.tap_now and one_blinker:
      self.cancelled = True
    self.update_one_touch_hold(CS, lane_change_state, direction)  # kova_lcfix_1206
    hold = round(DRIVER_PUSH_HOLD_TIME / DT_MDL)
    for side, pushes in ((0, CS.steeringTorque > 0), (1, CS.steeringTorque < 0)):  # left torque is positive
      self.push_frames[side] = 0 if (CS.steeringPressed and pushes) else min(self.push_frames[side] + 1, hold + 1)
    for side, sign in ((0, 1.0), (1, -1.0)):
      self.hand_frames[side] = self.hand_frames[side] + 1 if sign * CS.steeringTorque > SETTLE_HAND_TORQUE else 0
    hard = self.active_dir != LaneChangeDirection.none and self.opposite_steer(self.active_dir) and \
      abs(CS.steeringTorque) >= OPPOSITE_STEER_TORQUE
    if self.tesla_bsm:
      # KOVA kova_teslasettingsimpl_1212 2부: the Tesla torque against the lane change in Nm, not during the pause or the hold
      # KOVA 2부: 테슬라 반대 비틀림 1.0 Nm 이상(쉼·붙듦 중엔 셈 0)
      towards = 1.0 if self.active_dir == LaneChangeDirection.left else -1.0  # left torque is positive
      hard = (self.active_dir != LaneChangeDirection.none and not bool(getattr(CS, "kovaSteerPause", False)) and not self.steer_hold and
              -towards * float(CS.steeringTorque) >= TESLA_OPPOSITE_STEER_TORQUE)
    self.opposite_frames = self.opposite_frames + 1 if hard else 0
    # KOVA kova_teslasoftovimpl_1211: the steering pause (false on other cars, old logs and stand-ins without the field)
    # KOVA: 핸들 쉼(다른 차·옛 기록·칸 없는 시험 대역은 거짓)
    paused = bool(getattr(CS, "kovaSteerPause", False))
    self.pause_rose = paused and not self.steer_paused
    self.steer_paused = paused
    if self.pause_rose:
      self.pause_torque = float(CS.steeringTorque)
    for side, pushes in ((0, CS.steeringTorque > 0), (1, CS.steeringTorque < 0)):  # left torque is positive
      self.pause_push_frames[side] = self.pause_push_frames[side] + 1 if (paused and CS.steeringPressed and pushes) else 0
    # KOVA kova_teslasoftovimpl_1211 4차: the hold after (2) ends here (carControl read only while it lasts). KOVA 4차: 붙듦 풀림 셈
    if self.steer_hold:
      self.update_steer_hold(bool(sm["carControl"].latActive), lane_change_prob)

    if self.active_dir != LaneChangeDirection.none:
      self.track_crossing(model)
    if self.returning:
      self.update_return(model, CS)
    if new_blinker and self.settle_dir != LaneChangeDirection.none:
      self.end_settle("blinker")
    if self.settling:
      self.update_settle(model)
    elif self.settle_dir != LaneChangeDirection.none:
      self.watch_settle(model)

  def opposite_steer(self, direction) -> bool:
    CS = self.CS
    return bool(CS.steeringPressed) and ((direction == LaneChangeDirection.left and CS.steeringTorque < 0) or
                                         (direction == LaneChangeDirection.right and CS.steeringTorque > 0))

  def watch_blinker_crossing(self, model) -> None:
    """kova_blinkerresume_1204: this blinker's lane change crossed into the next lane, also one by hand that openpilot
    does not follow: the model relabelled the lines towards the blinker side (CROSSED_JUMP) or the car centre is
    CROSSED_PAST over the line on that side (the signs of track_crossing). The renew on engaging and
    (kova_crossblinker_1204) the automatic start (block_reason) read it. Back in the original lane it clears, by the
    same two signs the other way: the relabels towards the blinker side are undone (blinker_relabels, relabels the
    other way count back) and the car centre is CROSSED_PAST inside the blinker-side line of the model's current lane."""
    if getattr(model, "laneLines", None) is None:
      return
    offset = lane_centre_offset(model)
    if offset is None:
      return
    towards = -1.0 if self.blinker_dir == LaneChangeDirection.left else 1.0  # blinker side, right positive
    step = None if self.blinker_prev_offset is None else (offset - self.blinker_prev_offset) * towards
    jumped = step is not None and step > CROSSED_JUMP
    if jumped:
      self.blinker_relabels += 1
    elif step is not None and step < -CROSSED_JUMP:
      self.blinker_relabels -= 1
    line = model.laneLines[2 if towards > 0 else 1]
    inside = float(line.y[0]) * towards if len(line.y) > 0 else None  # m from the car centre in to that line
    past = inside is not None and inside < -CROSSED_PAST
    if jumped or past:
      self.blinker_crossed = True
    elif self.blinker_relabels <= 0 and inside is not None and inside > CROSSED_PAST:
      # KOVA kova_crossblinker_1204: 넘었던 선 안쪽(원래 차로)으로 돌아오면 그 깜빡이로 다시 판단.
      self.blinker_crossed = False
    self.blinker_prev_offset = offset

  # ---- KOVA kova_blinkcancel_1209 (janpoo 12/09 19:52 취소 로직, 23:24 ①A·②A·③A): the cancel press (module docstring)
  # KOVA: 취소 누름 알아채기·차단 끝내기.
  def update_tap(self, CS, car_state) -> None:
    """A press of the driver's stalk (either side, a one-touch or held: on this model frame, not on the one before) while
    openpilot's turn signal is lit or within its tail (nav_blinker.comma_lamp of the driver view CS), or while the block of
    an earlier one holds, is a cancel press (tap_now, tap_side); with decision 1 off the same side during a one-touch hold is
    not (a one-touch holds anew, as before). The block ends once both lamps of carState (car_state, openpilot's lamp
    included) have been off TAP_BLOCK_LAMPS_OFF_S, or TAP_BLOCK_MAX_S after the last cancel press. stalk_frames is still
    the frame before here (update_one_touch_hold counts it after)."""
    self.tap_now = False
    if self.tap_frames is not None:
      self.tap_frames += 1
      lamps = bool(getattr(car_state, "leftBlinker", False)) or bool(getattr(car_state, "rightBlinker", False))
      self.tap_lamps_off = 0 if lamps else self.tap_lamps_off + 1
      if self.tap_lamps_off >= TAP_BLOCK_LAMPS_OFF_FRAMES or self.tap_frames >= TAP_BLOCK_MAX_FRAMES:
        self.tap_end = "lamps_off" if self.tap_lamps_off >= TAP_BLOCK_LAMPS_OFF_FRAMES else "time"
        self.tap_frames = None
    if not bool(getattr(CS, "blinkerStalkFresh", False)):
      return
    lamp = comma_lamp(CS)
    for side, name in ((0, "leftBlinkerStalk"), (1, "rightBlinkerStalk")):
      if not bool(getattr(CS, name, False)) or self.stalk_frames[side] > 0:
        continue  # not pressed, or pressed before this frame
      if lamp is None and self.tap_frames is None:
        continue  # no turn signal of openpilot and no block: the driver's turn signal, as before
      if self.hold_dir != LaneChangeDirection.none and side == _side(self.hold_dir) and not self.tap_off_on:
        continue  # decision 1 off: the same side during a one-touch hold holds anew, as before
      self.tap_now, self.tap_side = True, side
      self.tap_frames, self.tap_lamps_off, self.tap_end = 0, 0, ""

  # ---- kova_lcfix_1206: the one-touch turn signal kept on while the start waits (module docstring)
  def update_one_touch_hold(self, CS, lane_change_state, direction) -> None:
    """Counts the driver's stalk, ends a hold that no longer holds and starts one on a one-touch towards a waiting
    automatic lane change. lane_change_state is DesireHelper's of the frame before, direction this frame's turn signal."""
    self.hold_ended = False
    fresh = bool(getattr(CS, "blinkerStalkFresh", False))
    stalks = (fresh and bool(getattr(CS, "leftBlinkerStalk", False)), fresh and bool(getattr(CS, "rightBlinkerStalk", False)))
    presses = list(self.stalk_frames)
    for side in (0, 1):
      self.stalk_frames[side] = self.stalk_frames[side] + 1 if stalks[side] else 0
    if self.trailer_blocked:
      if self.hold_dir != LaneChangeDirection.none:
        self.end_hold("trailer")
      return
    if self.hold_dir != LaneChangeDirection.none:
      self.hold_frames += 1
      why = self.hold_stop_reason(CS, lane_change_state, direction, fresh, stalks)
      if why:
        self.end_hold(why)
    for side, tapped in ((0, LaneChangeDirection.left), (1, LaneChangeDirection.right)):
      # a one-touch: the stalk let go after ONE_TOUCH_STALK_S at most
      if (fresh and not stalks[side] and 0 < presses[side] <= ONE_TOUCH_STALK_FRAMES and
          self.hold_may_start(CS, lane_change_state, direction, tapped)):
        self.hold_dir, self.hold_frames, self.hold_end = tapped, presses[side], ""

  def hold_may_start(self, CS, lane_change_state, direction, tapped) -> bool:
    """A one-touch towards tapped may keep its turn signal on: the hold runs here, the automatic lane change waits that way
    with this signal (not cancelled, used, crossed or returning), engaged with the MAIN on, in Drive."""
    # KOVA kova_blinkcancel_1209 (janpoo 12/09 19:52 취소 로직, 23:24 ①A·②A·③A): no new hold while the block of a cancel
    # press holds (drive 12/08 08:33:05: a second press made a new hold)
    # KOVA: 취소 누름 차단 동안 새 원터치 유지 0.
    return (self.hold_on and self.enabled and self.blinker_output and self.engaged and self.main_on and
            lane_change_state == LaneChangeState.preLaneChange and direction == tapped and self.tap_frames is None and
            not (self.cancelled or self.used or self.blinker_crossed or self.returning) and _in_drive(CS))

  def hold_stop_reason(self, CS, lane_change_state, direction, fresh, stalks) -> str:
    """Why the hold ends this frame ('' = it goes on)."""
    side = _side(self.hold_dir)
    if not (self.hold_on and self.enabled and self.blinker_output):
      return "setting"
    if lane_change_state != LaneChangeState.preLaneChange:
      return "started" if lane_change_state == LaneChangeState.laneChangeStarting else "not_waiting"
    if not self.engaged:
      return "not_engaged"
    if not self.main_on:
      return "main_off"
    if not fresh:
      return "stalk_unknown"
    if stalks[side]:
      return "stalk"  # touched again: a one-touch holds anew once it is let go
    if stalks[1 - side]:
      return "opposite_stalk"  # also briefly (drive 000007df 20:36:32.45)
    if direction != self.hold_dir:
      return "blinker"
    if self.cancelled:
      return "cancelled"
    if self.used or self.blinker_crossed:
      return "used"
    if not _in_drive(CS):
      return "gear"
    if self.hold_frames >= ONE_TOUCH_HOLD_MAX_FRAMES:
      return "time"
    return ""

  def end_hold(self, why: str) -> None:
    if self.hold_dir != LaneChangeDirection.none:
      self.hold_end = why
      self.hold_ended = why != "started"
    self.hold_dir = LaneChangeDirection.none
    self.hold_frames = 0

  def one_touch_hold(self):
    """The side whose one-touch turn signal openpilot keeps on now (LaneChangeDirection.none: none); modeld gives it to
    NavBlinker (driver_blinkers, update)."""
    return self.hold_dir

  def opposite_steer_held(self) -> bool:
    """The driver steers against the lane change in progress with OPPOSITE_STEER_TORQUE for OPPOSITE_STEER_TIME (KOVA 2부: the Tesla
    TESLA_OPPOSITE_STEER_TORQUE for TESLA_OPPOSITE_STEER_FRAMES)."""
    return self.opposite_frames >= (TESLA_OPPOSITE_STEER_FRAMES if self.tesla_bsm else round(OPPOSITE_STEER_TIME / DT_MDL))

  def driver_pushes(self, direction) -> bool:
    """The driver steers towards that side now or did within DRIVER_PUSH_HOLD_TIME: the driver wins over a side car."""
    return direction != LaneChangeDirection.none and self.push_frames[_side(direction)] < round(DRIVER_PUSH_HOLD_TIME / DT_MDL)

  def reports(self, direction):
    side = _side(direction)
    return [source.report(self.CS, side) for source in self.sources]

  @staticmethod
  def read_nav_lane(sm, now_ns: int | None):
    """The navigation lane while fresh (2 s); None without kovaNavigation in sm (tests, old replays) or a time."""
    if now_ns is None:
      return None
    try:
      navigation, received = sm["kovaNavigation"], sm.logMonoTime["kovaNavigation"]
    except (KeyError, AttributeError, TypeError):
      return None
    return nav_lane(navigation, received, now_ns)

  # ---- DesireHelper hooks
  def lane_change_disabled(self) -> bool:
    """Shared admission guard for DesireHelper and lane-change availability."""
    return self.mode == MODE_OFF or not self.main_on or self.trailer_blocked

  def judged(self) -> bool:
    """1 and 2 on cars with a blind-spot monitor: every start, the nudge included, needs side_lane_clear."""
    # KOVA kova_teslasettingsimpl_1212 2부: the Tesla in 2 only (until 2부c). KOVA 2부: 테슬라는 '자동'에서만(2부c 까지)
    # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:07:04 'A 현대기아랑 같은 방법이면되', 글 1581220832192110684): the Tesla HW4.5
    # in 1 as well, as the cars above (enabled, the automatic start, stays 2 only). KOVA 2부c: 테슬라도 1·2 모두(자동 시작은 2 만)
    return (self.supported or self.tesla_bsm) and self.mode in (MODE_NUDGE, MODE_AUTO)

  def side_reason(self, direction) -> str:
    """Why the side lane does not allow a start ('' = clear by every source)."""
    clear, reason = side_lane_clear(self.reports(direction))
    return "" if clear else reason

  def nudge_allowed(self, direction) -> bool:
    """The nudge: in 1 and 2 the same side-lane check as the automatic start; stock without a blind-spot monitor."""
    # KOVA kova_teslasoftovimpl_1211 (3): no start while openpilot steering pauses for the driver (Tesla). KOVA: ③ 쉼 동안 밀기 시작 차단
    if self.steer_paused:
      self.reason = "steer_pause"
      return False
    if not self.judged():
      return True
    self.reason = self.side_reason(direction)
    return self.reason == ""

  def nudge_started(self, direction) -> None:
    """A lane change started by the nudge: watched until it crosses like an automatic one (abort_reason), on cars whose
    lane changes are judged (1 and 2 with a blind-spot monitor); stock otherwise."""
    self.reset()
    self.end_hold("started")  # kova_lcfix_1206
    if self.judged():
      self.active_dir = direction
      self.active_auto = False
      self.crossed = False
      self.prev_offset = None
      self.start_line = self.line_distance(direction)

  def radar_occupied(self, direction) -> bool:
    """The radar sees an object in the lane on that side, or lost one there just now: blocks the start like a blind-spot
    warning, nudge included."""
    return direction != LaneChangeDirection.none and self.radar.occupied[_side(direction)]

  def rear_cell_occupied(self, direction) -> bool:
    """The stock rear cell on that side holds a near or closing car: blocks the start like a blind-spot warning."""
    return direction != LaneChangeDirection.none and self.rear_cells.occupied[_side(direction)]

  def steer_pause_cancel(self, direction) -> bool:
    """KOVA kova_teslasoftovimpl_1211 (2), DesireHelper during laneChangeStarting: the steering pause started this model frame from torque
    against this lane change, or during it the driver steers against it (steeringPressed that way) for more than
    PAUSE_OPPOSITE_STEER_TIME in a row. Always false without the pause (every other car).
    KOVA: ② 반대쪽 힘으로 쉼 오름 또는 쉼 중 반대쪽 steeringPressed 0.2초 넘게 = 차선 변경 끝."""
    if not self.steer_paused or direction not in (LaneChangeDirection.left, LaneChangeDirection.right):
      return False
    towards = 1.0 if direction == LaneChangeDirection.left else -1.0  # left torque is positive
    against = 1 if direction == LaneChangeDirection.left else 0
    return bool((self.pause_rose and towards * self.pause_torque < 0.0) or
                self.pause_push_frames[against] > round(PAUSE_OPPOSITE_STEER_TIME / DT_MDL))

  def end_with_steer_hold(self, since_start: float) -> None:
    """KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A', 글 1580904340313481348): DesireHelper ended the lane change
    in progress for the driver (2): stopped() as before, and openpilot does not take the wheel back until the model ends it too
    (steer_hold, see update_steer_hold). since_start: the time since that lane change started (DesireHelper.lane_change_timer).
    KOVA 4차: 끝냄 → 붙듦(함수 하나, 다른 끝냄도 이것을 부름)."""
    self.stopped()
    self.steer_hold = True
    self.steer_hold_time = float(since_start)
    self.steer_hold_end = ""

  def update_steer_hold(self, lateral_active: bool, lane_change_prob: float) -> None:
    """KOVA kova_teslasoftovimpl_1211 4차: once per model frame while the hold lasts (update). It ends on the first of: openpilot
    steering off (carControl.latActive false), the model lane change probability below STEER_HOLD_END_PROB once
    LANE_CHANGE_START_TIME has passed since the start (DesireHelper's model end), LANE_CHANGE_TIME_MAX since the start.
    KOVA 4차: 붙듦 풀림 = 콤마 조향 끝 · 모델 확률 < 0.02(시작 뒤 0.5초 지나서) · 시작 뒤 10초."""
    self.steer_hold_time += DT_MDL
    if not lateral_active:
      why = "steering_off"
    elif lane_change_prob < STEER_HOLD_END_PROB and self.steer_hold_time >= LANE_CHANGE_START_TIME:
      why = "model_end"
    elif self.steer_hold_time > LANE_CHANGE_TIME_MAX:
      why = "time_max"
    else:
      return
    self.steer_hold = False
    self.steer_hold_end = why

  def lane_change_blocked(self, lane_change_state, direction) -> bool:
    """For modelV2.meta.kovaLaneChangeBlocked (the stock laneChangeBlocked alert) after DesireHelper.update()."""
    return lane_change_state == LaneChangeState.preLaneChange and (self.radar_occupied(direction) or
                                                                    self.rear_cell_occupied(direction))

  def speed_min(self, default: float) -> float:
    return min(default, AUTO_LANE_CHANGE_MIN_SPEED) if self.enabled and self.engaged else default

  def blinker_renewed(self) -> bool:
    """kova_blinkerresume_1204: engaged this model frame with one turn signal on (update): DesireHelper takes it as the
    signal coming on (off to preLaneChange with its speed floor). False once this signal has crossed into the next lane,
    on cars whose lane changes are not judged and during a lane change."""
    return self.renewed

  def start_allowed(self, direction) -> bool:
    self.reason = self.block_reason(direction)
    return self.reason == ""

  def block_reason(self, direction) -> str:
    if not self.enabled:
      return "off"
    if not self.engaged:
      return "not_engaged"
    if self.steer_paused:
      # KOVA kova_teslasoftovimpl_1211 (3): no automatic start while openpilot steering pauses for the driver. KOVA: ③ 쉼 동안 자동 시작 차단
      return "steer_pause"
    if direction == LaneChangeDirection.none or direction != self.blinker_dir:
      return "no_blinker"
    if self.used or self.blinker_crossed:
      # kova_crossblinker_1204 (janpoo 2026-12-04 22:32 'A'): a signal that has taken the car into the next lane (also
      # by hand while waiting here) starts no automatic lane change; the nudge does not come here
      # KOVA: 켜진 채 그 깜빡이로 옆 차로에 넘어갔으면(손 포함) 그 깜빡이로는 자동 시작 차단, 밀어서는 그대로.
      return "used"
    if self.tap_frames is not None:
      # KOVA kova_blinkcancel_1209 (janpoo 12/09 19:52 취소 로직, 23:24 ①A·②A·③A): no automatic start after a cancel
      # press until the lamps are off (TAP_BLOCK_*), whatever side the car lights from it; the nudge does not come here
      # KOVA: 취소 누름 뒤 램프가 꺼질 때까지(최대 7초) 어느 쪽이든 자동 시작 차단, 핸들 밀기는 여기 안 옴(허용).
      return "tap_cancel"
    if self.cancelled:
      return "cancelled"
    if self.hold_ended:
      # kova_lcfix_1206: the one-touch hold ended this frame (its turn signal goes off): no start in that frame
      return "hold_end"
    if self.returning:
      return "returning"
    if self.v_ego < AUTO_LANE_CHANGE_MIN_SPEED:
      return "slow"
    if nav_edge(self.nav_lane, direction):
      # the navigation says this is the leftmost / rightmost lane (janpoo 2026-11-30 10:46): no automatic start that way.
      # KOVA kova_frontcell_1209 (janpoo 12/09 14:01 '차로의 차량 존재 여부를 더하자·차선 카메라 제거'): the lane line camera no longer allows it (removed;
      # before: steering.lane_camera_nav_edge 2, rule R, kova_laneguardfix_1203), as with that setting 0.
      # KOVA: 내비 끝 차로는 늘 차단 — 차선 카메라 허용 길 지움(옛 설정 0 과 같은 동작).
      return "nav_edge"
    if not self.dm_ok:
      return "driver_monitoring"
    clear, reason = side_lane_clear(self.reports(direction))
    if not clear:
      return reason
    if self.blinker_frames * DT_MDL < self.start_delay:
      return "delay"
    return ""

  def started(self, direction, model=None) -> None:
    self.end_settle("new_lane_change")
    self.end_hold("started")  # kova_lcfix_1206: the lane change turn signal goes on from here
    self.used = True
    self.active_dir = direction
    self.active_auto = True
    self.crossed = False
    self.tesla_near = False  # KOVA kova_teslasettingsimpl_1212 2부
    self.prev_offset = None
    self.start_line = self.line_distance(direction)

  def line_distance(self, direction) -> float | None:
    """m from the car centre to the line of the current lane on that side (this frame's modelV2), None without it."""
    lines = getattr(self.model, "laneLines", None)
    if lines is None or len(lines) < 4 or direction not in (LaneChangeDirection.left, LaneChangeDirection.right):
      return None
    line = lines[1 if direction == LaneChangeDirection.left else 2]
    if len(line.y) == 0:
      return None
    return (-1.0 if direction == LaneChangeDirection.left else 1.0) * float(line.y[0])

  def abort_reason(self, direction) -> str:
    """Why an automatic lane change in progress must stop before crossing ('' = keep going)."""
    # KOVA kova_teslasettingsimpl_1212 2부: on the Tesla also not once within TESLA_NEAR_LINE (tesla_near). KOVA 2부: 테슬라 선 0.5 m 문
    if self.active_dir == LaneChangeDirection.none or self.crossed or self.tesla_near:
      return ""
    CS = self.CS
    if self.active_auto:
      # disengaging cancels it, except by the cruise MAIN off: a lane change already started then is finished (janpoo
      # 2026-12-01 00:52, decision 2 A)
      if not self.engaged and self.main_on:
        return "not_engaged"
      if CS.brakePressed:
        return "brake"
    if self.opposite_steer_held():
      return "opposite_steer"
    if self.tap_now and self.tap_side != _side(self.active_dir):
      # KOVA kova_blinkcancel_1209 (janpoo 12/09 19:52 취소 로직, 23:24 ①A·②A·③A): a cancel press the other way before
      # crossing cancels and steers back as steering the other way does (the same window); the same way goes on
      # KOVA: 선 넘기 전 반대쪽 취소 누름 = 반대 핸들처럼 취소·원래 차로, 같은 쪽은 계속.
      return "opposite_stalk"
    for report in self.reports(direction):
      if report.source == BlindSpotSource.name and not report.available:
        if self.active_auto:
          return "blindspot_stale"
        continue
      if report.available and report.occupied:
        # the driver keeps steering into it: the driver wins, openpilot does not steer against the driver
        return "" if self.driver_pushes(direction) else report.source
    return ""

  def begin_return(self) -> None:
    self.returning = True
    self.assist_out = 0.0  # the return takes over the curvature
    self.return_dir = self.active_dir
    self.return_frames = 0
    self.centred_frames = 0
    self.return_out = None
    self.plan = None
    self.path = ReturnPath.start(self.model)
    self.return_urgent = self.rear_car_fast(self.return_dir)

  def rear_car_fast(self, direction) -> bool:
    """A car from behind on that side comes far too fast for the normal return (RearCellSource.fast)."""
    return direction != LaneChangeDirection.none and self.rear_cells.fast(_side(direction))

  def return_profile(self) -> ReturnProfile:
    return RETURN_PROFILES["urgent" if self.return_urgent else "normal"]

  def stopped(self) -> None:
    """DesireHelper dropped the lane change (lateral control paused or off, time limit): an automatic lane change
    that has not crossed goes back to the original lane once lateral control runs again (one started by the nudge
    does not)."""
    # KOVA kova_teslasettingsimpl_1212 2부b (janpoo 12/12 16:12:31 '2.B'): on the Tesla only while the near-line gate is open
    # KOVA 2부b: 테슬라는 선 0.5 m 문이 열려 있을 때만 원래 차로로
    if self.active_dir != LaneChangeDirection.none and not self.crossed and not self.tesla_near and self.active_auto:
      self.begin_return()
    self.finished()
    self.assist_out = 0.0  # lateral control paused or off: nothing to ramp out
    self.end_settle("stopped")  # kova_lcsettle_1204: lateral control off ends the new-lane settle
    self.end_hold("stopped")  # kova_lcfix_1206

  def finished(self) -> None:
    # kova_lcsettle_1204: a lane change that crossed may still start the new-lane settle SETTLE_WINDOW_S after it ends
    if self.crossed and self.settle_dir != LaneChangeDirection.none and not self.settling and self.settle_window is None:
      self.settle_window = SETTLE_WINDOW_FRAMES
    self.active_dir = LaneChangeDirection.none
    self.active_auto = False
    self.crossed = False
    self.tesla_near = False  # KOVA kova_teslasettingsimpl_1212 2부
    self.prev_offset = None

  def reset(self) -> None:
    self.finished()
    self.assist_out = 0.0
    self.returning = False
    self.return_dir = LaneChangeDirection.none
    self.return_urgent = False
    self.path = None
    self.plan = None
    self.return_out = None
    self.end_settle("reset")

  # ---- progress
  def track_crossing(self, model) -> None:
    # KOVA kova_teslasettingsimpl_1212 2부: the Tesla near-line gate, once the car centre is within TESLA_NEAR_LINE of the target-side line
    # (this frame, before abort_reason) until the lane change ends. KOVA 2부: 테슬라 — 그쪽 선 0.5 m 안에 한 번 들면 취소 문 닫힘
    if self.tesla_bsm:
      distance = self.line_distance(self.active_dir)
      if distance is not None and distance <= TESLA_NEAR_LINE:
        self.tesla_near = True
    offset = lane_centre_offset(model)
    if offset is None:
      return
    towards = -1.0 if self.active_dir == LaneChangeDirection.left else 1.0  # target lane side, right positive
    # moving towards the target lane pushes the current-lane centre away from it; it jumps back by about a lane
    # width when the car crosses the line and the model relabels the lines
    jumped = self.prev_offset is not None and (offset - self.prev_offset) * towards > CROSSED_JUMP
    # the line between the original and the target lane, before the model relabels: CROSSED_PAST behind the car centre
    line = model.laneLines[2 if towards > 0 else 1]
    past = len(line.y) > 0 and float(line.y[0]) * towards < -CROSSED_PAST
    if jumped or past or offset * towards > CROSSED_OFFSET:
      if not self.crossed:
        # kova_lcsettle_1204: the new lane is the model's current lane once it has relabelled the lines (the jump, or its
        # centre still ahead toward the target), the lane beyond the crossed line before that (past)
        relabelled = jumped or offset * towards > CROSSED_OFFSET
        self.watch_new_lane(model, (1, 2) if relabelled else ((2, 3) if towards > 0 else (0, 1)))
      self.crossed = True
      if self.active_dir == self.blinker_dir:
        self.blinker_crossed = True  # kova_blinkerresume_1204: this blinker changes no lane again on engaging
    self.prev_offset = offset

  def update_return(self, model, CS) -> None:
    self.return_frames += 1
    if self.rear_car_fast(self.return_dir):
      self.return_urgent = True  # from then on, for the rest of this return
    if self.path is not None:
      curvature = self.car_curvature if self.car_curvature is not None else (self.return_out or 0.0)
      self.path.update(model, self.v_ego, curvature, settled=self.lane_change_prob < RETURN_DONE_PROB)
    # back in the original lane, the model calling it the current lane again, and the model lane change finished
    centred = (self.path is not None and self.path.pair == (1, 2) and abs(self.path.e) < RETURN_DONE_OFFSET and
               self.lane_change_prob < RETURN_DONE_PROB)
    self.centred_frames = self.centred_frames + 1 if centred else 0
    # the driver steers back towards the cancelled side: the driver wins, the return stops pulling
    driver_wins = self.return_dir != LaneChangeDirection.none and self.push_frames[_side(self.return_dir)] == 0
    if self.centred_frames * DT_MDL >= RETURN_DONE_TIME or self.return_frames * DT_MDL > RETURN_TIME_MAX or driver_wins:
      self.reset()

  def return_curvature(self, model, v_ego: float, last: float | None = None) -> float | None:
    """The curvature to send while returning (None otherwise): the ReturnPlan of the return_profile() row from the
    state at the cancel, followed with RETURN_FEEDBACK on the ReturnPath, the change from last (the curvature sent the
    frame before) limited to the row's steering wheel angle rate. A new plan from the state then when the row turns
    urgent."""
    if not self.returning:
      return None
    if self.path is None:
      self.path = ReturnPath.start(model)
      if self.path is None:
        return None
    profile = self.return_profile()
    per_degree = curvature_per_degree(self.vm, v_ego)
    v2 = max(v_ego, 1.0) ** 2
    y, yd = -self.path.e, v_ego * self.path.psi  # the car right of the original lane centre, and its lateral speed
    base = last if last is not None and np.isfinite(last) else (self.car_curvature if self.car_curvature is not None else 0.0)
    # the driver steers back towards the original lane: openpilot follows the car and does not hold it back (2026-11-30
    # drive 000007ba segment 25: the driver pushed left at 160-600 while returning); a new plan from where the driver
    # leaves the car
    back = LaneChangeDirection.left if self.return_dir == LaneChangeDirection.right else LaneChangeDirection.right
    if self.return_dir != LaneChangeDirection.none and self.driver_pushes(back):
      self.plan = None
      curvature = self.car_curvature if self.car_curvature is not None else base
    else:
      if self.plan is None or self.plan_urgent != self.return_urgent:
        self.plan = ReturnPlan(y, yd, v2 * (base - self.path.curvature), v_ego, profile, per_degree)
        self.plan_urgent, self.plan_frame = self.return_urgent, self.return_frames
      # the plan one frame ahead: the curvature sent now acts over the coming frame
      y_ref, yd_ref, ydd_ref = self.plan.at((self.return_frames - self.plan_frame + 1) * DT_MDL)
      accel = ydd_ref - RETURN_FEEDBACK_KP * (y - y_ref) - RETURN_FEEDBACK_KD * (yd - yd_ref)
      curvature = self.path.curvature + float(np.clip(accel, -profile.lat_accel, profile.lat_accel)) / v2
    if last is not None and np.isfinite(last):
      step = profile.rate_deg_s * DT_MDL * per_degree
      curvature = float(np.clip(curvature, last - step, last + step))
    self.return_out = curvature
    return curvature

  # ---- the new-lane settle (kova_lcsettle_1204, module docstring)
  def watch_new_lane(self, model, pair) -> None:
    """At the crossing: follow the new lane (that model laneLines pair now) for the settle."""
    self.end_settle("crossing")
    if self.returning:
      return
    fit = ReturnPath.fit(model, pair)
    if fit is None:
      return
    self.settle_lane = ReturnPath(*fit)
    self.settle_lane.pair = pair
    self.settle_dir = self.active_dir
    self.settle_late = self.start_line is not None and self.start_line < SETTLE_LATE_LINE
    self.settle_window = None
    self.settle_cross_frames = 0
    self.settle_pair_frames = 1 if pair == (1, 2) else 0
    self.settle_lost_frames = 0

  def settle_track(self, model) -> None:
    """The new lane this frame: dead-reckoned from the car curvature and matched to the model lanes (ReturnPath.update)."""
    if self.settle_lane is None:
      return
    curvature = self.car_curvature if self.car_curvature is not None else (self.settle_out if self.settle_out is not None else 0.0)
    self.settle_lane.update(model, self.v_ego, curvature, settled=self.lane_change_prob < RETURN_DONE_PROB)
    if self.settle_lane.pair is None:
      # right after the model relabels the lines its estimate of them moves by up to a few tenths of a metre in a frame
      # (drive 000007d1 20:02:13.37-13.42: 0.5 m): the model's current lane, when the car is between its lines and both are
      # seen, is the new lane then
      lines, probs = model.laneLines, list(getattr(model, "laneLineProbs", []))
      fit = ReturnPath.fit(model, (1, 2))
      if (fit is not None and len(probs) >= 4 and min(float(probs[1]), float(probs[2])) >= SETTLE_LINE_PROB and
          float(lines[1].y[0]) < 0.0 < float(lines[2].y[0])):
        self.settle_lane.pair, (self.settle_lane.e, self.settle_lane.psi, self.settle_lane.curvature) = (1, 2), fit
    self.settle_pair_frames = self.settle_pair_frames + 1 if self.settle_lane.pair == (1, 2) else 0
    self.settle_lost_frames = self.settle_lost_frames + 1 if self.settle_lane.pair is None else 0

  def watch_settle(self, model) -> None:
    """After the crossing, before the settle: start it when (a), (b) or (c) holds (one frame), the driver does not steer
    toward the next lane and the car is not past the far line of the new lane; the watch ends SETTLE_WINDOW_S after the
    lane change, or when the new lane is lost (SETTLE_LOST_S)."""
    if self.settle_cross_frames > 0:
      self.settle_track(model)
    self.settle_cross_frames += 1
    if self.settle_lost_frames > SETTLE_LOST_FRAMES:
      self.end_settle("lost")
      return
    if self.active_dir == LaneChangeDirection.none and self.settle_window is not None:
      self.settle_window -= 1
      if self.settle_window < 0:
        self.end_settle("window")
        return
    if self.returning or self.settle_lane is None:
      return
    reason = self.settle_reason_now(model)
    if reason and not self.settle_driver_pushes():
      self.begin_settle(reason, model)

  def settle_reason_now(self, model) -> str:
    """(a) "path", (b) "past", (c) "late" or "" this frame, with settle_far (m from the new lane centre to its far line).
    kova_lc2lanefix_1207: both lines of the new lane at SETTLE_LINE_PROB or more in a frame within SETTLE_PATH_WAIT_S of the
    crossing mark this lane change (settle_clear), which needs them at SETTLE_DIM_LINE_PROB only from then on; the car within
    SETTLE_FAR_LINE_MARGIN of the far line ends the watch."""
    lane = self.settle_lane
    if lane is None or lane.pair is None:
      return ""
    probs = list(getattr(model, "laneLineProbs", []))
    if len(probs) < 4:
      return ""
    seen = min(float(probs[lane.pair[0]]), float(probs[lane.pair[1]]))
    if seen >= SETTLE_LINE_PROB and self.settle_cross_frames <= SETTLE_PATH_WAIT_FRAMES:
      self.settle_clear = True  # KOVA: 넘은 뒤 0.5초 안에 새 차로 두 선이 0.5 넘게 보임 -> 이 변경은 0.3부터 켬
    if seen < (SETTLE_DIM_LINE_PROB if self.settle_clear else SETTLE_LINE_PROB):
      return ""
    towards = -1.0 if self.settle_dir == LaneChangeDirection.left else 1.0
    line = model.laneLines[lane.pair[0] if towards < 0 else lane.pair[1]]
    if len(line.y) == 0:
      return ""
    far = towards * (float(line.y[0]) - lane.e)
    car = -towards * lane.e  # the car past the new lane centre toward the next lane
    if not np.isfinite(far) or far <= 0.0:
      return ""
    # already past the far line (the driver took it on), or within SETTLE_FAR_LINE_MARGIN of it (kova_lc2lanefix_1207): not
    # this lane any more
    if car >= far - SETTLE_FAR_LINE_MARGIN:
      self.end_settle("past_far_line")
      return ""
    self.settle_far = far
    if self.settle_late:
      return "late"
    past = path_past_line(model, line, towards) if self.settle_pair_frames > SETTLE_PATH_WAIT_FRAMES else None
    if past is not None and past > 0.0:
      return "path"
    if car > SETTLE_PAST_CENTRE and towards * self.v_ego * lane.psi > 0.0:
      return "past"
    return ""

  def settle_driver_pushes(self) -> bool:
    """The driver steers toward the next lane (SETTLE_HAND_*): a push that began after the crossing for more than
    SETTLE_HAND_TIME, one from before it once it goes on more than SETTLE_HAND_CARRY_TIME past the crossing."""
    if self.settle_dir == LaneChangeDirection.none:
      return False
    n = self.hand_frames[_side(self.settle_dir)]
    if n == 0:
      return False
    if n >= self.settle_cross_frames:  # began at or before the crossing
      return self.settle_cross_frames > SETTLE_HAND_CARRY_FRAMES
    return n > SETTLE_HAND_FRAMES

  def begin_settle(self, reason: str, model) -> None:
    """The plan from the car now (offset, lateral speed and acceleration in the new lane) to its centre; the urgent row for
    (c) or when the normal plan comes within SETTLE_URGENT_MARGIN of the far line."""
    lane = self.settle_lane
    v = self.v_ego
    v2 = max(v, 1.0) ** 2
    per_degree = curvature_per_degree(self.vm, v)
    curvature = self.car_curvature
    if curvature is None:
      action = getattr(model, "action", None)
      curvature = float(action.desiredCurvature) if action is not None else 0.0
    y, yd, ydd = -lane.e, v * lane.psi, v2 * (curvature - lane.curvature)
    urgent = reason == "late"
    plan = ReturnPlan(y, yd, ydd, v, RETURN_PROFILES["urgent" if urgent else "normal"], per_degree)
    if not urgent and self.settle_far is not None:
      towards = -1.0 if self.settle_dir == LaneChangeDirection.left else 1.0
      reach = max(towards * plan.at(float(t))[0] for t in np.linspace(0.0, plan.T, 41))
      if self.settle_far - reach < SETTLE_URGENT_MARGIN:
        urgent = True
        plan = ReturnPlan(y, yd, ydd, v, RETURN_PROFILES["urgent"], per_degree)
    self.settling = True
    self.settle_reason, self.settle_urgent = reason, urgent
    self.settle_plan, self.settle_plan_frame = plan, 0
    self.settle_frames = 0
    self.settle_centred_frames = 0
    self.settle_out = None
    self.settle_end = ""

  def update_settle(self, model) -> None:
    """While settling: follow the new lane; hand back to the model as a return does, after RETURN_TIME_MAX at most, at once
    when the driver steers toward the next lane."""
    self.settle_frames += 1
    self.settle_cross_frames += 1
    self.settle_track(model)
    lane = self.settle_lane
    centred = (lane is not None and lane.pair == (1, 2) and abs(lane.e) < RETURN_DONE_OFFSET and
               self.lane_change_prob < RETURN_DONE_PROB)
    self.settle_centred_frames = self.settle_centred_frames + 1 if centred else 0
    lost = self.settle_lost_frames > SETTLE_LOST_FRAMES
    if self.settle_centred_frames * DT_MDL >= RETURN_DONE_TIME or self.settle_frames * DT_MDL > RETURN_TIME_MAX or lost:
      urgent = self.settle_urgent
      self.end_settle("lost" if lost else ("centred" if self.settle_centred_frames * DT_MDL >= RETURN_DONE_TIME else "time"))
      self.settle_join, self.settle_join_urgent = SETTLE_JOIN_FRAMES, urgent
    elif self.settle_driver_pushes():
      # the driver wins: let go at once and follow the car (its own curvature, the wheel where the driver holds it), then
      # over to the model curvature as after a hand-back
      urgent = self.settle_urgent
      self.end_settle("driver")
      self.settle_join, self.settle_join_urgent, self.settle_join_car = SETTLE_JOIN_FRAMES, urgent, True

  def end_settle(self, why: str = "") -> None:
    """Ends the settle and the watch for it (one per lane change)."""
    if self.settling and why:
      self.settle_end = why
    self.settling = False
    self.settle_join = 0
    self.settle_join_car = False
    self.settle_dir = LaneChangeDirection.none
    self.settle_lane = None
    self.settle_late = False
    self.settle_window = None
    self.settle_far = None
    self.settle_plan = None
    self.settle_reason, self.settle_urgent = "", False
    self.settle_out = None
    self.settle_clear = False  # kova_lc2lanefix_1207: the new lane seen at the crossing (settle_reason_now), per lane change

  def settle_curvature(self, model, v_ego: float, last: float | None = None) -> float | None:
    """The curvature to send while settling (None otherwise): the plan from begin_settle followed with RETURN_FEEDBACK on
    the new lane, the change from last limited to the row's steering wheel angle rate, as return_curvature. While the
    driver steers toward the new lane centre it follows the car and plans again from where the driver leaves it. After
    handing back (centred or RETURN_TIME_MAX) it goes over to the model curvature at that rate (SETTLE_JOIN_FRAMES at most)."""
    if self.settle_join > 0 and not self.settling:
      return self.settle_join_curvature(model, v_ego, last)
    if not self.settling or self.settle_lane is None:
      return None
    lane = self.settle_lane
    profile = RETURN_PROFILES["urgent" if self.settle_urgent else "normal"]
    per_degree = curvature_per_degree(self.vm, v_ego)
    v2 = max(v_ego, 1.0) ** 2
    y, yd = -lane.e, v_ego * lane.psi
    base = last if last is not None and np.isfinite(last) else (self.car_curvature if self.car_curvature is not None else 0.0)
    centre_side = LaneChangeDirection.right if self.settle_dir == LaneChangeDirection.left else LaneChangeDirection.left
    if self.driver_pushes(centre_side):
      self.settle_plan = None
      curvature = self.car_curvature if self.car_curvature is not None else base
    else:
      if self.settle_plan is None:
        self.settle_plan = ReturnPlan(y, yd, v2 * (base - lane.curvature), v_ego, profile, per_degree)
        self.settle_plan_frame = self.settle_frames
      y_ref, yd_ref, ydd_ref = self.settle_plan.at((self.settle_frames - self.settle_plan_frame + 1) * DT_MDL)
      accel = ydd_ref - RETURN_FEEDBACK_KP * (y - y_ref) - RETURN_FEEDBACK_KD * (yd - yd_ref)
      curvature = lane.curvature + float(np.clip(accel, -profile.lat_accel, profile.lat_accel)) / v2
    if last is not None and np.isfinite(last):
      step = profile.rate_deg_s * DT_MDL * per_degree
      curvature = float(np.clip(curvature, last - step, last + step))
    self.settle_out = curvature
    return curvature

  def settle_join_curvature(self, model, v_ego: float, last: float | None) -> float | None:
    """Toward the curvature modeld sends without the settle (model.action.desiredCurvature now), at most the row's steering
    wheel angle rate a frame from last; None once there (or without last)."""
    self.settle_join -= 1
    action = getattr(model, "action", None)
    if action is None or last is None or not np.isfinite(last):
      self.settle_join = 0
      return None
    want = float(action.desiredCurvature)
    profile = RETURN_PROFILES["urgent" if self.settle_join_urgent else "normal"]
    step = profile.rate_deg_s * DT_MDL * curvature_per_degree(self.vm, v_ego)
    if self.settle_join_car and self.car_curvature is not None and np.isfinite(self.car_curvature):
      last = self.car_curvature
    self.settle_join_car = False
    curvature = float(np.clip(want, last - step, last + step))
    if abs(curvature - want) < 1e-12 or self.settle_join <= 0:
      self.settle_join = 0
      return None
    return curvature

  def settle_state(self):
    """modelV2.meta.kovaAutoLaneChange of the settle."""
    if self.settle_reason == "path":
      return AutoState.settlePathUrgent if self.settle_urgent else AutoState.settlePath
    if self.settle_reason == "past":
      return AutoState.settlePastUrgent if self.settle_urgent else AutoState.settlePast
    return AutoState.settleLate

  def assist_curvature(self, model, v_ego: float, lane_change_state) -> float:
    """The curvature to add to modelV2.action.desiredCurvature this frame (0.0 none): lane_change_assist while a lane
    change is starting and has not crossed, nothing on the target side blocks and the driver does not steer the other
    way; it changes by ASSIST_RATE_DEG_S at most, in and out (after the crossing it ramps out)."""
    target = 0.0
    direction = self.active_dir
    # KOVA kova_teslasettingsimpl_1212 2부b (janpoo 12/12 16:12:31 '2.B'): on the Tesla not once the near-line gate has closed either
    # KOVA 2부b: 테슬라는 선 0.5 m 문이 닫힌 뒤에도 목표 0(넘은 뒤처럼 빠져나감)
    if (lane_change_state == LaneChangeState.laneChangeStarting and direction != LaneChangeDirection.none and
        not self.crossed and not self.tesla_near and not self.returning and self.CS is not None and model is not None):
      target = lane_change_assist(model, direction, v_ego, float(model.action.desiredCurvature))
      if target != 0.0 and (self.opposite_steer(direction) or
                            any(report.available and report.occupied for report in self.reports(direction))):
        target = 0.0
    step = ASSIST_RATE_DEG_S * DT_MDL * curvature_per_degree(self.vm, v_ego)
    self.assist_out = float(np.clip(target, self.assist_out - step, self.assist_out + step))
    if abs(self.assist_out) < 1e-9:
      self.assist_out = 0.0
    return self.assist_out

  def publish_state(self, lane_change_state):
    """State for modelV2.meta.kovaAutoLaneChange after DesireHelper.update()."""
    self.state = self.display_state(lane_change_state)
    return self.state

  def display_state(self, lane_change_state):
    if self.returning:
      return AutoState.returning
    if self.settling:
      return self.settle_state()
    if lane_change_state != LaneChangeState.preLaneChange:
      return AutoState.none
    waits = (BlindSpotSource.name + "_wait", ModelLaneSource.name + "_wait", RadarTrackSource.name + "_wait",
             RearCellSource.name + "_wait")
    if self.enabled:
      reason = self.block_reason(self.blinker_dir)
      if reason in ("", "delay"):
        return AutoState.pending
      if reason == "nav_edge":
        return AutoState.edgeLane
      if reason in waits:
        return AutoState.waiting
    # 1 and 2: the nudge waits for the side lane as well (an object there shows the stock laneChangeBlocked instead)
    if self.judged() and self.side_reason(self.blinker_dir) in (*waits, "no_blindspot"):
      return AutoState.waiting
    return AutoState.none
