# UP hive follow TeleOps

Current behavior is specified in the final "Second-test rework" section. Earlier sections are retained as historical decisions, not current control instructions.

## Status and safety

Both `Hive Follow RED` and `Hive Follow BLUE` compile against FTC SDK 12.0.0 and Pedro 3.0.2. This is NOT robot-verified. Follow is deliberately locked by `HiveFollowBase.GEOMETRY_VERIFIED = false` and NaN geometry placeholders. Manual driving and all existing mechanism controls remain available. Do not unlock until the measurements below are complete. No autonomous gate or feeding was added. The inherited shooter still starts ON at PLAY, exactly as GamepadAntiDrive does.

## Controls (gamepad1)

- Left stick: unchanged robot-centric translation. Right stick X: unchanged clockwise turn.
- Right bumper: unchanged intake/transfer toggle.
- Left bumper: unchanged outtake toggle and fault-reset behavior.
- Right trigger: unchanged gate and timed feed pause, including while following.
- Hold A: follow the selected UP cell. Release immediately returns manual control.
- Any of the four stick axes above 0.10 cancels follow. Release A before re-engaging, so centering a stick cannot unexpectedly resume a route.
- Dpad up: FAR override. Dpad down: AUDIENCE override. Dpad left: AUTO.
- Y rising edge, with A released and drive sticks neutral: reset localization to the documented staging pose. Use ONLY while physically parked at that mark. It also resets the detector latch.
- Unknown cell, missing camera, stale camera in AUTO, invalid pose, bad geometry, blocked route, or a 20 second segment timeout: no follow motion. Telemetry gives the reason. A timeout/follower fault requires restarting the OpMode.

Staging coordinates refer to the CONFIGURED TRACKING POINT, not the camera or bumper: RED (59.25, 20, 90 degrees), BLUE (84.75, 124, 270 degrees). These are deliberately chosen symmetric staging marks in front of the respective hive, not inherited autonomous start marks. They need tape-measure verification. BLUE is RED rotated 180 degrees around field center. Do not re-zero anywhere else.

## Coordinates and source evidence

Sigmaz `hive-cell-detector` commit `29f0410de08cf60219c3e93099b68c98ceccf80f`:
- `commands/field/FieldConstants.java:3-10`: Pedro origin audience-left, red low X, audience low Y. FTC-centered transform is x_p = y_f + 72, y_p = 72 - x_f. That transform is NOT reapplied to already-Pedro values.
- `field_sim/data/field_model/SCHEMA.md:5-10`: same Pedro frame; CAD field conversion is x_p = x_cad_in + 72, y_p = y_cad_in + 72.
- Sigmaz `mvp-1208`, commit `43d116c8f8c2ff52ddf969876187d94553fb3b5c`, `robot/RobotSettings.java:221-223`: red start (59.26, 8.5, 90). `commands/autonomous/PreloadLeavePark.java:33-38`: blue uses (144-x, 144-y, heading+pi).
- This repo `AutoShootPark.java:48-52`: explicitly Pedro start (56,8,90), endpoint (9,97,180). This is consistent with the red audience-side start and red low-X loading zone, not a rotated or mirrored frame. Identity is isolated in `FieldConstants.sigmazToPedro` and tested. This is code evidence, not a surveyed physical frame verification.

Local manual: `maxbot/research/beeyonce/limelight_1202/sources/manual/arena.pdf`, sections 9.6.1 (frame and 43.95 inch pivot), 9.6.2 (hives/cells), 9.9 (3.25 inch 36h11 tags under cells). Source text extracted into the external report directory as `arena.txt`. No invented rule clauses. Collision-clear here means clear of modeled truss and perimeter only, not certification of all competition rules, other robots, flowers, or game pieces.

Field values from Sigmaz FieldConstants: 144 inch field (lines 21-22); hive X 59.25/84.75 and pivot 43.95 (lines 34-37); tilt 30 (lines 44-45); UP opening Y = 72 +/-16.483 (lines 49-55); tag family/size and IDs (lines 60-71). Heights remain the source detector's calculation, about 49.79/35.52 inches; no detector math rewrite. Ty-only fallback remains OFF. Detector latch survives missing tags; stale camera reads suspend AUTO movement but do not erase the answer. A manual override still requires the camera to be configured, per missing-camera fail-safe.

## Dec 12 mount and unresolved tracking point

Read-only CAD root: `/Volumes/extraDisk/MakEMinds/maxbot`.

| Quantity | Value / source |
|---|---|
| Lens CAD position H=0 | (-137.9,-175.5,325.2) mm, `BEEyonce_CAD/shooter_sat/reference/sources/GEOMETRY_v44.md:84-85` |
| Lens pitch | 24 degrees up, same source |
| Lens floor height used | 13.07 in from rounded 332 mm, `.../reference/sources/DESIGN_REVIEW.md:22`, row 11 |
| Height discrepancy | z=325.2 minus floor z=-6 is 331.2 mm, versus rounded review 332 mm. Measure real lens height and riser H before relying on 3D classification. |
| Shooter center plane | x=-134.0 mm, yaw=0, `GEOMETRY_v44.md:34-36`. This newer source supersedes old -134.2 mm and 10.12 degree turret yaw in `research/beeyonce/limelight_1202/LIMELIGHT_STUDY.md:41`. |
| Footprint | 333 x 448 mm, floor z=-6 mm, `LIMELIGHT_STUDY.md:40`; verify current deployed envelope. |
| Physical Pinpoint housing | (-134,-52) mm, `research/beeyonce/fix_pack/pinpoint_mount/REPORT.md:17`; NOT sufficient evidence of configured odometry tracking origin. |
| Drive axle Y midpoint | (-238.411-61.589)/2 = -150 mm, `research/beeyonce/assembly_guide/ASSEMBLY_GUIDE.md:477`. Does not prove the software tracking point. |
| Configured pod offsets | x=0.13948670522434506 in, y=-5.206113800289125 in, `pedro/Constants.java:32-40`. No verified corresponding pod contact coordinates in the same Dec 12 CAD frame were found. |

`TRACKING_CAD_X_MM`, `TRACKING_CAD_Y_MM`, `TRACKING_TO_BODY_CENTER_IN` are NaN PLACEHOLDERs. Camera left = (trackingX +137.9)/25.4, camera forward = (trackingY +175.5)/25.4. Shooter left = (trackingX +134.0)/25.4. +left is opposite CAD +X because robot forward is CAD -Y. No silently assumed center offset. These formulas cannot yield usable numeric offsets until the configured tracking point is measured.

Shot heading uses atan2(targetY-robotY,targetX-robotX) - asin(shooterLeft/range), so the offset shot ray passes through the opening. Zero fixed forward shooter yaw is required by the current implementation. A nonzero yaw or movable turret requires an explicit aiming-model extension, not merely unlocking a flag. Camera XY offsets are exposed but not used for tag height, which needs only height and pitch. Moving-tag translation correction is now available using the state-specific map described under Relocalization, not a fixed Limelight global pose.

## Shooting zone and truss planner

`SHOT_DISTANCE_IN=40` is a clearly marked PLACEHOLDER: AutoShootPark's center-to-audience-opening XY distance is hypot(59.25-56,55.517-8), about 47.63 inches, but shot origin, mount, and tracking reference are not proven. Treating that as a calibrated muzzle distance would be misleading. Forty inches is an initial staging-distance design choice, NOT a scoring claim. Candidate bearings -15, 0, +15 degrees on the outward side of the opening are tested and nearest reachable candidate selected. The opposite side of an opening is never selected. These are discrete ideal poses, not a calibrated ballistic solution.

`field_sim/web/data/colliders.json` in the same Sigmaz branch has four post boxes and two low rails. Their union bounds are X [47.27,96.73], Y [52.52,91.48]. Both rails are included. A conservative single whole-truss rectangle refuses all driving through the structure, even where the real robot might fit. Inflate by hypot(333,448)/25.4/2 + tracking-to-body-center radial offset + 3 inch margin. Walls use CAD inner bounds [1.326,142.674] similarly inset. Routes are straight if clear, otherwise one or two corner waypoints 0.5 inches outside the inflated rectangle. Every segment is checked analytically; starts inside obstacles/boundaries are refused. Separate Pedro line segments avoid a smoothed curve cutting across a corner. Heading-only motion uses the same circular clearance envelope. Tracking errors can still cause collision; these are not live obstacle sensors.

## Measurement and tuning inventory

1. `RobotGeometry.TRACKING_CAD_X_MM/Y_MM`: identify the tracking point implied by pod offsets using measured pod contact coordinates and axes. Validate by rotating in place and checking that the reference point does not translate. Do not substitute the Pinpoint enclosure center.
2. `TRACKING_TO_BODY_CENTER_IN`, WIDTH_IN=333/25.4, LENGTH_IN=448/25.4: measure full current robot envelope, including mechanisms, and the tracking point's radial displacement from its center. Recompute conservatively for any extension. NaN means follow cannot run.
3. Shooter CAD X=-134.0, SHOT_YAW_RAD=0: confirm shot plane and locked forward yaw using a straightedge. Confirm camera CAD X/Y, 13.07 inch lens height, 24 degree pitch with tape and inclinometer at actual H. Camera roll is assumed zero by the ported detector.
4. PIPELINE=0 is a PLACEHOLDER and hardware name `limelight` is unconfirmed. Set 36h11, tag size 3.25 inches, Full 3D and all IDs 30-45. Check both alliances and all four tag clusters. MAX_STALENESS_MS=250 is a tunable freshness threshold.
5. Detector source PLACEHOLDER tunings: MIN_SEPARATION_IN=7, SINGLE_CLUSTER_BAND_IN=4, DEBOUNCE_FRAMES=5, disabled ty-only threshold MIN_SEPARATION_TY_DEG=5. Check recorded heights at known UP/DOWN states over the desired distances. TAG_ARM_OFFSET_IN=14.27 and TAG_DROP_IN=1.50 are source CAD geometry, not camera calibrations. Do not enable ALLOW_TY_ONLY without real field evidence.
6. SHOT_DISTANCE_IN=40 PLACEHOLDER: use manual shots at unchanged 2300 RPM, measure scoring range and set the target distance. Candidate angles +/-15 degrees are design choices to validate for entry angle. TOLERANCE_IN=2 is a tuning choice, not known shot dispersion.
7. Staging constants above: mark tracking point and heading on tiles for both alliances. Validate identity field transform against truss and field wall measurements before setting GEOMETRY_VERIFIED=true.
8. MARGIN_IN=3, corner clearance=0.5, WAYPOINT_TOLERANCE_IN=0.25: verify segment tracking error stays comfortably within margin, especially corner transitions. The half-diagonal does not compensate for unmeasured extensions or offset.
9. FOLLOW_POWER_CAP=0.20, hard upper clamp=0.35: start lower, e.g. 0.10. Cap is applied before Pedro hardware writes. It is motor-power limiting, not a guaranteed inches/second bound. STICK_DEADBAND=0.10, HEADING_P=0.8, heading tolerance=2 degrees, PATH_TIMEOUT_S=20 are untested control choices. Verify turn sign and cancellation with wheels off the ground.
10. Existing GamepadAntiDrive mechanism constants, directions, fault cutoff, gate timing and shooter F/P remain unchanged. Existing unconfirmed shooterB/gate directions remain the owner's responsibility, not silently revalidated here.

## First run

1. Keep follow locked. Lift all wheels, clear shooter, remove game pieces, keep people clear. Remember PLAY starts the shooter; toggle it off immediately if not testing it. Check normal controls and stop behavior first.
2. Confirm missing Limelight config gives normal manual control and explanatory telemetry. Configure camera, check IDs/3D heights, debounce, FAR/AUDIENCE/AUTO controls without driving.
3. Resolve all geometry placeholders and verify the frame, fixed shooter direction, footprint and staging marks. Set a low cap. Only then unlock GEOMETRY_VERIFIED.
4. Wheels still lifted: verify A release and each stick cancels immediately and requires A release before resuming. Confirm Y only at the marked staging spot, heading correction direction, and no automatic gate/feed changes.
5. On an empty field, no game pieces, short clear path first. Then cautiously test routes around each side of the conservative truss envelope, a cell change, stale camera, UNKNOWN, blocked start and timeout. Keep a driver ready to release A.
6. Calibrate shots manually. Do not infer scoring readiness from compilation or unit tests.

Not verified: robot motion, hardware configuration, tracking origin, actual envelope, dynamic obstacle avoidance, ballistic success, Limelight pipeline/firmware, real stopping distance, localization drift, or competition-rule compliance beyond the cited geometry. No robot, Control Hub, adb device, nano, or aiserver was accessed.

## Relocalization

`HiveFollowBase.RELOCALIZE_ENABLED=true` enables translation-only correction from raw Limelight camera-space tag positions in inches. Pinpoint heading is preserved. `TagMap` contains both tip states for IDs 30-45 from Sigmaz commit `29f0410`. Only our alliance's hive is used because the other hive can tip independently. The detector latch or dpad override chooses the UP cell; UNKNOWN refuses correction. A fixed MegaTag/botpose map is not used.

Camera axes are right/down/forward, with 24 degree upward pitch and zero roll. The camera offset from the robot centre is 0.154 in left, 1.004 in forward and 13.07 in high (using the existing mount constants). Pedro heading is CCW from +x; at heading zero, robot forward is +x and left is +y.

Tunables in `Relocalizer`: `MIN_TAGS=2` distinct IDs, `MAX_SPREAD_IN=3` maximum distance of any per-tag estimate from the coordinate-wise median, `HEIGHT_TOLERANCE_IN=3` for every tag, `MAX_JUMP_IN=24`, `STABLE_FRAMES=3` distinct exposures agreeing pairwise within `STABLE_DISTANCE_IN=2`, `MAX_SPEED_IN_S=1`, and `MAX_TURN_RAD_S=5 degrees/s`. Corrections must lie in [0,144] on both axes. Speed and turn rate are measured from odometry samples. Stale frames, invalid 3D data, wrong heights, motion and active following/holding prevent application. A correction clears the target so planning uses the corrected pose. Vision exceptions do not disable driving. `Reloc` reports a fix and moved distance or the current refusal/stability status.

On the robot, park the robot centre at a taped known spot with independently checked heading, release A, select the actual UP cell, and compare the `Reloc` fix and `Hive pose` with the tape measure. Repeat for both tip states and alliances, then deliberately select the wrong state and verify the height refusal. Confirm motion and following suppress corrections before trying a route. Real-field sticker placement, optical calibration and runtime integration are unverified; nothing in this change ran on a robot. Disable `RELOCALIZE_ENABLED` if surveyed positions disagree.

## Owner decisions (2026-12-19)

- Limelight lens height (332 mm, 13.07 in) and tilt (24 deg up) confirmed by the owner.
- Every offset is measured from the actual centre of the robot (owner). In CAD: x -134.0 (centre line between the
  inner panels), y -150.0 (midpoint of the front and rear wheel axles). Set in `hive/RobotGeometry.java`.
  From that centre: shooter 0 in sideways; Limelight lens 0.15 in left, 1.00 in forward, 13.07 in up.
- Odometry pods: `pedro/Constants.java` is unchanged (x 0.139 in, y -5.206 in, from the rotation tuner, so the pose is
  already the centre of rotation). The CAD does not draw the pod wheels, so these could not be cross-checked. To check on
  the robot: turn it 10 full turns on the spot by hand and confirm the reported x and y stay within about 1 in.
- Follow is now ON (`HiveFollowBase.GEOMETRY_VERIFIED = true`) at a 20 percent power cap. Set it false to lock it off.
- Shooting pose = the autonomous shot pose (owner: "it works"): red AUDIENCE cell (56, 8) facing 90 deg; red FAR
  cell (56, 136) facing 270; blue FAR (88, 136) facing 270; blue AUDIENCE (88, 8) facing 90. Only the first is
  proven on the robot; the other three are its mirror images. In the zone, follow holds that exact heading.
- Start pose = where the autos END (owner): red (9, 97) facing 180 deg; blue is the 180 deg rotation, (135, 47) facing 0. Y re-zeroes there.
- Walls: the robot centre may come within 7.5 in of a wall (the autos already sit at 8). The truss keep-out still
  uses the half diagonal plus 3 in.
- Deploy over robot Wi-Fi: `FTC_REPO=/Volumes/extraDisk/MakEMinds/makeminds-meer-new ftcBuild` (ftcBuild alone builds Sigmaz).

## After-auto start and vision fallback (2026-12-19, after the first robot test)

First robot test: everything read UNKNOWN and follow refused to drive, because follow required the Limelight and a
detected cell. Changed so odometry is always enough:
- Start pose: `AutoShootPark` and `AutoSimpleRed` save their odometry pose every loop (`PoseStorage`). The TeleOp starts
  from that pose if it is under 5 minutes old (the robot app must not be restarted in between), else from the nominal
  auto end point (9, 97, 180) / blue (135, 47, 0). The "Start pose" telemetry line says which one was used.
- UP cell: dpad override, else what the Limelight latched, else `DEFAULT_CELL` (AUDIENCE, the proven shot).
- A missing or stale Limelight no longer blocks follow. The "Limelight" line says whether it was found in the config.
- The Limelight still corrects x/y when it has a good fix (needs a real cell reading or a dpad override).

## Speed and heading lock (2026-12-19, second robot run)

- Follow power cap raised from 0.20 to 0.85 (`FOLLOW_POWER_CAP`, hard limit 1.0). Intermediate waypoint tolerance 1.5 in.
- Heading lock (shoot while moving): hold LEFT TRIGGER, or hold A and move the left stick. The driver keeps forward/back
  and strafe; the robot turns to face the last known UP cell (dpad override, else Limelight latch, else AUDIENCE).
  It aims along the proven shot line, so at the shot spot it equals the auto's heading. No lead for robot motion yet.
- Hold A with the sticks still: drive to the shot spot as before. The turn stick always gives full manual control.
- Tunables: `AIM_P` 1.6, `AIM_KS` 0.05, `AIM_TURN_CAP` 0.7, `HEADING_P` 1.6. If it oscillates, lower `AIM_P`; if it
  stops short of the target heading, raise `AIM_KS`. If it turns AWAY from the hive, the odometry heading is wrong.
- Limelight config name confirmed by the owner: `limelight` (Ethernet, 172.29.0.28).

## Second-test rework (2026-12-19, current behavior)

### Controls and automatic swap

LEFT TRIGGER above 0.5 is the only assist control. With translation sticks neutral it paths to the selected shot pose. Moving the left stick gives driver translation with heading lock and velocity lead. Right turn stick beyond 0.10 gives manual driving until the trigger is released, even if the turn stick is centered again. A has no function. Dpad up/down/left select FAR/AUDIENCE/AUTO. Y still resets to the nominal auto end pose with neutral sticks, now requiring the trigger released. Gate and feed remain exclusively driver controlled.

A new TAGS or TIP INFERRED latch, or dpad override, immediately changes the aim and replaces an active route on the next loop. FAR uses the far-wall shot and AUDIENCE the audience-wall shot. Default remains AUDIENCE. A missing camera does not block odometry-based assist.

### Tag-only full pose recovery (2026-12-19)

This section supersedes the heading-dependent angle scoring and maximum-jump refusal below. Each height-intersected ray becomes a robot forward/left vector including the camera offset. A no-scale 2D least-squares rigid fit solves field x, y and CCW heading together, with at least two distinct tags. The score is RMS field residual only, independent of odometry. The two hypotheses retain facing and positive-intersection checks and the 2 inch winning margin, three-distinct-frame latch and tip inference.

`TagAngles.PITCH_TRIM_ENABLED=true` searches [-3,+3] degrees in 0.25 degree steps only when two tag heights are observed. Single-height observations keep the configured pitch. `HiveCellDetector.CAMERA_PITCH_DEG` remains 24. Telemetry reports both fits, RMS, heading and trim, including a facing rejection when a fit is geometrically invalid.

Within 24 inches and `HEADING_TRUST_DEG=10` of odometry, apply x/y only and retain Pinpoint heading after `STABLE_FRAMES=3`. Beyond either threshold, a full pose reset requires at least three tags, `FULL_RESET_BASELINE_IN=8`, `FULL_RESET_RMS_IN=2.5` and `FULL_RESET_FRAMES=6` distinct agreeing exposures. Pairwise stability requires positions within 2 inches and headings within 10 degrees. Motion, active following/holding, stale frames and outside-field positions still refuse fixes. Every applied fix clears the route. Telemetry says `FULL RESET from tags` with position and heading jumps, or reports the refusal/stability reason.

Recorded RED pipeline-8 frame: 36 (tx=0.1, ty=11.3), 33 (-6.7,-8.4), 32 (-3.9,-8.4), 30 (3.0,-8.4), in degrees. Even with odometry (9,97,180 degrees), AUDIENCE fits (62.26,8.47,90.27 degrees), trim +1.25 degrees, RMS 0.07 inches and baseline 26.39 inches. FAR fails facing. `TagPoseTest` checks this frame and full-reset debounce, synthetic both-alliance/both-state heading recovery, preservation of trusted heading, and short two-tag baseline refusal. Physical calibration and full-heading reset behavior on the robot remain unverified.

### Historical heading-dependent tag-angle solution

The primary detector needs only tag ID, tx and ty, not Full 3D. Camera ray is (tan(tx), tan(ty), 1) with image-up positive. Rotate by the 24 degree upward pitch, intersect the state-specific tag height above the 13.07 inch lens, then subtract the rotated camera offset to recover robot x/y. Heading always comes from Pinpoint. Both state hypotheses must have positive ray scale and every alliance tag must face the camera. Tag normals are (0,-0.5,-0.866) for AUDIENCE and (0,+0.5,-0.866) for FAR. Other-alliance IDs are ignored.

Score = maximum distance of per-tag solutions from their coordinate-wise median + median distance from odometry. The winner must beat the other by SCORE_MARGIN_IN=2, unless the other is impossible. DEBOUNCE_FRAMES=3 distinct exposures latch it. FACING_MARGIN_IN=0.1 is a normal-dot-vector margin. The old 3D detector and tests remain; its latch is a secondary input only before an angle latch exists. Optional 3D retrieval failure cannot suppress angle observations.

Relocalization uses the winning angle hypothesis only after it agrees with the latched cell. Existing minimum two distinct tags, 3 inch spread, 24 inch maximum jump, three stable exposures within 2 inches, maximum 1 in/s and 5 deg/s, in-field and not-following/holding gates remain. Dpad overrides change aim, not the measured hypothesis used for translation fixes.

TIP_INFERENCE_ENABLED=true: after actual tags supporting the latch were seen, all alliance tags missing for TIP_INFER_S=0.6 seconds can flip the latch once. At least two tags must remain geometrically expected within the 54.5 x 42 degree view, inset by FOV_MARGIN_DEG=3, within MAX_VIEW_RANGE_IN=90 (3D camera range), and facing the camera. Duplicate exposures do not advance the timer. Stale/missing camera frames or losing expected visibility disarm inference until a fresh supporting sighting. A new sighting is required before another inferred flip. **Risk: another robot or object blocking all tags can cause a false tip inference.** Disable TIP_INFERENCE_ENABLED if this occurs.

Telemetry includes camera presence/freshness, IDs and tx/ty, both hypothesis reasons and winning state, latch source, secondary detector state and localization refusal/stability/fix.

### Curves and speed

FOLLOW_POWER_CAP=1.0. Truss union is inflated by robot half diagonal + TRACKING_TO_BODY_CENTER_IN (0.25) + MARGIN_IN=1.0, exactly. Walls retain WALL_MIN_CENTER_IN=7.5. This is not dynamic obstacle avoidance.

A direct clear route remains a line. Otherwise the existing shortest corner polyline supplies quadratic/cubic control points. Search outward X/Y corner pushes independently from 0 through MAX_PUSH_IN=120 in PUSH_STEP_IN=1 increments; choose the shortest sampled clear curve in this search. Control points may lie outside the walls, but the actual curve must not. SAMPLES=400 (hard minimum 200) checks all samples and connecting chords against the same inflated truss and walls. If no curve is clear, use the validated straight-leg route; invalid polylines return no route. This search is not a claim of globally optimal path length. All eight combinations of both auto ends and four shot poses produced continuous clear curves in tests, also checked at 2001 points.

Pedro 3.0.2 supports Paths.curve(Pose...) and arbitrary order with at least three controls including endpoints. Current routes use degree two or three. Path.heading(Interpolator.geometric(...)) faces the aim point throughout the path with live velocity lead, rather than just interpolating endpoint headings. Path.facingPoint exists but has a fixed point and cannot incorporate live lead. Invalid pose, actual pose inside keep-out/walls, driver takeover and timeout remain enforced. Timeout is PATH_TIMEOUT_S (20) + curve length * PATH_SECONDS_PER_IN (0.15), per trip or fallback segment. Sampled clearance is not a guarantee of physical tracking clearance at full power.

### Moving-shot model and calibration

ShotPhysics uses GRAVITY_IN_S2=386.09, CALIBRATION_DISTANCE_IN=47.517, CALIBRATION_RPM=2300, TARGET_HEIGHT_IN=(53.47+65.59)/2=59.53. Exit speed is proportional to RPM, calibrated using the fixed-angle projectile equation at the proven distance. rpmFor(47.517) returns exactly 2300. MIN_RPM_RATIO=0.8 and MAX_RPM_RATIO=1.3 clamp output to 1840..2990 RPM; invalid/unreachable geometry returns finite nominal 2300 with a TOO CLOSE hint.

CAD GEOMETRY_v44.md explicitly states the hood ends at +30 degrees and its forward exit tangent is 60 degrees. LAUNCH_ANGLE_DEG=60 is therefore CAD-derived, not an invented angle PLACEHOLDER. LAUNCH_HEIGHT_IN=(250.6+6+((48+101.81)/2)*sin(30 degrees))/25.4, about 11.58 inches, estimates the compressed ball centre at the arc exit with riser H=0 and slide=0. Wheel axis and floor alone would underestimate release height; first flywheel touch (ball centre z=182 mm) is not release. **The compressed-centre assumption, actual hood slide, riser setting and release angle must be measured/tuned on the robot.** Air drag, compression changes, spin and vertical robot velocity are not modeled.

Pedro Localizer.velocity supplies Pinpoint field vx/vy in inches per second. Lead subtracts velocity times horizontal flight time from the aim point and iterates twice. Flight time uses the actual clamped commanded speed. Lead applies to driver translation lock, path heading and final heading hold. DYNAMIC_RPM=true enables range RPM only while LEFT TRIGGER is held; release or false returns exactly 2300. The only base-class mechanism change is protected shootRpm() in the existing P+F expression and target telemetry. No gate or feeding automation was added.

Telemetry shows effective range, time, angular lead, actual RPM target and READY/TOO CLOSE/TOO FAR. READY means only that the ideal model is inside the RPM clamp, not that the flywheel is at speed, a trajectory is unobstructed, or a shot will score. Shooting toward the hive during travel around a truss is not guaranteed clear.

### Tuning and verification

New tuning values are all listed above. Existing PIPELINE=0 remains a pipeline configuration PLACEHOLDER; existing secondary 3D thresholds remain PLACEHOLDERs. No new unsupported launch-angle placeholder was needed. First verify tx/ty signs and state/pose telemetry while stationary, then trigger release/turn takeover and mirrored shots with a clear field. Treat the one-inch margin and full power as requiring physical tracking checks. Only the red audience shot is proven by prior owner feedback.

Mac-local JUnit and debug assembly passed. No robot, Control Hub, adb device or remote host was accessed. No autos, Pedro constants or Gradle files were edited.

## Trigger swap, auto shot, speed profile, intake (2026-12-19, third robot run)

- RIGHT TRIGGER (hold): drive to the shot spot, aim, and shoot by itself once it is on the spot, aimed within 2 deg and
  the flywheel is within 75 RPM of target (`AUTO_SHOOT_AT_SPOT`, `AUTO_SHOOT_RPM_TOLERANCE`). With the left stick moved
  it is the heading lock instead (no automatic shot while driving).
- LEFT TRIGGER: open the gate and feed immediately, whatever the robot is doing.
- Speed: beyond `BOOST_DISTANCE_IN` (30 in) from the target the follower's output is scaled up to full power; inside,
  the power limit eases off exponentially, `SLOWDOWN_MIN + (1 - SLOWDOWN_MIN) * (1 - exp(-distance / SLOWDOWN_TAU_IN))`
  (0.30, 15 in). If it overshoots the spot raise `BOOST_DISTANCE_IN` or lower `SLOWDOWN_TAU_IN`; if it crawls in, lower `SLOWDOWN_MIN`'s partner tau.
- Intake and transfer run at 75 percent (`GamepadAntiDrive.INTAKE_IDLE_SCALE`) and at full power only while the gate
  is open. This also applies to the plain GamepadAntiDrive TeleOp. The autos are unchanged.
- The curve drive and tag relocalization worked on the robot in this run; the tip swap was not reached (battery).

## Stall fix (2026-12-19)

Owner report: with the assist trigger held the robot sometimes sat still until buttons were pressed. Three code paths
could do that and are changed: (1) a pose just inside the truss margin or past the wall limit made planning refuse;
it now backs straight out first (`ESCAPE`), and only refuses if the pose is inside the truss itself; (2) when the
follower ended a few inches short the code stopped and replanned forever; it now closes the gap with a proportional
drive (`FINAL APPROACH`) when the straight line is short and clear; (3) a brushed or drifting turn stick latched the
assist off until the trigger was released; the takeover deadband is now 0.25. Which of these happened on the robot is
not known: read the "Follow" line if it stalls again.

## Loop freeze fix (2026-12-19, fourth robot run)

Owner report: holding the right trigger moved nothing, stopped manual driving and the manual shot, and the battery
sagged from 13.5 V to 10 V (12.9 V again once the OpMode stopped). Most likely cause, measured on the Mac, not on the
hub: the curve search tried 14,641 control-point pushes with 400 samples each, about 110 ms on an M3 and so probably
seconds on the Control Hub, and it could be re-run every loop. While it ran, nothing in the loop was serviced and the
flywheel stayed at its last commanded power. Now: 121 pushes, 120 samples, a 60 ms budget (about 2 ms on the Mac),
planning at most once per 0.3 s, and an "Assist loop" telemetry line with the worst recent loop time and the last
planning time. If "recent worst" is above about 100 ms on the robot, tell the agent.

## Battery saving, lane under the hive, steadier cell detection (2026-12-19, fifth robot run)

- Flywheel idles at 55 percent of shot speed (`IDLE_RPM_SCALE`) unless a trigger is held or the robot is within
  36 in of its shot spot (`NEAR_SHOT_IN`). Expect a short spin-up when a trigger is pressed far from the spot.
- Assisted driving tops out at 75 percent power (`FOLLOW_POWER_CAP`). Manual stick driving is not limited.
- The planner may now drive through the lane under the hive between the corner posts (`TrussAvoid.CENTER_LANE_ENABLED`):
  robot centre x between about 65.8 and 78.2, entering from the audience or far side. The side rails still block
  crossing left to right. Audience spot to far spot is about 131 in this way instead of about 143 in around.
- UP cell: 6 agreeing frames before the latch changes (was 3); a tip is only inferred while the robot is nearly still
  (under 4 in/s and 20 deg/s) and after 1.0 s without tags (was 0.6 s, moving or not).
- Curve search: smallest push first, first clear curve wins, 80 ms budget.

## Close-range tag guard and shot speed (2026-12-19, sixth robot run)

- Owner report: the robot shuttled back and forth right under the lowered cell's tags. Cause in the code: close-up,
  steep views were solved as the wrong cell, the target flipped to the other side, and the new lane under the hive
  took it straight back under the tags. Now: tags seen steeper than 40 deg above level (`MAX_ELEVATION_DEG`, pitch + ty)
  are not used at all; the tag spacing must match the assumed height within 18 percent (`SCALE_TOLERANCE`), which is a
  range estimate that does not depend on the height guess; and vision is ignored while odometry is inside the truss box.
- Flywheel: exactly 2300 RPM as soon as either trigger is held or the robot is within 48 in of its shot spot. The
  distance-based speed is used only in the heading lock while driving. Automatic shot fires when the flywheel is
  between 120 below and 360 above target (the speed loop settles about 60 above on the robot).
- New "Shoot" telemetry line: left trigger state, automatic shot readiness, flywheel speed and why it is at that speed.

## Auto shot latch and side rule (2026-12-19, seventh robot run)

- Owner report: the automatic shot did not open the gate. The shot condition was re-checked every loop, so the gate
  closed again as soon as the flywheel dipped or the heading twitched, and never got past its 0.5 s opening pause.
  Now the shot latches for 2.5 s (`AUTO_SHOOT_HOLD_S`) once lined up within 4 deg (`AUTO_SHOOT_HEADING_DEG`) and at
  speed, and ends when the right trigger is released. The in-zone turn has a small constant push (`ZONE_TURN_KS`).
- Owner report: up and down still confused sometimes. New rule: a tag sighting only counts if it matches the half of
  the field odometry says the robot is on (audience half means AUDIENCE up, far half means FAR up), unless the fix is
  strong (3+ tags at two heights, RMS under 2.5 in), which is the lost-odometry case. Tip inference now waits 1.5 s, and
  an inferred tip that is not confirmed by tags once the robot reaches the other side flips back by the same rule.
