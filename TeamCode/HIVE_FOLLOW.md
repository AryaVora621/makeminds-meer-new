# UP hive follow TeleOps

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
