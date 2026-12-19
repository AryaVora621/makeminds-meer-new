# Notes for AI agents working in this repo

## Branches waiting for review

### `arya-hive-follow` (2026-12-19, not merged, never run on a robot)
Adds two TeleOps, "Hive Follow RED" and "Hive Follow BLUE", built on `GamepadAntiDrive`:
- Limelight reads the AprilTags under our hive cells (red 30 to 37, blue 38 to 45) and decides which cell is raised; dpad overrides it.
- Holding A plans a path with Pedro to a shooting spot for the raised cell, going around the hive truss, then holds heading. Any stick input or releasing A gives control back to the driver. It never opens the gate or feeds.
- Follow is locked off (`HiveFollowBase.GEOMETRY_VERIFIED = false`, three NaN placeholders in `hive/RobotGeometry.java`) until the odometry tracking point is confirmed on the robot.

Review before merging:
1. Read `TeamCode/HIVE_FOLLOW.md` (controls, every constant to measure, first-run checklist, proposed tracking-point values).
2. Check the three hook methods added to `GamepadAntiDrive.java` do not change its behaviour when not overridden.
3. Run `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug` (20 unit tests).
4. Placeholders still to settle: shot distance (40 in), Limelight config name (`limelight`) and pipeline (0), detector margins.
5. Do not set `GEOMETRY_VERIFIED = true` without the owner's measurement.
