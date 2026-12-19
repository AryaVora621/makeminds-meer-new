package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.hive.*;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Mechanism control remains inherited from GamepadAntiDrive, including its driver-only gate. */
public abstract class HiveFollowBase extends GamepadAntiDrive {
    // Set false to lock follow off again (normal driving keeps working).
    public static boolean GEOMETRY_VERIFIED = true;
    public static boolean RELOCALIZE_ENABLED = true;
    public static boolean DYNAMIC_RPM = true;
    public static double PATH_SECONDS_PER_IN = 0.15;
    private final TagAngles angleDetector = new TagAngles();
    private CurveRoute curveRoute;
    private Point velocity = new Point(0, 0);
    private ShotPhysics.Lead shot;
    private final Relocalizer relocalizer = new Relocalizer();
    private Pose previousOdometry;
    private long previousOdometryTime;
    private String lastRelocalization = "none";
    // Without a vision latch, follow still aims for the proven audience shot.
    public static Cell DEFAULT_CELL = Cell.AUDIENCE;
    // A pose saved by an auto is trusted for this long (auto end to TeleOp INIT is normally well under a minute).
    public static double AUTO_POSE_MAX_AGE_S = 300;
    private String startSource = "?", cellSource = "?";
    // Full output requested after the second robot test.
    // Speed profile (owner 2026-12-19): flat out while far, exponential slow-down into the target.
    public static double BOOST_DISTANCE_IN = 30, SLOWDOWN_TAU_IN = 15, SLOWDOWN_MIN = 0.30;
    public static double TURN_TAKEOVER_DEADBAND = 0.25;
    public static double REPLAN_MIN_S = 0.3;
    private long lastPlanNanos;
    private String planNote = "WAIT: replanning";
    private double planMs, assistMs, assistMaxMs;
    public static double ESCAPE_POWER = 0.45, DIRECT_P = 0.08, DIRECT_MIN_POWER = 0.22, FINAL_APPROACH_IN = 8;
    public static boolean AUTO_SHOOT_AT_SPOT = true;
    public static double AUTO_SHOOT_RPM_TOLERANCE = 120;
    public static double AUTO_SHOOT_HEADING_DEG = 4, AUTO_SHOOT_HOLD_S = 2.5, ZONE_TURN_KS = 0.08;
    private long autoShootUntil;
    private boolean autoShootReady;
    private double remainingIn = Double.POSITIVE_INFINITY;
    // Owner 2026-12-19: save the battery. Assisted driving tops out at 75 percent, and the flywheel idles at
    // 55 percent of shot speed unless a trigger is held or the robot is near its shot spot.
    public static double FOLLOW_POWER_CAP = 0.75;
    public static double IDLE_RPM_SCALE = 0.55, NEAR_SHOT_IN = 48;
    private boolean aimLockActive;
    public static double TIP_INFER_MAX_SPEED_IN_S = 4, TIP_INFER_MAX_TURN_DEG_S = 20;
    private boolean nearShot;
    // Heading lock while the driver translates (shoot while moving): turn power per radian of error, a small
    // constant push so it does not stall just outside the tolerance, and a cap so the lock cannot starve translation.
    public static double AIM_P = 1.6, AIM_KS = 0.05, AIM_TURN_CAP = 0.7;
    public static double AIM_MIN_RANGE_IN = 8;
    public static double STICK_DEADBAND = 0.10;
    public static double HEADING_P = 1.6;
    public static double HEADING_TOLERANCE_RAD = Math.toRadians(2);
    // Loose on purpose: at speed the robot should cut to the next leg, not hunt for an exact corner point.
    public static double WAYPOINT_TOLERANCE_IN = 1.5;
    public static double PATH_TIMEOUT_S = 20;
    // TeleOp starts where the autos finish (owner 2026-12-19): AutoShootPark and AutoSimpleRed both end at
    // (9, 97) facing 180 deg. Blue is the 180 deg rotation of that about the field centre (no blue auto exists yet).
    public static double RED_START_X = 9, RED_START_Y = 97, RED_START_HEADING_DEG = 180;
    public static double BLUE_START_X = 135, BLUE_START_Y = 47, BLUE_START_HEADING_DEG = 0;
    protected abstract Alliance alliance();
    @Override public void runOpMode() {
        try { super.runOpMode(); }
        finally {
            try { stopDriveAssist(); }
            finally { if (motors != null) for (DcMotor motor : motors) motor.setPower(0); }
        }
    }
    private final HiveCellDetector detector = new HiveCellDetector();
    private final DriverOverride driver = new DriverOverride();
    private HiveCamera camera;
    private Follower follower;
    private DcMotor[] motors;
    private Cell override = Cell.UNKNOWN, plannedCell = Cell.UNKNOWN;
    private ShootingZone.Target target;
    private TrussAvoid avoid;
    private int segment;
    private boolean zeroWasDown, failed;
    private long segmentStarted;
    private String state = "INIT";

    private Pose pose(Point point, double heading) { return PoseFactory.degrees().of(point.x, point.y, Math.toDegrees(heading)); }
    private Pose stagingPose() {
        return alliance() == Alliance.RED
                ? PoseFactory.degrees().of(RED_START_X, RED_START_Y, RED_START_HEADING_DEG)
                : PoseFactory.degrees().of(BLUE_START_X, BLUE_START_Y, BLUE_START_HEADING_DEG);
    }
    @Override protected void initializeDriveAssist() {
        camera = HiveCamera.tryCreate(hardwareMap);
        motors = new DcMotor[]{hardwareMap.get(DcMotor.class, HardwareNames.FRONT_LEFT),
                hardwareMap.get(DcMotor.class, HardwareNames.FRONT_RIGHT),
                hardwareMap.get(DcMotor.class, HardwareNames.BACK_LEFT), hardwareMap.get(DcMotor.class, HardwareNames.BACK_RIGHT)};
        try {
            Follower configured = Constants.create(hardwareMap);
            follower = new Follower(configured.localizer,
                    new CappedDrivetrain(configured.drivetrain, this::cap, this::boost), configured.algorithm());
            // Odometry first: start from where the auto really stopped. Only fall back to the nominal auto end point
            // when no auto ran in this app session. The Limelight then corrects x/y whenever it has a good fix.
            double age = PoseStorage.ageSeconds();
            if (age <= AUTO_POSE_MAX_AGE_S) {
                follower.setPose(PoseFactory.degrees().of(PoseStorage.x(), PoseStorage.y(), Math.toDegrees(PoseStorage.heading())));
                startSource = String.format(java.util.Locale.US, "auto odometry (%.0f s old)", age);
            } else {
                follower.setPose(stagingPose());
                startSource = "default auto end point (no auto pose saved)";
            }
        } catch (Exception e) {
            failed = true;
            state = "FOLLOW DISABLED: Pinpoint/follower init failed";
        }
        // Follower creation must not change the legacy manual drive configuration.
        motors[0].setDirection(FRONT_LEFT_DIRECTION); motors[1].setDirection(FRONT_RIGHT_DIRECTION);
        motors[2].setDirection(BACK_LEFT_DIRECTION); motors[3].setDirection(BACK_RIGHT_DIRECTION);
        for (DcMotor motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        telemetry.addLine("RIGHT TRIGGER: go to shot spot, aim, shoot (left stick moved: heading lock). LEFT TRIGGER: shoot now. Turn stick cancels until release. Dpad up/down: FAR/AUDIENCE; left: AUTO. Y: re-zero.");
        telemetry.addData("Start pose", startSource);
        telemetry.addLine("Follow runs at up to 100 percent power.");
    }

    /** Driver override first, then what the Limelight latched, then the default, so follow never waits on vision. */
    private Cell activeCell() {
        if (override != Cell.UNKNOWN) { cellSource = "OVERRIDE"; return override; }
        Cell seen = angleDetector.latched();
        if (seen != Cell.UNKNOWN) { cellSource = angleDetector.source; return seen; }
        seen = detector.latched();
        if (seen != Cell.UNKNOWN) { cellSource = "TAGS (secondary 3D)"; return seen; }
        cellSource = "DEFAULT, no tags"; return DEFAULT_CELL;
    }
    private void cancel() {
        if (follower != null) follower.stop();
        target = null;
        plannedCell = Cell.UNKNOWN;
    }
    private boolean manual(String reason) { cancel(); state = reason; return false; }

    @Override protected boolean driveAssist(double forward, double strafe, double turn) {
        boolean ownsDrive = false;
        long assistStart = System.nanoTime();
        try { ownsDrive = updateAssist(forward, strafe, turn); }
        catch (Exception e) {
            failed = true;
            state = "FOLLOW FAULT: " + e.getClass().getSimpleName();
            try { cancel(); } catch (Exception ignored) {}
        }
        telemetry.addData("Hive alliance", alliance());
        Cell shown = activeCell();
        telemetry.addData("UP cell", "%s (%s)", shown, cellSource);
        telemetry.addData("Start pose", startSource);
        telemetry.addData("Limelight", camera == null ? "NOT FOUND in config as '" + HardwareNames.LIMELIGHT + "' (odometry only)"
                : camera.fresh ? "ok" : "connected, no fresh frame");
        telemetry.addData("Detector", angleDetector.status);
        telemetry.addData("Secondary 3D", detector.status());
        if (shot != null) telemetry.addData("Shot physics", "range %.1f in, flight %.2f s, lead %.1f deg, %.0f RPM, %s",
                shot.distance, shot.flightTime, Math.toDegrees(shot.leadRadians), shootRpm(), ShotPhysics.readiness(shot.distance));
        telemetry.addData("Tags seen", camera == null ? "camera missing" : camera.tagsSeen);
        assistMs = (System.nanoTime() - assistStart) / 1e6;
        assistMaxMs = Math.max(assistMaxMs * 0.995, assistMs);
        telemetry.addData("Follow", state);
        telemetry.addData("Shoot", "LT %s, auto %s, flywheel %.0f of %.0f (%s)", gamepad1.left_trigger > 0.5 ? "HELD" : "up",
                autoShootReady ? "READY" : "no", lastShooterRpm, shootRpm(),
                gamepad1.right_trigger > 0.5 || gamepad1.left_trigger > 0.5 ? "trigger" : nearShot ? "near spot" : "idle");
        telemetry.addData("Assist loop", "%.1f ms now, %.0f ms recent worst, last plan %.1f ms", assistMs, assistMaxMs, planMs);
        telemetry.addData("Reloc", relocalizer.status + "; last: " + lastRelocalization);
        if (follower != null && !failed) {
            Pose p = follower.pose();
            telemetry.addData("Hive pose", "%.1f %.1f %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Target", target == null ? "none" : target.point);
            telemetry.addData("Distance to zone", target == null ? "n/a" : new Point(p.x(), p.y()).distance(target.point));
        }
        return ownsDrive;
    }

    private boolean updateAssist(double forward, double strafe, double turn) {
        if (camera != null) camera.update(detector, alliance());
        if (gamepad1.dpad_up) override = Cell.FAR;
        else if (gamepad1.dpad_down) override = Cell.AUDIENCE;
        else if (gamepad1.dpad_left) override = Cell.UNKNOWN;
        // Only the turn stick takes the robot away from the assist; the left stick now means "I drive, you aim".
        // Wider than the drive deadband: a drifting or brushed turn stick used to latch the assist off until the
        // trigger was released, which looked like the robot refusing to move.
        boolean engaged = driver.engaged(gamepad1.right_trigger > 0.5, TURN_TAKEOVER_DEADBAND, turn);
        // The latch survives small state changes (a nudge out of the zone) but ends when the trigger is released.
        if (gamepad1.right_trigger <= 0.5) autoShootUntil = 0;
        autoShootReady = System.nanoTime() < autoShootUntil;
        remainingIn = Double.POSITIVE_INFINITY;
        boolean translating = Math.max(Math.abs(forward), Math.abs(strafe)) > STICK_DEADBAND;
        boolean aimLock = engaged && translating;
        aimLockActive = aimLock;
        boolean zero = gamepad1.y;
        boolean rezero = zero && !zeroWasDown && gamepad1.right_trigger <= 0.5
                && Math.max(Math.abs(forward), Math.max(Math.abs(strafe), Math.abs(turn))) <= STICK_DEADBAND;
        zeroWasDown = zero;
        if (failed || follower == null) return manual("FOLLOW DISABLED: follower fault");
        // Updating only localization during manual drive prevents the follower from writing drive power.
        follower.localizer.update();
        if (rezero) { cancel(); follower.setPose(stagingPose()); detector.reset(); angleDetector.reset(); }
        Pose observed = follower.pose();
        com.pedropathing.math.Velocity speedNow = follower.localizer.velocity();
        angleDetector.inferenceAllowed = Math.hypot(speedNow.vx, speedNow.vy) < TIP_INFER_MAX_SPEED_IN_S
                && Math.abs(speedNow.omega) < Math.toRadians(TIP_INFER_MAX_TURN_DEG_S);
        Cell nearCell = activeCell();
        ShootingZone.Target nearSpot = ShootingZone.known(alliance(), nearCell);
        nearShot = nearSpot != null && new Point(observed.x(), observed.y()).distance(nearSpot.point) < NEAR_SHOT_IN;
        // Under the hive the camera looks straight up at the tags from a foot or two away: never decide from that.
        TrussAvoid box = avoid == null ? TrussAvoid.forRobot() : avoid;
        boolean underHive = observed.x() > box.minX && observed.x() < box.maxX && observed.y() > box.minY && observed.y() < box.maxY;
        if (camera != null && camera.fresh && !underHive) angleDetector.update(camera.angles, alliance(),
                new Point(observed.x(), observed.y()), observed.heading(), camera.frameId, System.nanoTime()/1e9);
        else angleDetector.stale();
        com.pedropathing.math.Velocity measured = follower.localizer.velocity();
        velocity = new Point(measured.vx, measured.vy);
        if (!velocity.finite()) velocity = new Point(0, 0);
        updateRelocalization(rezero);
        Point aim = ShootingZone.aimPoint(alliance(), activeCell());
        Pose shotPose = follower.pose();
        shot = aim == null ? null : ShotPhysics.lead(velocity, aim, new Point(shotPose.x(), shotPose.y()));
        if (!engaged && !aimLock) return manual("DRIVER (hold RIGHT TRIGGER: go to shot spot and shoot; LEFT TRIGGER: shoot now; release after turn takeover)");
        if (!GEOMETRY_VERIFIED || !RobotGeometry.ready()) return manual("FOLLOW LOCKED: geometry PLACEHOLDERs");
        Cell cell = activeCell();
        if (cell == Cell.UNKNOWN) return manual("UNKNOWN UP cell: press dpad up or down");
        Pose current = follower.pose();
        Point here = new Point(current.x(), current.y());
        if (!here.finite() || !Double.isFinite(current.heading())) return manual("Invalid localization");
        if (aimLock) {
            if (target != null || follower.following() || follower.holding()) cancel();
            return aimDrive(forward, strafe, here, current.heading(), cell);
        }
        if (avoid == null) avoid = TrussAvoid.forRobot();
        if (!avoid.free(here)) {
            // Just inside the margin or past the wall limit: back straight out, then plan as normal.
            Point out = avoid.escape(here);
            if (out == null) return manual("STOP: pose is inside the truss; drive out by hand or fix the pose");
            if (target != null || follower.following() || follower.holding()) cancel();
            remainingIn = here.distance(out);
            directDrive(here, current.heading(), out, current.heading(), ESCAPE_POWER);
            state = "ESCAPE: leaving the truss/wall margin";
            return true;
        }
        if (target == null || plannedCell != cell) {
            // Planning is never retried more than a few times a second, so a route that keeps failing cannot
            // starve the rest of the loop (driving, flywheel control, shooting).
            long nowPlan = System.nanoTime();
            if ((nowPlan - lastPlanNanos) / 1e9 < REPLAN_MIN_S) return manual(planNote);
            lastPlanNanos = nowPlan;
            cancel();
            avoid = TrussAvoid.forRobot();
            target = ShootingZone.plan(alliance(), cell, here, avoid);
            if (target == null) { planNote = "NO CLEAR ROUTE: drive manually into a clear staging area"; return manual(planNote); }
            plannedCell = cell;
            curveRoute = CurveRoute.plan(target.route, avoid);
            planMs = (System.nanoTime() - nowPlan) / 1e6;
            if (curveRoute == null) { planNote = "NO CLEAR ROUTE"; return manual(planNote); }
            planNote = "WAIT: replanning";
            segment = 1;
            startSegment(current);
        }
        double distance = here.distance(target.point);
        remainingIn = distance;
        if (distance <= ShootingZone.TOLERANCE_IN) {
            follower.stop();
            // At rest on the proven shot line the lead heading equals the proven heading.
            double desired = shot == null ? target.heading : shot.heading;
            double error = Math.atan2(Math.sin(desired-current.heading()), Math.cos(desired-current.heading()));
            // The small constant push keeps it turning through the last couple of degrees instead of stalling short.
            double power = Math.abs(error) < HEADING_TOLERANCE_RAD ? 0 : -(HEADING_P * error + Math.signum(error) * ZONE_TURN_KS);
            power = Math.max(-cap(), Math.min(cap(), power));
            motors[0].setPower(power); motors[1].setPower(-power);
            motors[2].setPower(power); motors[3].setPower(-power);
            // At the spot, aimed and up to speed: the held right trigger is the driver's standing order to shoot.
            // The speed loop settles a little above target (2357 for 2300 on the robot), so "at speed" is lopsided.
            double rpmError = lastShooterRpm - shootRpm();
            boolean lined = AUTO_SHOOT_AT_SPOT && Math.abs(error) < Math.toRadians(AUTO_SHOOT_HEADING_DEG)
                    && rpmError >= -AUTO_SHOOT_RPM_TOLERANCE && rpmError <= 3 * AUTO_SHOOT_RPM_TOLERANCE;
            // Latched: once it fires, the shot is held for a set time. Without this the gate shut again the moment the
            // first ball slowed the flywheel or the heading twitched, so it never got past the gate's opening pause.
            if (lined) autoShootUntil = System.nanoTime() + (long) (AUTO_SHOOT_HOLD_S * 1e9);
            autoShootReady = System.nanoTime() < autoShootUntil;
            state = autoShootReady ? "ZONE: aimed and at speed, SHOOTING" : "ZONE: lining up (heading / flywheel)";
            return true;
        }
        Point waypoint = curveRoute.continuous ? target.point : target.route.get(segment);
        if (!curveRoute.continuous && !avoid.clear(here, waypoint)) return manual("STOP: remaining segment no longer clear");
        if ((System.nanoTime()-segmentStarted)/1e9 > PATH_TIMEOUT_S + curveRoute.length * PATH_SECONDS_PER_IN) {
            failed = true;
            return manual("FOLLOW FAULT: segment timeout; restart OpMode");
        }
        if (!curveRoute.continuous && here.distance(waypoint) <= WAYPOINT_TOLERANCE_IN && segment < target.route.size()-1) {
            follower.stop();
            segment++;
            startSegment(current);
        } else if (!follower.following() || (follower.holding() && distance < FINAL_APPROACH_IN)) {
            // The follower calls the path finished a few inches short. Stopping here made the robot sit still with
            // the trigger held, so close the last gap with a plain proportional drive.
            // Only when the straight line is short and clear; from further away a straight line could cross the truss.
            if (distance > 3 * FINAL_APPROACH_IN || !avoid.clear(here, target.point))
                return manual("REPLAN: follower stopped early");
            if (follower.following() || follower.holding()) follower.stop();
            directDrive(here, current.heading(), target.point, shot == null ? target.heading : shot.heading, cap());
            state = "FINAL APPROACH";
            return true;
        }
        follower.update();
        state = curveRoute.continuous ? "PATH continuous curve/line" : "PATH fallback segment " + segment + "/" + (target.route.size()-1);
        return true;
    }
    private void updateRelocalization(boolean rezero) {
        try {
            Pose current = follower.pose();
            long now = System.nanoTime();
            double dt = (now - previousOdometryTime) / 1e9;
            double speed = previousOdometry == null || dt <= 0 ? Double.POSITIVE_INFINITY
                    : Math.hypot(current.x()-previousOdometry.x(), current.y()-previousOdometry.y()) / dt;
            double turn = previousOdometry == null || dt <= 0 ? Double.POSITIVE_INFINITY
                    : Math.atan2(Math.sin(current.heading()-previousOdometry.heading()),
                    Math.cos(current.heading()-previousOdometry.heading())) / dt;
            previousOdometry = pose(new Point(current.x(), current.y()), current.heading());
            previousOdometryTime = now;
            if (rezero || !RELOCALIZE_ENABLED || camera == null || !camera.fresh) {
                relocalizer.reset(rezero ? "Staging reset" : !RELOCALIZE_ENABLED ? "Disabled" : "Camera stale/missing");
                return;
            }
            // Relocalizing needs the real tip state, so the default guess is not good enough here.
            Cell cell = angleDetector.latched();
            TagAngles.Hypothesis hypothesis = angleDetector.winner;
            if (hypothesis == null || hypothesis.cell != cell) { relocalizer.reset("No stable winning angle hypothesis"); return; }
            Relocalizer.Fix fix = Relocalizer.solve(hypothesis,
                    current.x(), current.y(), current.heading());
            if (relocalizer.ready(fix, camera.frameId, cell, speed, turn,
                    !follower.following() && !follower.holding())) {
                follower.setPose(pose(new Point(fix.x, fix.y), fix.heading));
                curveRoute = null;
                target = null;
                plannedCell = Cell.UNKNOWN;
                previousOdometry = pose(new Point(fix.x, fix.y), fix.heading);
                lastRelocalization = String.format(java.util.Locale.US,
                        "%s %.2f %.2f heading %.2f deg, %d tags, jump %.2f in / %.2f deg",
                        fix.reason, fix.x, fix.y, Math.toDegrees(fix.heading), fix.tags, fix.jump, Math.toDegrees(fix.headingJump));
            }
        } catch (Exception e) {
            // Vision failure must never disable the existing driver or follow controls.
            relocalizer.reset("Vision fault: " + e.getClass().getSimpleName());
        }
    }
    /** Driver keeps translation; the robot turns itself to face the last known UP cell. */
    private boolean aimDrive(double forward, double strafe, Point here, double heading, Cell cell) {
        Point aim = ShootingZone.aimPoint(alliance(), cell);
        double turn = 0, errorDeg = 0;
        // Right next to the aim point the bearing swings wildly, so leave the heading alone there.
        if (aim != null && here.distance(aim) >= AIM_MIN_RANGE_IN) {
            double desired = shot == null ? Math.atan2(aim.y - here.y, aim.x - here.x) : shot.heading;
            double error = Math.atan2(Math.sin(desired - heading), Math.cos(desired - heading));
            errorDeg = Math.toDegrees(error);
            if (Math.abs(error) >= HEADING_TOLERANCE_RAD) turn = -(AIM_P * error + Math.signum(error) * AIM_KS);
            turn = Math.max(-AIM_TURN_CAP, Math.min(AIM_TURN_CAP, turn));
        }
        double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        motors[0].setPower((forward + strafe + turn) / scale); motors[1].setPower((forward - strafe - turn) / scale);
        motors[2].setPower((forward - strafe + turn) / scale); motors[3].setPower((forward + strafe - turn) / scale);
        state = String.format(java.util.Locale.US, "HEADING LOCK on %s cell, error %.1f deg", cell, errorDeg);
        return true;
    }
    /** Full power far away, then an exponential ease-off into the target so it arrives without slamming. */
    /** Field-relative proportional drive straight at a point, used where the path follower is not. */
    private void directDrive(Point here, double heading, Point goal, double desiredHeading, double maxPower) {
        double dx = goal.x - here.x, dy = goal.y - here.y, dist = Math.hypot(dx, dy);
        double speed = dist < 0.3 ? 0 : Math.max(DIRECT_MIN_POWER, Math.min(maxPower, DIRECT_P * dist));
        double ux = dist < 1e-6 ? 0 : dx / dist, uy = dist < 1e-6 ? 0 : dy / dist;
        // Pedro heading is counterclockwise from +x, so robot forward is (cos h, sin h) and robot left is (-sin h, cos h).
        double forward = speed * (ux * Math.cos(heading) + uy * Math.sin(heading));
        double strafe = -speed * (-ux * Math.sin(heading) + uy * Math.cos(heading));
        double error = Math.atan2(Math.sin(desiredHeading - heading), Math.cos(desiredHeading - heading));
        double turn = Math.abs(error) < HEADING_TOLERANCE_RAD ? 0 : Math.max(-0.5, Math.min(0.5, -HEADING_P * error));
        double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        motors[0].setPower((forward + strafe + turn) / scale); motors[1].setPower((forward - strafe - turn) / scale);
        motors[2].setPower((forward - strafe + turn) / scale); motors[3].setPower((forward + strafe - turn) / scale);
    }
    private double cap() {
        double top = Double.isFinite(FOLLOW_POWER_CAP) ? Math.max(0, Math.min(1.0, FOLLOW_POWER_CAP)) : 0;
        if (!Double.isFinite(remainingIn)) return top;
        double ease = SLOWDOWN_MIN + (1 - SLOWDOWN_MIN) * (1 - Math.exp(-remainingIn / SLOWDOWN_TAU_IN));
        return top * Math.max(0, Math.min(1, ease));
    }
    private boolean boost() { return Double.isFinite(remainingIn) && remainingIn > BOOST_DISTANCE_IN; }
    /** Left trigger shoots no matter what; the right trigger shoots by itself once the robot is on the spot. */
    @Override protected boolean shootRequested() {
        return gamepad1.left_trigger > 0.5 || (autoShootReady && gamepad1.right_trigger > 0.5);
    }
    private void startSegment(Pose current) {
        com.pedropathing.paths.Path path;
        if (curveRoute.continuous && curveRoute.points.size() > 2) {
            Pose[] controls = new Pose[curveRoute.points.size()];
            for (int i = 0; i < controls.length; i++) controls[i] = pose(curveRoute.points.get(i), target.heading);
            path = Paths.curve(controls);
        } else {
            Point endpoint = curveRoute.continuous ? target.point : target.route.get(segment);
            path = Paths.line(current, pose(endpoint, target.heading));
        }
        final Cell pathCell = plannedCell;
        // A geometric interpolator faces the hive throughout the curve, including live velocity lead.
        path = path.heading(com.pedropathing.paths.interpolator.Interpolator.geometric((curve, t) -> {
            com.pedropathing.math.Vector2D point = curve.get(t);
            return ShotPhysics.lead(velocity, ShootingZone.aimPoint(alliance(), pathCell),
                    new Point(point.x(), point.y())).heading;
        }));
        follower.follow(path);
        segmentStarted = System.nanoTime();
    }
    @Override protected double shootRpm() {
        boolean assist = gamepad1.right_trigger > 0.5, shooting = gamepad1.left_trigger > 0.5;
        if (!assist && !shooting && !nearShot) return 2300 * IDLE_RPM_SCALE;
        // The proven 2300 as soon as a trigger is held or the robot is near its spot. The distance-based speed is only
        // for shots taken while driving in the heading lock; changing the target on the way in upset the fixed shot.
        return assist && aimLockActive && DYNAMIC_RPM && shot != null && !failed ? ShotPhysics.rpmFor(shot.distance) : 2300;
    }
    @Override protected void stopDriveAssist() {
        try { cancel(); } finally { if (camera != null) camera.stop(); }
    }
}
