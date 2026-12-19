package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Simple red auto: shoot the preloads, grab the 4 balls by the wall, shoot them, park.
 *
 *   INIT   gate closed, Pinpoint set up (keep the robot still)
 *   PLAY   1. SHOOT PRELOADS at START (unchanged):
 *             spin the outtake up to SHOOT_RPM (P + F control, same as GamepadAntiDrive),
 *             open the gate, intake/transfer at GATE_OPEN_PAUSE_POWER for GATE_OPEN_PAUSE_S,
 *             intake/transfer at FEED_POWER for SHOOT_TIME_S, then stop outtake + intake, close the gate
 *          2. DRIVE START -> APPROACH (turning to PICKUP_HEADING), then straight into PICKUP, intake on
 *          3. WAIT PICKUP_WAIT_S at PICKUP, intake on
 *          4. DRIVE PICKUP -> APPROACH (no turning), then -> START (turning back), intake on, outtake spinning up
 *          5. WAIT SHOOT_SETTLE_S at START, then SHOOT the pickup balls (same steps as 1, SECOND_SHOOT_TIME_S of feeding)
 *          6. DRIVE START -> END (curve through CONTROL 1 and CONTROL 2), then hold the end
 *
 * Every path runs at full Pedro speed, with no time limit.
 *
 * Robot facts (servo/mechanism directions, gate angles, F, P) come from GamepadAntiDrive. Driving uses
 * Pedro: drive motors, Pinpoint and the Foresight tuning all come from pedro/Constants.
 */
@Autonomous(name = "AutoSimpleRed", group = "Auto")
public class AutoSimpleRed extends LinearOpMode {

    // ================= CONFIGURE HERE =================

    // ---- shooting ----
    static final double SHOOT_RPM = 2300;
    static final double RPM_TOLERANCE = 50;          // "at speed" = within this many RPM of SHOOT_RPM
    static final double SPIN_UP_TIMEOUT_S = 3.0;     // shoot anyway if not at speed by then
    static final double GATE_OPEN_PAUSE_S = 0.5;     // intake/transfer pause right after the gate opens
    static final double GATE_OPEN_PAUSE_POWER = 0.0; // intake/transfer power during that pause
    static final double SHOOT_TIME_S = 2.0;          // feeding time after the pause
    static final double FEED_POWER = 1.0;            // intake/transfer power while feeding

    // ---- second shot (the 4 pickup balls) ----
    static final double SECOND_SHOOT_TIME_S = 2.5;   // feeding time for the pickup balls (4 balls vs 3 preloads)

    // ---- waits ----
    static final double PICKUP_WAIT_S = 1.0;         // sit at PICKUP with the intake on, so all 4 balls get pulled in
    static final double SHOOT_SETTLE_S = 0.3;        // sit still at START before opening the gate for the second shot
    static final double INTAKE_POWER = 1.0;          // intake/transfer power while picking up and driving back

    // ---- points (Pedro field coordinates: inches, heading in degrees) ----
    static final double START_X = 56,    START_Y = 8,     START_HEADING = 90;   // where the robot sits at PLAY; also where it shoots
    static final double APPROACH_X = 30, APPROACH_Y = 14;                       // turn here, away from the wall, before going in
    static final double PICKUP_X = 10,   PICKUP_Y = 9,    PICKUP_HEADING = 180; // the 4 balls by the wall, intake facing the balls
    // APPROACH and PICKUP are the robot's CENTER. A 16 in robot needs its center ~9 in from a wall to sit there,
    // and ~12 in from a wall to turn without its corners hitting it. If it stops short of the balls,
    // lower PICKUP_X / PICKUP_Y 1 in at a time.
    static final double CONTROL1_X = 60, CONTROL1_Y = 27;                       // bends the START -> END curve (no heading)
    static final double CONTROL2_X = 11, CONTROL2_Y = 51;                       // bends the START -> END curve (no heading)
    static final double END_X = 9,       END_Y = 97,      END_HEADING = 180;    // where the auto finishes
    // on every path the heading turns smoothly from the first point's heading to the last point's heading

    // ===================================================

    private DcMotor intake, transfer;
    private DcMotorEx shooterA;
    private DcMotor shooterB;
    private Servo gate;
    private Follower follower;
    private boolean shooterFaulted = false;
    private String step = "INIT";

    @Override
    public void runOpMode() {
        intake = motor(HardwareNames.INTAKE, GamepadAntiDrive.INTAKE_REVERSED);
        transfer = motor(HardwareNames.TRANSFER, GamepadAntiDrive.TRANSFER_REVERSED);
        shooterA = (DcMotorEx) motor(HardwareNames.SHOOTER_A, GamepadAntiDrive.SHOOTER_A_REVERSED);
        shooterB = motor(HardwareNames.SHOOTER_B, GamepadAntiDrive.SHOOTER_B_REVERSED);
        shooterA.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterA.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        gate = hardwareMap.get(Servo.class, HardwareNames.GATE_SERVO);
        if (gate instanceof PwmControl) {
            ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(GamepadAntiDrive.GATE_PWM_MIN_US, GamepadAntiDrive.GATE_PWM_MAX_US));
        }
        gate.setDirection(GamepadAntiDrive.GATE_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        closeGate();

        PoseFactory degrees = PoseFactory.degrees();
        Pose start = degrees.of(START_X, START_Y, START_HEADING);
        Pose approach = degrees.of(APPROACH_X, APPROACH_Y, PICKUP_HEADING);
        Pose pickup = degrees.of(PICKUP_X, PICKUP_Y, PICKUP_HEADING);
        Pose control1 = degrees.of(CONTROL1_X, CONTROL1_Y, 0);
        Pose control2 = degrees.of(CONTROL2_X, CONTROL2_Y, 0);
        Pose finish = degrees.of(END_X, END_Y, END_HEADING);

        // to the balls: turn on the way to APPROACH (off the wall), then slide straight in without turning
        Path toPickup = Paths.path(
                Paths.line(start, approach).linear(start, approach),
                Paths.line(approach, pickup).constant(pickup));
        // back: slide straight out to APPROACH without turning, then turn back on the way to START
        Path backToShoot = Paths.path(
                Paths.line(pickup, approach).constant(pickup),
                Paths.line(approach, start).linear(approach, start));
        Path toEnd = Paths.curve(start, control1, control2, finish).linear(start, finish);

        follower = Constants.create(hardwareMap);          // drive motors + Pinpoint + Foresight
        follower.setPose(start);

        telemetry.addLine("AutoSimpleRed ready: gate closed. Press PLAY.");
        telemetry.update();
        waitForStart();
        follower.setPose(start);

        // 1. shoot the preloads (unchanged)
        shoot("1 preload", SHOOT_TIME_S);

        // 2. drive to the 4 balls, intake on
        drive("2 driving to pickup", toPickup, INTAKE_POWER, false);

        // 3. wait at the pickup so all 4 balls get in
        sitStill("3 picking up", PICKUP_WAIT_S, INTAKE_POWER, false);

        // 4. drive back to the shooting spot, intake on, outtake spinning up on the way
        drive("4 driving back to shoot", backToShoot, INTAKE_POWER, true);

        // 5. settle, then shoot the pickup balls
        sitStill("5 settling", SHOOT_SETTLE_S, INTAKE_POWER, true);
        setFeed(0);
        shoot("5 second shot", SECOND_SHOOT_TIME_S);

        // 6. drive to the end point and hold it until the auto ends
        drive("6 driving to end", toEnd, 0, false);
        step = "DONE, holding the end point";
        while (opModeIsActive()) {
            follower.update(); PoseStorage.save(follower.pose());
            showPath();
        }
    }

    /**
     * Shooting sequence, used for the preloads and the pickup balls:
     * spin up -> open gate + pause intake -> feed for feedTimeS -> stop outtake + intake, close gate.
     */
    private void shoot(String name, double feedTimeS) {
        step = name + ": spin up";
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < SPIN_UP_TIMEOUT_S && !shooterFaulted) {
            follower.update(); PoseStorage.save(follower.pose());
            double rpm = updateShooter(true);
            if (Math.abs(SHOOT_RPM - rpm) <= RPM_TOLERANCE) break;
            show();
        }

        step = name + ": gate open, intake paused";
        openGate();
        timer.reset();
        while (opModeIsActive() && timer.seconds() < GATE_OPEN_PAUSE_S) {
            follower.update(); PoseStorage.save(follower.pose());
            updateShooter(true);
            setFeed(GATE_OPEN_PAUSE_POWER);
            show();
        }

        step = name + ": shooting";
        timer.reset();
        while (opModeIsActive() && timer.seconds() < feedTimeS) {
            follower.update(); PoseStorage.save(follower.pose());
            updateShooter(true);
            setFeed(FEED_POWER);
            show();
        }

        step = name + ": stop outtake + intake";
        updateShooter(false);
        setFeed(0);
        closeGate();
    }

    /** Follows a path to its end (no time limit). Intake/transfer at intakePower; outtake on or off the whole way. */
    private void drive(String name, Path path, double intakePower, boolean outtakeOn) {
        step = name;
        follower.follow(path);
        while (opModeIsActive()) {
            follower.update(); PoseStorage.save(follower.pose());
            updateShooter(outtakeOn);
            setFeed(intakePower);
            showPath();
            if (follower.atParametricEnd()) break;
        }
    }

    /** Sits still (Pedro holds the last point) for seconds, with the intake and outtake set as given. */
    private void sitStill(String name, double seconds, double intakePower, boolean outtakeOn) {
        step = name;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            follower.update(); PoseStorage.save(follower.pose());
            updateShooter(outtakeOn);
            setFeed(intakePower);
            showPath();
        }
    }

    /** P + F speed control on shooterA's encoder; both shooter motors get the same power. Returns measured RPM. */
    private double updateShooter(boolean on) {
        double rpm = shooterA.getVelocity() * 60.0 / GamepadAntiDrive.SHOOTER_TICKS_PER_REV;
        double power = 0;
        if (on && !shooterFaulted) {
            power = GamepadAntiDrive.OUTTAKE_F * SHOOT_RPM + GamepadAntiDrive.OUTTAKE_P * (SHOOT_RPM - rpm);
            power = Math.max(0.0, Math.min(1.0, power));
            if (rpm < GamepadAntiDrive.SHOOTER_BACKWARDS_RPM) {
                shooterFaulted = true;
                power = 0;
            }
        }
        shooterA.setPower(power);
        shooterB.setPower(power);
        telemetry.addData("Outtake RPM", "%.0f / %.0f, power %.2f", rpm, SHOOT_RPM, power);
        return rpm;
    }

    private void showPath() {
        Pose pose = follower.pose();
        telemetry.addData("Pose (in, deg)", "x %.1f, y %.1f, heading %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Path", "%.0f%% done, %.1f in left", 100 * follower.completion(), follower.remainingDistance());
        show();
    }

    private void setFeed(double power) {
        intake.setPower(power);
        transfer.setPower(power);
    }

    private void openGate() {
        gate.setPosition(GamepadAntiDrive.degToPosition(GamepadAntiDrive.GATE_OPEN_DEG));
    }

    private void closeGate() {
        gate.setPosition(GamepadAntiDrive.degToPosition(GamepadAntiDrive.GATE_CLOSED_DEG));
    }

    private void stopAll() {
        setFeed(0);
        shooterA.setPower(0);
        shooterB.setPower(0);
    }

    private void show() {
        telemetry.addData("Step", step);
        if (shooterFaulted) telemetry.addLine("OUTTAKE STOPPED: encoder reads backwards");
        telemetry.update();
    }

    private DcMotor motor(String name, boolean reversed) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }
}
