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
 * Shoot and park: shoot the preloads, then drive to the end point.
 *
 *   INIT   gate closed, Pinpoint set up (keep the robot still)
 *   PLAY   1. SHOOT PRELOADS at START:
 *             spin the outtake up to SHOOT_RPM (P + F control, same as GamepadAntiDrive),
 *             open the gate, intake/transfer at GATE_OPEN_PAUSE_POWER for GATE_OPEN_PAUSE_S,
 *             intake/transfer at FEED_POWER for SHOOT_TIME_S, then stop outtake + intake, close the gate
 *          2. DRIVE START -> END (curve through CONTROL 1 and CONTROL 2), then hold the end
 *
 * Every path runs at full Pedro speed, with no time limit.
 *
 * Robot facts (servo/mechanism directions, gate angles, F, P) come from GamepadAntiDrive. Driving uses
 * Pedro: drive motors, Pinpoint and the Foresight tuning all come from pedro/Constants.
 */
@Autonomous(name = "AutoShootPark", group = "Auto")
public class AutoShootPark extends LinearOpMode {

    // ================= CONFIGURE HERE =================

    // ---- shooting ----
    static final double SHOOT_RPM = 2300;
    static final double RPM_TOLERANCE = 50;          // "at speed" = within this many RPM of SHOOT_RPM
    static final double SPIN_UP_TIMEOUT_S = 3.0;     // shoot anyway if not at speed by then
    static final double GATE_OPEN_PAUSE_S = 0.5;     // intake/transfer pause right after the gate opens
    static final double GATE_OPEN_PAUSE_POWER = 0.0; // intake/transfer power during that pause
    static final double SHOOT_TIME_S = 2.0;          // feeding time after the pause
    static final double FEED_POWER = 1.0;            // intake/transfer power while feeding

    // ---- points (Pedro field coordinates: inches, heading in degrees) ----
    static final double START_X = 56,    START_Y = 8,     START_HEADING = 90;   // where the robot sits at PLAY; also where it shoots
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
        Pose control1 = degrees.of(CONTROL1_X, CONTROL1_Y, 0);
        Pose control2 = degrees.of(CONTROL2_X, CONTROL2_Y, 0);
        Pose finish = degrees.of(END_X, END_Y, END_HEADING);

        Path toEnd = Paths.curve(start, control1, control2, finish).linear(start, finish);

        follower = Constants.create(hardwareMap);          // drive motors + Pinpoint + Foresight
        follower.setPose(start);

        telemetry.addLine("AutoSimpleRed ready: gate closed. Press PLAY.");
        telemetry.update();
        waitForStart();
        follower.setPose(start);

        // 1. shoot the preloads (unchanged)
        shoot("1 preload", SHOOT_TIME_S);

        // 2. drive to the end point and hold it until the auto ends
        drive("2 driving to end", toEnd, 0, false);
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
