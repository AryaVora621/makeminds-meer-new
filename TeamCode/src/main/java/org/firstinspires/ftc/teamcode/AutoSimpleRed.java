package org.firstinspires.ftc.teamcode;

import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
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
 * Simple red auto: shoot the preloads, then drive four legs using the Pinpoint odometry.
 *
 *   INIT   gate closed, Pinpoint set up (keep the robot still)
 *   PLAY   1. spin the outtake up to SHOOT_RPM (P + F control, same as GamepadAntiDrive)
 *          2. open the gate; intake/transfer at GATE_OPEN_PAUSE_POWER for GATE_OPEN_PAUSE_S
 *          3. intake/transfer at FEED_POWER for SHOOT_TIME_S (shooting)
 *          4. stop outtake + intake/transfer, close the gate
 *          5. drive LEG 1..4, one after the other
 *
 * Robot facts (motor/servo directions, gate angles, F, P) come from GamepadAntiDrive; the Pinpoint
 * setup (name, pods, offsets, directions) comes from pedro/Constants.localizerConfig.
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

    // ---- driving (Pinpoint odometry) ----
    static final double DRIVE_POWER = 0.3;                 // max drive power, slow on purpose (0..1)
    static final double MIN_DRIVE_POWER = 0.08;            // floor so it still creeps when close to the target
    static final double DRIVE_KP = 0.05;                   // power per inch of distance left (slows down near the end)
    static final double HEADING_KP = 1.0;                  // turn power per radian of heading error (holds the start heading)
    static final double POSITION_TOLERANCE_IN = 1.0;       // leg is done when this close to its target
    static final double STRAFE_MULTIPLIER = 1.1;           // extra strafe power, mecanum strafes weaker than it drives
    static final double LEG_TIMEOUT_BASE_S = 2.0;          // give up on a leg after BASE + PER_INCH * leg length
    static final double LEG_TIMEOUT_PER_INCH_S = 0.1;      // 0.1 s/in = allows for 10 in/s or faster
    static final double PAUSE_BETWEEN_LEGS_S = 0.25;

    // Each leg: inches forward (+) / back (-), inches left (+) / right (-).
    static final double LEG1_FORWARD_IN = 12, LEG1_LEFT_IN = 0;   // straight, PLACEHOLDER
    static final double LEG2_FORWARD_IN = 0,  LEG2_LEFT_IN = 64;  // left,     PLACEHOLDER
    static final double LEG3_FORWARD_IN = 100, LEG3_LEFT_IN = 0;   // forward,  PLACEHOLDER
    static final double LEG4_FORWARD_IN = 0,  LEG4_LEFT_IN = 24;  // left,     PLACEHOLDER

    // ===================================================

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake, transfer;
    private DcMotorEx shooterA;
    private DcMotor shooterB;
    private Servo gate;
    private Localizer odometry;
    private double targetX = 0, targetY = 0;               // inches from the start, x = forward, y = left
    private boolean shooterFaulted = false;
    private String step = "INIT";

    @Override
    public void runOpMode() {
        frontLeft = driveMotor(HardwareNames.FRONT_LEFT, GamepadAntiDrive.FRONT_LEFT_DIRECTION);
        frontRight = driveMotor(HardwareNames.FRONT_RIGHT, GamepadAntiDrive.FRONT_RIGHT_DIRECTION);
        backLeft = driveMotor(HardwareNames.BACK_LEFT, GamepadAntiDrive.BACK_LEFT_DIRECTION);
        backRight = driveMotor(HardwareNames.BACK_RIGHT, GamepadAntiDrive.BACK_RIGHT_DIRECTION);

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

        odometry = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);

        telemetry.addLine("AutoSimpleRed ready: gate closed. Press PLAY.");
        telemetry.update();
        waitForStart();
        odometry.setPose(Pose.zero());                     // the start spot is (0, 0), facing forward

        // 1. spin up
        step = "1 spin up";
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < SPIN_UP_TIMEOUT_S && !shooterFaulted) {
            double rpm = updateShooter(true);
            if (Math.abs(SHOOT_RPM - rpm) <= RPM_TOLERANCE) break;
            show();
        }

        // 2. open the gate, pause the intake
        step = "2 gate open, intake paused";
        openGate();
        timer.reset();
        while (opModeIsActive() && timer.seconds() < GATE_OPEN_PAUSE_S) {
            updateShooter(true);
            setFeed(GATE_OPEN_PAUSE_POWER);
            show();
        }

        // 3. feed / shoot
        step = "3 shooting";
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SHOOT_TIME_S) {
            updateShooter(true);
            setFeed(FEED_POWER);
            show();
        }

        // 4. stop shooting
        step = "4 stop outtake + intake";
        updateShooter(false);
        setFeed(0);
        closeGate();

        // 5. drive the legs
        step = "5 leg 1";
        driveLeg(LEG1_FORWARD_IN, LEG1_LEFT_IN);
        pauseBetweenLegs();
        step = "5 leg 2";
        driveLeg(LEG2_FORWARD_IN, LEG2_LEFT_IN);
        pauseBetweenLegs();
        step = "5 leg 3";
        driveLeg(LEG3_FORWARD_IN, LEG3_LEFT_IN);
        pauseBetweenLegs();
        step = "5 leg 4";
        driveLeg(LEG4_FORWARD_IN, LEG4_LEFT_IN);

        step = "DONE";
        stopAll();
        show();
        while (opModeIsActive()) idle();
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

    /**
     * Drives to the next point with the Pinpoint: forward (+) / back (-) inches, left (+) / right (-) inches,
     * measured from where the last leg's target was. Holds the start heading the whole time.
     */
    private void driveLeg(double forwardIn, double leftIn) {
        if (!opModeIsActive()) return;
        targetX += forwardIn;
        targetY += leftIn;

        double timeout = LEG_TIMEOUT_BASE_S + LEG_TIMEOUT_PER_INCH_S * (Math.abs(forwardIn) + Math.abs(leftIn));
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < timeout) {
            odometry.update();
            Pose pose = odometry.pose();
            double errX = targetX - pose.x();
            double errY = targetY - pose.y();
            double distance = Math.hypot(errX, errY);

            telemetry.addData("Pose (in, deg)", "x %.1f, y %.1f, heading %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Target (in)", "x %.1f, y %.1f, %.1f in to go", targetX, targetY, distance);
            telemetry.addData("Leg time", "%.1f / %.1f s", timer.seconds(), timeout);
            show();
            if (distance < POSITION_TOLERANCE_IN) break;

            // error from the field into the robot's own frame
            double h = pose.heading();
            double forwardErr = errX * Math.cos(h) + errY * Math.sin(h);
            double leftErr = -errX * Math.sin(h) + errY * Math.cos(h);

            double forward = DRIVE_KP * forwardErr;
            double left = DRIVE_KP * leftErr;
            double magnitude = Math.hypot(forward, left);
            double limited = Math.max(MIN_DRIVE_POWER, Math.min(DRIVE_POWER, magnitude));
            forward *= limited / magnitude;
            left *= limited / magnitude;

            double headingError = Math.atan2(Math.sin(-h), Math.cos(-h)); // target heading 0, wrapped to +-pi
            double turn = clamp(-HEADING_KP * headingError, DRIVE_POWER);   // + = clockwise

            setDrive(forward, -left * STRAFE_MULTIPLIER, turn);
        }
        setDrive(0, 0, 0);
    }

    /** Robot-centric mecanum mix, same as GamepadAntiDrive: forward +, strafe + = right, turn + = clockwise. */
    private void setDrive(double forward, double strafe, double turn) {
        double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        frontLeft.setPower((forward + strafe + turn) / scale);
        frontRight.setPower((forward - strafe - turn) / scale);
        backLeft.setPower((forward - strafe + turn) / scale);
        backRight.setPower((forward + strafe - turn) / scale);
    }

    private static double clamp(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }

    private void pauseBetweenLegs() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < PAUSE_BETWEEN_LEGS_S) idle();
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
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
        setFeed(0);
        shooterA.setPower(0);
        shooterB.setPower(0);
    }

    private void show() {
        telemetry.addData("Step", step);
        if (shooterFaulted) telemetry.addLine("OUTTAKE STOPPED: encoder reads backwards");
        telemetry.update();
    }

    private DcMotor driveMotor(String name, DcMotorSimple.Direction direction) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(direction);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    private DcMotor motor(String name, boolean reversed) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }
}
