package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Robot-centric driving plus intake, transfer, outtake (shooter) and gate, all on gamepad1.
 *
 *   left stick     drive forward/back and strafe left/right (robot-centric)
 *   right stick X  turn
 *   right bumper   press: intake + transfer on/off (off at start), at 75 percent power; full power while the gate is open
 *   left bumper    press: outtake on/off (ON at start, holds SHOOT_RPM with P + F speed control)
 *   right trigger  held down: gate open; intake/transfer run at GATE_OPEN_PAUSE_POWER for GATE_OPEN_PAUSE_S,
 *                  then feed at full power; released: gate closed
 */
@TeleOp(name = "GamepadAntiDrive", group = "TeleOp")
public class GamepadAntiDrive extends LinearOpMode {

    // ---- constants (from MakEMinds_Sigmaz, branch kriday_v2) ----
    static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction BACK_LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    static final boolean INTAKE_REVERSED = false;
    static final boolean TRANSFER_REVERSED = true;   // shares the intake's axle, must turn it the same way
    static final double INTAKE_POWER = 1.0;
    static final double TRANSFER_POWER = 1.0;        // same as intake: they share an axle

    static final boolean SHOOTER_A_REVERSED = false;
    static final boolean SHOOTER_B_REVERSED = true;  // PLACEHOLDER in Sigmaz: not confirmed on the robot
    static final double SHOOT_RPM = 2300;
    static final double OUTTAKE_F = 0.00020731;      // power per RPM, tuned with Outtake PF Tuner
    static final double OUTTAKE_P = 0.002100;        // power per RPM of error, tuned with Outtake PF Tuner
    static final double SHOOTER_TICKS_PER_REV = 28;  // shooterA encoder, 1:1 to the wheel (Sigmaz)
    static final double SHOOTER_BACKWARDS_RPM = -200; // encoder this far below 0 while powered = cut power

    static final boolean GATE_REVERSED = false;      // PLACEHOLDER in Sigmaz
    static final double GATE_OPEN_DEG = 0;
    static final double GATE_CLOSED_DEG = 80;
    static final double GATE_TRAVEL_DEG = 255;       // Axon: 255 deg over 500-2500 us
    static final double GATE_PWM_MIN_US = 500;
    static final double GATE_PWM_MAX_US = 2200;

    static final double TRIGGER_PRESS_THRESHOLD = 0.5;

    // ---- gate-open pause: intake/transfer power for the first moments after the gate opens ----
    static final double GATE_OPEN_PAUSE_S = 0.5;     // how long, seconds (0 = no pause)
    static final double GATE_OPEN_PAUSE_POWER = 0.0; // intake/transfer power during the pause (0 = stopped)

    protected double shootRpm() { return SHOOT_RPM; }
    // Owner 2026-12-19: run the intake 25 percent slower all the time, full power only while shooting (gate open).
    static final double INTAKE_IDLE_SCALE = 0.75;
    /** Last measured flywheel speed, for subclasses that decide when a shot is ready. */
    protected double lastShooterRpm;
    /** What opens the gate and feeds. Subclasses may move it to another control or add an automatic shot. */
    protected boolean shootRequested() { return gamepad1.right_trigger > TRIGGER_PRESS_THRESHOLD; }

    protected void initializeDriveAssist() {}
    protected boolean driveAssist(double forward, double strafe, double turn) { return false; }
    protected void stopDriveAssist() {}

    @Override
    public void runOpMode() {
        DcMotor frontLeft = driveMotor(HardwareNames.FRONT_LEFT, FRONT_LEFT_DIRECTION);
        DcMotor frontRight = driveMotor(HardwareNames.FRONT_RIGHT, FRONT_RIGHT_DIRECTION);
        DcMotor backLeft = driveMotor(HardwareNames.BACK_LEFT, BACK_LEFT_DIRECTION);
        DcMotor backRight = driveMotor(HardwareNames.BACK_RIGHT, BACK_RIGHT_DIRECTION);

        DcMotor intake = motor(HardwareNames.INTAKE, INTAKE_REVERSED);
        DcMotor transfer = motor(HardwareNames.TRANSFER, TRANSFER_REVERSED);
        DcMotorEx shooterA = (DcMotorEx) motor(HardwareNames.SHOOTER_A, SHOOTER_A_REVERSED);
        DcMotor shooterB = motor(HardwareNames.SHOOTER_B, SHOOTER_B_REVERSED);
        shooterA.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterA.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Servo gate = hardwareMap.get(Servo.class, HardwareNames.GATE_SERVO);
        if (gate instanceof PwmControl) {
            ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(GATE_PWM_MIN_US, GATE_PWM_MAX_US));
        }
        gate.setDirection(GATE_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        boolean intakeOn = false;
        boolean outtakeOn = true;
        boolean rightBumperWasDown = false;
        boolean leftBumperWasDown = false;
        boolean shooterFaulted = false;
        boolean gateWasOpen = false;
        ElapsedTime gateOpenTimer = new ElapsedTime();

        initializeDriveAssist();
        telemetry.addLine("Ready. Outtake starts ON at PLAY.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double forward = -gamepad1.left_stick_y; // stick Y is negative when pushed forward
            double strafe = gamepad1.left_stick_x;   // + = right
            double turn = gamepad1.right_stick_x;    // + = clockwise
            double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
            if (!driveAssist(forward, strafe, turn)) {
                frontLeft.setPower((forward + strafe + turn) / scale);
                frontRight.setPower((forward - strafe - turn) / scale);
                backLeft.setPower((forward - strafe + turn) / scale);
                backRight.setPower((forward + strafe - turn) / scale);
            }

            boolean rightBumper = gamepad1.right_bumper;
            boolean leftBumper = gamepad1.left_bumper;
            if (rightBumper && !rightBumperWasDown) intakeOn = !intakeOn;
            if (leftBumper && !leftBumperWasDown) {
                outtakeOn = !outtakeOn;
                shooterFaulted = false;
            }
            rightBumperWasDown = rightBumper;
            leftBumperWasDown = leftBumper;

            boolean gateOpen = shootRequested();
            if (gateOpen && !gateWasOpen) gateOpenTimer.reset();
            gateWasOpen = gateOpen;
            boolean pausing = gateOpen && gateOpenTimer.seconds() < GATE_OPEN_PAUSE_S;
            boolean feeding = intakeOn || gateOpen;

            if (pausing) {
                intake.setPower(GATE_OPEN_PAUSE_POWER);
                transfer.setPower(GATE_OPEN_PAUSE_POWER);
            } else {
                double feedScale = gateOpen ? 1.0 : INTAKE_IDLE_SCALE;
                intake.setPower(feeding ? INTAKE_POWER * feedScale : 0);
                transfer.setPower(feeding ? TRANSFER_POWER * feedScale : 0);
            }

            double shooterRpm = shooterA.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
            lastShooterRpm = shooterRpm;
            double outtakePower = 0;
            if (outtakeOn && !shooterFaulted) {
                outtakePower = OUTTAKE_F * shootRpm() + OUTTAKE_P * (shootRpm() - shooterRpm);
                outtakePower = Math.max(0.0, Math.min(1.0, outtakePower));
                if (shooterRpm < SHOOTER_BACKWARDS_RPM) {
                    shooterFaulted = true;
                    outtakePower = 0;
                }
            }
            shooterA.setPower(outtakePower);
            shooterB.setPower(outtakePower);

            gate.setPosition(degToPosition(gateOpen ? GATE_OPEN_DEG : GATE_CLOSED_DEG));

            telemetry.addData("Intake + transfer", pausing ? "PAUSED (gate opening)"
                    : feeding ? (gateOpen && !intakeOn ? "ON (feeding, gate open)" : "ON") : "OFF");
            if (shooterFaulted) {
                telemetry.addLine("OUTTAKE STOPPED: encoder reads backwards. Press left bumper twice to retry.");
            }
            telemetry.addData("Outtake", outtakeOn ? "ON" : "OFF");
            telemetry.addData("Outtake RPM", "%.0f / %.0f target, power %.2f", shooterRpm, shootRpm(), outtakePower);
            telemetry.addData("Gate", gateOpen ? "OPEN" : "CLOSED");
            telemetry.update();
        }

        stopDriveAssist();
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        shooterA.setPower(0);
        shooterB.setPower(0);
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

    static double degToPosition(double deg) {
        return Math.max(0.0, Math.min(1.0, deg / GATE_TRAVEL_DEG));
    }
}
