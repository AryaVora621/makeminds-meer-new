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
 * Outtake (shooter) speed control tuner, P and F only, one gamepad.
 *
 *   power = F * targetRPM + P * (targetRPM - measuredRPM)
 *
 * gamepad1:
 *   A                    outtake on/off (OFF at start)
 *   D-pad up / down      target RPM +100 / -100
 *   D-pad right / left   F up / down by 1% (hold to repeat)
 *   right / left bumper  P up / down by 0.0001 (hold to repeat)
 *   Y                    P back to 0
 *   right trigger (held) open the gate and feed balls, to test a shot
 *
 * Values reset when the OpMode restarts: type the final F and P into OUTTAKE_F and OUTTAKE_P in GamepadAntiDrive.
 */
@TeleOp(name = "Outtake PF Tuner", group = "Tuning")
public class OuttakePFTuner extends LinearOpMode {

    // ---- starts from the values in GamepadAntiDrive (edit them there) ----
    static final double START_F = GamepadAntiDrive.OUTTAKE_F;
    static final double START_P = GamepadAntiDrive.OUTTAKE_P;
    static final double START_TARGET_RPM = GamepadAntiDrive.SHOOT_RPM;

    // ---- limits / steps ----
    static final double TICKS_PER_REV = 28;     // from Sigmaz: motor encoder, 1:1 to the wheel
    static final double MAX_TARGET_RPM = 5000;  // Sigmaz hard ceiling
    static final double RPM_STEP = 100;
    static final double F_STEP_FRACTION = 0.01;
    static final double P_STEP = 0.0001;
    static final double REPEAT_DELAY_S = 0.4;
    static final double REPEAT_EVERY_S = 0.1;
    static final double BACKWARDS_RPM = -200;   // encoder reading this far below 0 while powered = cut power

    private final ElapsedTime clock = new ElapsedTime();

    @Override
    public void runOpMode() {
        DcMotorEx shooterA = shooterMotor(HardwareNames.SHOOTER_A, GamepadAntiDrive.SHOOTER_A_REVERSED);
        DcMotorEx shooterB = shooterMotor(HardwareNames.SHOOTER_B, GamepadAntiDrive.SHOOTER_B_REVERSED);
        DcMotor intake = feedMotor(HardwareNames.INTAKE, GamepadAntiDrive.INTAKE_REVERSED);
        DcMotor transfer = feedMotor(HardwareNames.TRANSFER, GamepadAntiDrive.TRANSFER_REVERSED);
        Servo gate = hardwareMap.get(Servo.class, HardwareNames.GATE_SERVO);
        if (gate instanceof PwmControl) {
            ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(GamepadAntiDrive.GATE_PWM_MIN_US, GamepadAntiDrive.GATE_PWM_MAX_US));
        }
        gate.setDirection(GamepadAntiDrive.GATE_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        double f = START_F;
        double p = START_P;
        double target = START_TARGET_RPM;
        boolean on = false;
        boolean faulted = false;

        Button a = new Button(), y = new Button(), up = new Button(), down = new Button();
        Button fUp = new Button(), fDown = new Button(), pUp = new Button(), pDown = new Button();

        telemetry.addLine("Outtake PF Tuner ready. Press A after PLAY to spin up.");
        telemetry.update();
        waitForStart();
        clock.reset();

        while (opModeIsActive()) {
            if (a.pressed(gamepad1.a, false)) { on = !on; faulted = false; }
            if (up.pressed(gamepad1.dpad_up, false)) target = Math.min(MAX_TARGET_RPM, target + RPM_STEP);
            if (down.pressed(gamepad1.dpad_down, false)) target = Math.max(0, target - RPM_STEP);
            if (fUp.pressed(gamepad1.dpad_right, true)) f *= 1 + F_STEP_FRACTION;
            if (fDown.pressed(gamepad1.dpad_left, true)) f *= 1 - F_STEP_FRACTION;
            if (pUp.pressed(gamepad1.right_bumper, true)) p += P_STEP;
            if (pDown.pressed(gamepad1.left_bumper, true)) p = Math.max(0, p - P_STEP);
            if (y.pressed(gamepad1.y, false)) p = 0;

            double rpm = shooterA.getVelocity() * 60.0 / TICKS_PER_REV;
            double error = target - rpm;

            double power = 0;
            if (on && !faulted) {
                power = clamp(f * target + p * error, 0, 1);
                if (rpm < BACKWARDS_RPM) {
                    faulted = true;
                    power = 0;
                }
            }
            shooterA.setPower(power);
            shooterB.setPower(power);

            boolean shoot = gamepad1.right_trigger > GamepadAntiDrive.TRIGGER_PRESS_THRESHOLD;
            gate.setPosition(GamepadAntiDrive.degToPosition(shoot ? GamepadAntiDrive.GATE_OPEN_DEG : GamepadAntiDrive.GATE_CLOSED_DEG));
            intake.setPower(shoot ? GamepadAntiDrive.INTAKE_POWER : 0);
            transfer.setPower(shoot ? GamepadAntiDrive.TRANSFER_POWER : 0);

            if (faulted) {
                telemetry.addLine("STOPPED: encoder reads BACKWARDS. Flip SHOOTER_A_REVERSED or check the encoder cable. Press A to retry.");
            }
            telemetry.addData("Outtake", on ? "ON" : "OFF  (press A)");
            telemetry.addData("Target RPM", "%.0f", target);
            telemetry.addData("Measured RPM", "%.0f", rpm);
            telemetry.addData("Error RPM", "%.0f", error);
            telemetry.addData("Power", "%.3f", power);
            telemetry.addData("F", "%.8f", f);
            telemetry.addData("P", "%.6f", p);
            telemetry.addData("Gate", shoot ? "OPEN (feeding)" : "CLOSED");
            telemetry.update();
        }

        shooterA.setPower(0);
        shooterB.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
    }

    private DcMotorEx shooterMotor(String name, boolean reversed) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    private DcMotor feedMotor(String name, boolean reversed) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** True once per press; with repeat, also true every REPEAT_EVERY_S after being held REPEAT_DELAY_S. */
    private class Button {
        private boolean wasDown;
        private double downSince, lastFire;

        boolean pressed(boolean down, boolean repeat) {
            double now = clock.seconds();
            boolean fire = false;
            if (down && !wasDown) {
                fire = true;
                downSince = now;
                lastFire = now;
            } else if (down && repeat && now - downSince >= REPEAT_DELAY_S && now - lastFire >= REPEAT_EVERY_S) {
                fire = true;
                lastFire = now;
            }
            wasDown = down;
            return fire;
        }
    }
}
