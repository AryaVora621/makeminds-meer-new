package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Robot Centric Drive", group = "Drive")
public class RobotCentricDrive extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, HardwareNames.FRONT_LEFT);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, HardwareNames.FRONT_RIGHT);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, HardwareNames.BACK_LEFT);
        DcMotor backRight = hardwareMap.get(DcMotor.class, HardwareNames.BACK_RIGHT);

        // Most mecanum drivetrains need the left side reversed.
        // If the robot spins or strafes when you push forward, flip these.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[] {frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.addLine("Ready. Left stick = drive/strafe, right stick X = turn, hold right bumper = slow");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y; // stick Y is negative when pushed forward
            double x = gamepad1.left_stick_x * 1.1; // counteract imperfect strafing
            double rx = gamepad1.right_stick_x;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double speed = gamepad1.right_bumper ? 0.4 : 1.0;

            double fl = (y + x + rx) / denominator * speed;
            double bl = (y - x + rx) / denominator * speed;
            double fr = (y - x - rx) / denominator * speed;
            double br = (y + x - rx) / denominator * speed;

            frontLeft.setPower(fl);
            backLeft.setPower(bl);
            frontRight.setPower(fr);
            backRight.setPower(br);

            telemetry.addData("frontLeft", "%.2f", fl);
            telemetry.addData("frontRight", "%.2f", fr);
            telemetry.addData("backLeft", "%.2f", bl);
            telemetry.addData("backRight", "%.2f", br);
            telemetry.update();
        }
    }
}
