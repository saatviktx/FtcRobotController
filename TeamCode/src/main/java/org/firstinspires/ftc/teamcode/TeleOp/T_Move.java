package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Disabled
@TeleOp(name = "testMove", group = "Drive")
public class T_Move extends LinearOpMode {

    private DcMotor frontleft;
    private DcMotor frontright;
    private DcMotor backleft;
    private DcMotor backright;

    @Override
    public void runOpMode() {
        frontleft  = hardwareMap.get(DcMotor.class, "frontleft");
        frontright = hardwareMap.get(DcMotor.class, "frontright");
        backleft   = hardwareMap.get(DcMotor.class, "backleft");
        backright  = hardwareMap.get(DcMotor.class, "backright");

        // Motors on opposite sides face opposite directions, so one side usually needs REVERSE.
        // Test forward movement first; if a wheel goes backward, flip its direction below.
        frontleft.setDirection(DcMotorSimple.Direction.FORWARD);
        backleft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontright.setDirection(DcMotorSimple.Direction.REVERSE);
        backright.setDirection(DcMotorSimple.Direction.REVERSE);

        // Brake when joysticks return to zero so the robot stops cleanly
        frontleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Gamepad left stick Y is inverted (-1 up, +1 down), so negate it for forward
            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            // Optional slow mode while holding left bumper
            double speedScale = gamepad1.left_bumper ? 0.5 : 1.0;
            drive *= speedScale;
            strafe *= speedScale;
            turn *= speedScale;

            // Mecanum wheel mixing equations
            double flPower = drive + strafe + turn;
            double blPower = drive - strafe + turn;
            double frPower = drive - strafe - turn;
            double brPower = drive + strafe - turn;

            // Normalize powers so no motor exceeds 1.0 and movement ratios stay intact
            double maxPower = Math.max(
                    Math.max(Math.abs(flPower), Math.abs(blPower)),
                    Math.max(Math.abs(frPower), Math.abs(brPower))
            );
            if (maxPower > 1.0) {
                flPower /= maxPower;
                blPower /= maxPower;
                frPower /= maxPower;
                brPower /= maxPower;
            }

            frontleft.setPower(flPower);
            backleft.setPower(blPower);
            frontright.setPower(frPower);
            backright.setPower(brPower);

            telemetry.addData("FL / FR", "%.2f / %.2f", flPower, frPower);
            telemetry.addData("BL / BR", "%.2f / %.2f", blPower, brPower);
            telemetry.update();
        }
    }
}