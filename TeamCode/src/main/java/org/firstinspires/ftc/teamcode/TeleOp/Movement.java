package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Movement", group = "Linear OpMode")
public class Movement extends LinearOpMode {

    private DcMotor frontleft, frontright, backleft, backright;
    private IMU imu;

    @Override
    public void runOpMode() {

        frontleft  = hardwareMap.get(DcMotor.class, "frontleft");
        frontright = hardwareMap.get(DcMotor.class, "frontright");
        backleft   = hardwareMap.get(DcMotor.class, "backleft");
        backright  = hardwareMap.get(DcMotor.class, "backright");
        imu        = hardwareMap.get(IMU.class, "imu");

        // --- IMU orientation: verify your hub is mounted this way ---
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        ));
        imu.initialize(parameters);

        // --- Motor directions: left side reversed, right side forward ---
        frontleft.setDirection(DcMotor.Direction.REVERSE);
        backleft.setDirection(DcMotor.Direction.REVERSE);
        frontright.setDirection(DcMotor.Direction.FORWARD);
        backright.setDirection(DcMotor.Direction.FORWARD);

        // --- Smooth velocity control + brake at zero ---
        frontleft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontright.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backleft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backright.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("BioBuzz TeleOp ready. Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {

            double y  = -gamepad1.left_stick_y;   // forward/back
            double x  =  gamepad1.left_stick_x;   // strafe
            double rx =  gamepad1.right_stick_x;  // turn

            y  = deadzone(y);
            x  = deadzone(x);
            rx = deadzone(rx);

            if (gamepad1.options) imu.resetYaw();

            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // Field-centric rotation: use POSITIVE heading
            double rotX = x * Math.cos(botHeading) - y * Math.sin(botHeading);
            double rotY = x * Math.sin(botHeading) + y * Math.cos(botHeading);

            // Mecanum mixing with LEFT-SIDE FORWARD FLIPPED
            // Because left motors are REVERSE, forward motion for the left side
            // must be -rotY, while the right side uses +rotY.
            double frontleftPower  = -rotY + rotX + rx;
            double backleftPower   = -rotY - rotX + rx;
            double frontrightPower =  rotY - rotX - rx;
            double backrightPower  =  rotY + rotX - rx;

            // Sum-of-abs normalization (preserves wheel ratios)
            double denom = Math.max(
                    Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx),
                    1.0
            );
            frontleftPower  /= denom;
            backleftPower   /= denom;
            frontrightPower /= denom;
            backrightPower  /= denom;

            frontleft.setPower(frontleftPower);
            backleft.setPower(backleftPower);
            frontright.setPower(frontrightPower);
            backright.setPower(backrightPower);

            telemetry.addData("Heading (deg)", Math.toDegrees(botHeading));
            telemetry.addData("FL/BL", "%.2f / %.2f", frontleftPower, backleftPower);
            telemetry.addData("FR/BR", "%.2f / %.2f", frontrightPower, backrightPower);
            telemetry.update();
        }
    }

    private double deadzone(double v) {
        return Math.abs(v) < 0.05 ? 0.0 : v;
    }
}