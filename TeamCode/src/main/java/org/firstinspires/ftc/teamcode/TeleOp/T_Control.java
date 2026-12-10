package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Mechanisms.B_Intake;
import org.firstinspires.ftc.teamcode.Mechanisms.B_Transfer;

@TeleOp(name = "T_Control")
public class T_Control extends LinearOpMode {

    private DcMotor frontleft, frontright, backleft, backright;
    private IMU imu;

    // Use this to fix non-static error and incorporate intake mechanism
    private B_Intake intake = new B_Intake();
    private B_Transfer transfer;

    // =========================================================================
    // ENCODER MATH: REV UltraPlanetary (5:1 + 3:1) + goBILDA Direct-Drive Mecanum
    // =========================================================================

    static final double feedSpeed = 0.6;

    @Override
    public void runOpMode() {
        // 1. Hardware Mapping (must match your Robot Controller config exactly)
        frontleft  = hardwareMap.get(DcMotor.class, "frontleft");
        frontright = hardwareMap.get(DcMotor.class, "frontright");
        backleft   = hardwareMap.get(DcMotor.class, "backleft");
        backright  = hardwareMap.get(DcMotor.class, "backright");

        // Left side reversed so positive power moves all wheels forward
        frontleft.setDirection(DcMotor.Direction.REVERSE);
        backleft.setDirection(DcMotor.Direction.REVERSE);
        frontright.setDirection(DcMotor.Direction.FORWARD);
        backright.setDirection(DcMotor.Direction.FORWARD);

        // RUN_USING_ENCODER uses motor encoders to keep wheel speeds consistent as battery drops
        setMotorMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);
        setMotorZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // 2. Initialize Built-in Control Hub IMU
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)); //check orientation!!!
        imu.initialize(parameters);
        imu.resetYaw();

        intake.init(hardwareMap); // includes intake in code
        transfer = new B_Transfer(hardwareMap, "transfer");

        telemetry.addData("Status", "Initialized. Press Start for TeleOp.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1 != null) {
                // Reset IMU forward direction anytime driver presses Back/Share
                if (gamepad1.back) {
                    imu.resetYaw();
                }

                double speedMultiplier = 0.8;

                // --- FIELD-CENTRIC MECANUM DRIVE (Uses Control Hub IMU) ---
                double y  = -gamepad1.left_stick_y; // Forward/Backward (negated because up is -1)
                double x  =  gamepad1.left_stick_x * 1.1; // Strafe Left/Right (1.1x counters strafe friction)
                double rx =  gamepad1.right_stick_x; // Rotate Left/Right

                // Rotate joystick vector by negative robot heading so "up" is always away from driver
                double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
                double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

                double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);
                double flPower = (rotY + rotX + rx) / denominator * speedMultiplier;
                double blPower = (rotY - rotX + rx) / denominator * speedMultiplier;
                double frPower = (rotY - rotX - rx) / denominator * speedMultiplier;
                double brPower = (rotY + rotX - rx) / denominator * speedMultiplier;

                frontleft.setPower(flPower);
                backleft.setPower(blPower);
                frontright.setPower(frPower);
                backright.setPower(brPower);

                // --- INTAKE & TRANSFER CONTROLS ---
                intake.IntakeControls(gamepad1, telemetry, feedSpeed);
                transfer.updateWithBButton(gamepad1, feedSpeed);
            } else {
                frontleft.setPower(0);
                backleft.setPower(0);
                frontright.setPower(0);
                backright.setPower(0);
                intake.IntakeControls(null, telemetry, feedSpeed);
                transfer.stop();
            }

            telemetry.addData("Gamepad 1 Connected", gamepad1 != null);
            telemetry.addData("Heading (Deg)", "%.1f", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.update();
        }

        //stop mechanisms when OpMode ends
        intake.IntakeControls(null, null, 0);
        transfer.stop();
    }


    private void setMotorMode(DcMotor.RunMode mode) {
        frontleft.setMode(mode);
        frontright.setMode(mode);
        backleft.setMode(mode);
        backright.setMode(mode);
    }

    private void setMotorZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        frontleft.setZeroPowerBehavior(behavior);
        frontright.setZeroPowerBehavior(behavior);
        backleft.setZeroPowerBehavior(behavior);
        backright.setZeroPowerBehavior(behavior);
    }
}