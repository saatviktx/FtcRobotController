package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Mechanisms.B_Intake;


@TeleOp(name = "T_Control")
public class T_Control extends LinearOpMode {

    private DcMotorEx frontleft, frontright, backleft, backright;
    private IMU imu;

    // Use this to fix non-static error and incorporate intake mechanism
    private B_Intake intake = new B_Intake();

    // Toggle this to false if you have a standard 4-wheel Tank/Skid-Steer drivetrain
    static final boolean IS_MECANUM = true;

    // Encoder math (Example: goBILDA 312 RPM = 537.7 ticks/rev, 96mm = 3.78 in wheel)
    static final double TICKS_PER_MOTOR_REV = 537.7;
    static final double WHEEL_DIAMETER_INCHES = 3.78;
    static final double TICKS_PER_INCH = TICKS_PER_MOTOR_REV / (WHEEL_DIAMETER_INCHES * Math.PI);


    @Override
    public void runOpMode() {
        // 1. Hardware Mapping (must match your Robot Controller config exactly)
        frontleft  = hardwareMap.get(DcMotorEx.class, "frontleft");
        frontright = hardwareMap.get(DcMotorEx.class, "frontright");
        backleft   = hardwareMap.get(DcMotorEx.class, "backleft");
        backright  = hardwareMap.get(DcMotorEx.class, "backright");

        // Left side reversed so positive power moves all wheels forward
        frontleft.setDirection(DcMotorEx.Direction.REVERSE);
        backleft.setDirection(DcMotorEx.Direction.REVERSE);
        frontright.setDirection(DcMotorEx.Direction.FORWARD);
        backright.setDirection(DcMotorEx.Direction.FORWARD);

        // RUN_USING_ENCODER uses motor encoders to keep wheel speeds consistent as battery drops
        setMotorMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        setMotorMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        setMotorZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        // 2. Initialize Built-in Control Hub IMU
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);
        imu.resetYaw();

        telemetry.addData("Status", "Initialized. Press Start for TeleOp.");
        telemetry.update();

        intake.init(hardwareMap); //includes iMotor in code

        waitForStart();

        while (opModeIsActive()) {
            // Reset IMU forward direction anytime driver presses Start/Options + A (or just Back/Share)
            if (gamepad1.back) {
                imu.resetYaw();
            }

            // Slow-mode toggle while holding Left Bumper for precise scoring
            double speedMultiplier = gamepad1.left_bumper ? 0.2 : 0.6;

            if (IS_MECANUM) {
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

                // --- INTAKE CONTROLS ---
                intake.IntakeControls(gamepad1, telemetry);

            }

            // OPTIONAL: Press 'A' on gamepad1 to trigger a 12-inch encoder nudge forward
            // (Driver can cancel anytime by moving left stick)
            if (gamepad1.dpad_up) {
                encoderNudge(0.4, 12.0);
            }

            telemetry.addData("Heading (Deg)", "%.1f", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.addData("FL Encoder", frontleft.getCurrentPosition());
            telemetry.addData("FR Encoder", frontright.getCurrentPosition());
            telemetry.update();
        }
    }

    /**
     * Optional helper: Drives a set distance in inches using encoders,
     * but immediately aborts if the driver touches the left joystick.
     */
    private void encoderNudge(double speed, double inches) {
        int targetTicks = (int) (inches * TICKS_PER_INCH);

        setMotorMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        frontleft.setTargetPosition(targetTicks);
        frontright.setTargetPosition(targetTicks);
        backleft.setTargetPosition(targetTicks);
        backright.setTargetPosition(targetTicks);
        setMotorMode(DcMotorEx.RunMode.RUN_TO_POSITION);

        frontleft.setPower(speed);
        frontright.setPower(speed);
        backleft.setPower(speed);
        backright.setPower(speed);

        while (opModeIsActive() && frontleft.isBusy() && frontright.isBusy()) {
            // Driver override: cancel immediately if driver pushes stick
            if (Math.abs(gamepad1.left_stick_y) > 0.15 || Math.abs(gamepad1.left_stick_x) > 0.15) {
                break;
            }
        }

        // Return control cleanly back to normal encoder-regulated gamepad driving
        frontleft.setPower(0);
        frontright.setPower(0);
        backleft.setPower(0);
        backright.setPower(0);
        setMotorMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    private void setMotorMode(DcMotorEx.RunMode mode) {
        frontleft.setMode(mode);
        frontright.setMode(mode);
        backleft.setMode(mode);
        backright.setMode(mode);
    }

    private void setMotorZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior behavior) {
        frontleft.setZeroPowerBehavior(behavior);
        frontright.setZeroPowerBehavior(behavior);
        backleft.setZeroPowerBehavior(behavior);
        backright.setZeroPowerBehavior(behavior);
    }
}
