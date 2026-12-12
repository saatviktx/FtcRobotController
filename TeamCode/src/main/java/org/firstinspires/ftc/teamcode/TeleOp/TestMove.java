package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "MOVEPLEASE")
public class TestMove extends LinearOpMode {

    private DcMotor frontleft, frontright, backleft, backright;
    private DcMotor intake, transfer, turret;
    private IMU imu;

    static final boolean IS_MECANUM = true;

    static final double TICKS_PER_MOTOR_REV = 537.7;
    static final double WHEEL_DIAMETER_INCHES = 3.78;
    static final double feedSpeed = 1.0;
    static final double TICKS_PER_INCH = TICKS_PER_MOTOR_REV / (WHEEL_DIAMETER_INCHES * Math.PI);

    // Smooth power ramp rate per second (adjust higher for snappier response)
    private static final double MAX_ACCEL_PER_SEC = 500.0;
    private static final double DEADZONE = 0.05;

    private double currentFlPower = 0.0;
    private double currentBlPower = 0.0;
    private double currentFrPower = 0.0;
    private double currentBrPower = 0.0;

    @Override
    public void runOpMode() {
        frontleft  = hardwareMap.get(DcMotor.class, "frontleft");
        frontright = hardwareMap.get(DcMotor.class, "frontright");
        backleft   = hardwareMap.get(DcMotor.class, "backleft");
        backright  = hardwareMap.get(DcMotor.class, "backright");

        intake   = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        turret   = hardwareMap.get(DcMotor.class, "turret");

        frontleft.setDirection(DcMotorSimple.Direction.REVERSE);
        backleft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontright.setDirection(DcMotorSimple.Direction.FORWARD);
        backright.setDirection(DcMotorSimple.Direction.FORWARD);

        setMotorMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setMotorMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setMotorZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setPower(0.0);

        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setPower(0.0);

        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setPower(0.0);

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);
        imu.resetYaw();

        telemetry.addData("Status", "Initialized. Press Start for TeleOp.");
        telemetry.update();

        ElapsedTime loopTimer = new ElapsedTime();

        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {
            double dt = Math.min(loopTimer.seconds(), 0.1);
            loopTimer.reset();
            double maxStep = MAX_ACCEL_PER_SEC * dt;

            double turretPower = 0.0;

            if (gamepad1 != null) {
                if (gamepad1.back) {
                    imu.resetYaw();
                }

                double speedMultiplier = 1.0;

                // Both joysticks forward = +forward, both backward = -forward
                double leftForward  = scaledDeadzone(-gamepad1.left_stick_y);
                double rightForward = scaledDeadzone(-gamepad1.right_stick_y);
                double forward = clamp((leftForward + rightForward) * 0.5, -1.0, 1.0);

                // Left stick forward + right stick backward = turn left (+rotate)
                // Right stick forward + left stick backward = turn right (-rotate)
                double rotate = clamp((leftForward - rightForward) * 0.5, -1.0, 1.0);

                // Right bumper = strafe right (+1.0), Left bumper = strafe left (-1.0)
                double strafe = 0.0;
                if (gamepad1.right_bumper && !gamepad1.left_bumper) {
                    strafe = 1.0;
                } else if (gamepad1.left_bumper && !gamepad1.right_bumper) {
                    strafe = -1.0;
                }

                if (IS_MECANUM) {
                    mecanumDrive(forward * speedMultiplier, strafe * speedMultiplier, rotate * speedMultiplier, maxStep);
                } else {
                    double denom = Math.max(Math.abs(forward) + Math.abs(rotate), 1.0);
                    double targetFl = clamp(((forward + rotate) / denom) * speedMultiplier, -1.0, 1.0);
                    double targetBl = clamp(((forward + rotate) / denom) * speedMultiplier, -1.0, 1.0);
                    double targetFr = clamp(((forward - rotate) / denom) * speedMultiplier, -1.0, 1.0);
                    double targetBr = clamp(((forward - rotate) / denom) * speedMultiplier, -1.0, 1.0);

                    currentFlPower = slewTowards(currentFlPower, targetFl, maxStep);
                    currentBlPower = slewTowards(currentBlPower, targetBl, maxStep);
                    currentFrPower = slewTowards(currentFrPower, targetFr, maxStep);
                    currentBrPower = slewTowards(currentBrPower, targetBr, maxStep);

                    frontleft.setPower(currentFlPower);
                    backleft.setPower(currentBlPower);
                    frontright.setPower(currentFrPower);
                    backright.setPower(currentBrPower);
                }

                // --- INTAKE ("intake": A = in) ---
                double intakePower = gamepad1.a ? 1.0 : 0.0;
                intake.setPower(intakePower);
                telemetry.addData("Intake Power", "%.2f", intakePower);

                // --- TRANSFER ("transfer": A = feed) ---
                double transferPower = gamepad1.a ? clamp(feedSpeed, -1.0, 1.0) : 0.0;
                transfer.setPower(transferPower);

                // --- TURRET ---
                boolean rightHeld = gamepad1.right_trigger > 0.15 || gamepad1.dpad_right;
                boolean leftHeld  = gamepad1.left_trigger > 0.15 || gamepad1.dpad_left;
                if (rightHeld && !leftHeld) {
                    turretPower = 1.0;
                } else if (leftHeld && !rightHeld) {
                    turretPower = -1.0;
                }
                turret.setPower(turretPower);
            }

            telemetry.addData("Gamepad 1 Connected", gamepad1 != null);
            telemetry.addData("Heading (Deg)", "%.1f", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.addData("Turret Power", "%.2f", turretPower);
            telemetry.addData("FL Encoder", frontleft.getCurrentPosition());
            telemetry.addData("FR Encoder", frontright.getCurrentPosition());
            telemetry.update();
        }

        stopAllMotors();
    }

    private void mecanumDrive(double forward, double strafe, double rotate, double maxStep) {
        double targetFl = forward + strafe + rotate;
        double targetFr = forward - strafe - rotate;
        double targetBl = forward - strafe + rotate;
        double targetBr = forward + strafe - rotate;

        double max = Math.max(Math.abs(targetFl), Math.abs(targetFr));
        max = Math.max(max, Math.abs(targetBl));
        max = Math.max(max, Math.abs(targetBr));

        if (max > 1.0) {
            targetFl /= max;
            targetFr /= max;
            targetBl /= max;
            targetBr /= max;
        }

        currentFlPower = slewTowards(currentFlPower, clamp(targetFl, -1.0, 1.0), maxStep);
        currentFrPower = slewTowards(currentFrPower, clamp(targetFr, -1.0, 1.0), maxStep);
        currentBlPower = slewTowards(currentBlPower, clamp(targetBl, -1.0, 1.0), maxStep);
        currentBrPower = slewTowards(currentBrPower, clamp(targetBr, -1.0, 1.0), maxStep);

        frontleft.setPower(currentFlPower);
        frontright.setPower(currentFrPower);
        backleft.setPower(currentBlPower);
        backright.setPower(currentBrPower);
    }

    private double scaledDeadzone(double v) {
        if (Math.abs(v) < DEADZONE) return 0.0;
        return Math.signum(v) * ((Math.abs(v) - DEADZONE) / (1.0 - DEADZONE));
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double slewTowards(double current, double target, double maxStep) {
        double diff = target - current;
        if (Math.abs(diff) <= maxStep) {
            return target;
        }
        return current + Math.signum(diff) * maxStep;
    }

    private void resetSlewState() {
        currentFlPower = 0.0;
        currentBlPower = 0.0;
        currentFrPower = 0.0;
        currentBrPower = 0.0;
    }

    private void stopAllMotors() {
        resetSlewState();
        frontleft.setPower(0.0);
        backleft.setPower(0.0);
        frontright.setPower(0.0);
        backright.setPower(0.0);
        intake.setPower(0.0);
        transfer.setPower(0.0);
        turret.setPower(0.0);
    }

    private void encoderNudge(double speed, double inches) {
        int deltaTicks = (int) Math.round(inches * TICKS_PER_INCH);

        setMotorMode(DcMotor.RunMode.RUN_TO_POSITION);

        frontleft.setTargetPosition(frontleft.getCurrentPosition() + deltaTicks);
        frontright.setTargetPosition(frontright.getCurrentPosition() + deltaTicks);
        backleft.setTargetPosition(backleft.getCurrentPosition() + deltaTicks);
        backright.setTargetPosition(backright.getCurrentPosition() + deltaTicks);

        double absSpeed = clamp(Math.abs(speed), 0.05, 1.0);
        frontleft.setPower(absSpeed);
        frontright.setPower(absSpeed);
        backleft.setPower(absSpeed);
        backright.setPower(absSpeed);

        while (opModeIsActive()
                && (frontleft.isBusy() || frontright.isBusy() || backleft.isBusy() || backright.isBusy())) {
            if (gamepad1 != null && (Math.abs(gamepad1.left_stick_y) > 0.15 || Math.abs(gamepad1.left_stick_x) > 0.15)) {
                break;
            }
            telemetry.addData("Nudge", "In progress...");
            telemetry.update();
            idle();
        }

        frontleft.setPower(0.0);
        frontright.setPower(0.0);
        backleft.setPower(0.0);
        backright.setPower(0.0);
        setMotorMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        resetSlewState();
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