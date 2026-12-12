package org.firstinspires.ftc.teamcode.TeleOp;

import static org.firstinspires.ftc.teamcode.TeleOp.T_Control.feedSpeed;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "T_Move")
public class T_Move extends LinearOpMode {

    private DcMotor frontleft, frontright, backleft, backright;
    private DcMotor intake, transfer, turret;
    private IMU imu;
    private VoltageSensor batterySensor;

    // Toggle this to false if you have a standard 4-wheel Tank/Skid-Steer drivetrain
    static final boolean IS_MECANUM = true;

    // Encoder math (Example: REV Ultraplanetary Motors)
    static final double BASE_CORE_TICKS = 28.0;
    static final double GEAR_RATIO = (68.0 / 13.0) * (84.0 / 29.0);
    static final double TICKS_PER_MOTOR_REV = BASE_CORE_TICKS * GEAR_RATIO;
    static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;
    static final double TICKS_PER_INCH = TICKS_PER_MOTOR_REV / (WHEEL_DIAMETER_INCHES * Math.PI);

    // Low-voltage threshold (set lower than 12V for your low-voltage / sag testing)
    private static final double LOW_VOLTAGE_THRESHOLD = 8.5;

    // Slew-rate ramping (max power change per second) to prevent battery voltage drops
    private static final double MAX_ACCEL_PER_SEC = 100.0;
    private double currentFlPower = 0.0;
    private double currentBlPower = 0.0;
    private double currentFrPower = 0.0;
    private double currentBrPower = 0.0;

    @Override
    public void runOpMode() {
        // 1. Hardware Mapping (matches your Robot Controller config)
        frontleft  = hardwareMap.get(DcMotor.class, "frontleft");
        frontright = hardwareMap.get(DcMotor.class, "frontright");
        backleft   = hardwareMap.get(DcMotor.class, "backleft");
        backright  = hardwareMap.get(DcMotor.class, "backright");

        intake   = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        turret   = hardwareMap.get(DcMotor.class, "turret");

        // Safely grab built-in hub voltage sensor if present
        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            batterySensor = hardwareMap.voltageSensor.iterator().next();
        }

        // Left side reversed so positive power moves all wheels forward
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

        // 2. Initialize Built-in Control Hub IMU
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
            double maxStep = Math.max(MAX_ACCEL_PER_SEC * dt, 0.5);

            double turretPower = 0.0;
            double currentVoltage = (batterySensor != null) ? batterySensor.getVoltage() : -1.0;

            // Kept within [-1.0, 1.0] (raise toward 0.8-1.0 once voltage stability is verified)
            double speedMultiplier = 0.6;
            boolean lowVoltageActive = currentVoltage > 0.5 && currentVoltage < LOW_VOLTAGE_THRESHOLD;

            if (lowVoltageActive) {
                speedMultiplier = 0.3;
                telemetry.addData("Voltage Warning", "Below %.1fV!", LOW_VOLTAGE_THRESHOLD);
            }

            if (gamepad1 != null) {
                // Reset IMU forward direction anytime driver presses Back/Share
                if (gamepad1.back) {
                    imu.resetYaw();
                }

                double targetFl = 0.0;
                double targetBl = 0.0;
                double targetFr = 0.0;
                double targetBr = 0.0;

                if (IS_MECANUM) {
                    // --- FIELD-CENTRIC MECANUM DRIVE (Uses Control Hub IMU) ---
                    double y  = deadzone(-gamepad1.left_stick_y);
                    double x  = deadzone(gamepad1.left_stick_x) * 1.1;
                    double rx = deadzone(gamepad1.right_stick_x);

                    double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                    double rotX = x * Math.cos(botHeading) - y * Math.sin(botHeading);
                    double rotY = x * Math.sin(botHeading) + y * Math.cos(botHeading);

                    double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);
                    targetFl = clamp(((rotY + rotX + rx) / denominator) * speedMultiplier, -1.0, 1.0);
                    targetBl = clamp(((rotY - rotX + rx) / denominator) * speedMultiplier, -1.0, 1.0);
                    targetFr = clamp(((rotY - rotX - rx) / denominator) * speedMultiplier, -1.0, 1.0);
                    targetBr = clamp(((rotY + rotX - rx) / denominator) * speedMultiplier, -1.0, 1.0);
                }

                currentFlPower = slewTowards(currentFlPower, targetFl, maxStep);
                currentBlPower = slewTowards(currentBlPower, targetBl, maxStep);
                currentFrPower = slewTowards(currentFrPower, targetFr, maxStep);
                currentBrPower = slewTowards(currentBrPower, targetBr, maxStep);

                frontleft.setPower(currentFlPower);
                backleft.setPower(currentBlPower);
                frontright.setPower(currentFrPower);
                backright.setPower(currentBrPower);

                // --- INTAKE ("intake": B = in) ---
                double intakePower = 0.0;
                if (gamepad1.b) {
                    intakePower = lowVoltageActive ? 0.4 : 0.8;
                }
                intake.setPower(intakePower);
                telemetry.addData("Intake Power", "%.2f", intakePower);

                // --- TRANSFER ("transfer": A = feed) ---
                double transferPower = 0.0;
                if (gamepad1.a) {
                    double maxTransfer = lowVoltageActive ? 0.35 : 0.7;
                    transferPower = clamp(feedSpeed, -maxTransfer, maxTransfer);
                }
                transfer.setPower(transferPower);

                // --- TURRET AT MAX SPEED ("turret": Right Trigger / D-Pad Right = +1.0, Left Trigger / D-Pad Left = -1.0) ---
                boolean rightHeld = gamepad1.right_trigger > 0.15 || gamepad1.dpad_right;
                boolean leftHeld  = gamepad1.left_trigger > 0.15 || gamepad1.dpad_left;
                double maxTurret = lowVoltageActive ? 0.4 : 0.8;
                if (rightHeld && !leftHeld) {
                    turretPower = maxTurret;
                } else if (leftHeld && !rightHeld) {
                    turretPower = -maxTurret;
                }
                turret.setPower(turretPower);
            }

            telemetry.addData("Gamepad 1 Connected", gamepad1 != null);
            telemetry.addData("Battery Voltage", "%.2f V", currentVoltage);
            telemetry.addData("Low Voltage Mode", lowVoltageActive);
            telemetry.addData("Heading (Deg)", "%.1f", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.addData("Turret Power", "%.2f", turretPower);
            telemetry.addData("FL Encoder", frontleft.getCurrentPosition());
            telemetry.addData("FR Encoder", frontright.getCurrentPosition());
            telemetry.update();
        }

        stopAllMotors();
    }

    private double deadzone(double v) {
        return Math.abs(v) < 0.05 ? 0.0 : v;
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

        int targetFl = frontleft.getCurrentPosition() + deltaTicks;
        int targetFr = frontright.getCurrentPosition() + deltaTicks;
        int targetBl = backleft.getCurrentPosition() + deltaTicks;
        int targetBr = backright.getCurrentPosition() + deltaTicks;

        frontleft.setTargetPosition(targetFl);
        frontright.setTargetPosition(targetFr);
        backleft.setTargetPosition(targetBl);
        backright.setTargetPosition(targetBr);

        setMotorMode(DcMotor.RunMode.RUN_TO_POSITION);

        double absSpeed = Math.abs(speed);
        frontleft.setPower(absSpeed);
        frontright.setPower(absSpeed);
        backleft.setPower(absSpeed);
        backright.setPower(absSpeed);

        while (opModeIsActive() && frontleft.isBusy() && frontright.isBusy()) {
            if (gamepad1 != null && (Math.abs(gamepad1.left_stick_y) > 0.15 || Math.abs(gamepad1.left_stick_x) > 0.15)) {
                break;
            }
            telemetry.addData("Nudge", "In progress...");
            telemetry.update();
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