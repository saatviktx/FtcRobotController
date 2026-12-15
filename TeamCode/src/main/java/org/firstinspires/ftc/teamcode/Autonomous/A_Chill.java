package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;

@Autonomous(name = "Auton")
public class A_Chill extends LinearOpMode {

    // =========================================================================
    // 1. Wheel & Encoder Math (Converts inches into motor encoder ticks)
    // =========================================================================
    private static final double BASE_CORE_TICKS = 28.0;
    private static final double GEAR_RATIO = (68.0 / 13.0) * (84.0 / 29.0);
    private static final double TICKS_PER_MOTOR_REV = BASE_CORE_TICKS * GEAR_RATIO;
    private static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;
    private static final double WHEEL_CIRCUMFERENCE_INCHES = WHEEL_DIAMETER_INCHES * Math.PI;
    private static final double COUNTS_PER_INCH = TICKS_PER_MOTOR_REV / WHEEL_CIRCUMFERENCE_INCHES;

    // Strafing sideways on foam tiles loses traction; adjust this multiplier if sideways distance is off
    private static final double STRAFE_CORRECTION = 1.15;

    // =========================================================================
    // 2. Speeds, Powers, Timings & Limits
    // =========================================================================
    private static final double DEFAULT_DRIVE_SPEED = 0.70;
    private static final double DEFAULT_STRAFE_SPEED = 0.70;
    private static final double DEFAULT_TURN_SPEED = 0.65;
    private static final double SUSTAINED_HOLD_POWER = 0.15;

    // Flywheel uses velocity control (ticks per second); tune TARGET_FLYWHEEL_VELOCITY on your robot
    private static final double TARGET_FLYWHEEL_VELOCITY = 3000.0;
    private static final double DEFAULT_INTAKE_POWER = 0.70;
    private static final double DEFAULT_TRANSFER_POWER = 0.70;

    private static final double LOW_VOLTAGE_THRESHOLD = 8.5;
    private static final double HEADING_TOLERANCE_DEG = 1.5;
    private static final double TURN_ANGLE_DEG = 0.0; // Set a non-zero angle (e.g., 45.0 or -90.0) when a turn is needed

    private static final long AUTON_TOTAL_MS = 30000L;      // 4 drive motors stay active across 30,000 ms (30s)
    private static final long MECH_ACTIVE_MS = 22500L;      // Mechanisms run for 22,500 ms (clamped to 20,000-25,000 ms)
    private static final long SHOOT_SPINUP_MS = 800L;       // Let flywheel spin up before feeding
    private static final long SEGMENT_TIMEOUT_MS = 2500L;
    private static final long TURN_TIMEOUT_MS = 2000L;

    // =========================================================================
    // 3. Hardware & Match State Variables
    // =========================================================================
    private DcMotorEx frontleft, frontright, backleft, backright;
    private DcMotorEx turret, intake, transfer;
    private BNO055IMU imu;
    private VoltageSensor batterySensor;

    private long autonStartMs = 0L;
    private long autonEndMs = 0L;
    private long mechEndMs = 0L;
    private boolean mechanismsStopped = false;

    @Override
    public void runOpMode() {
        initHardware();

        telemetry.addLine("Auton Ready - Press INIT/PLAY");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            runAutonomousSequence();
        }

        // Always turn everything off cleanly when autonomous ends or stops
        stopAllMotors();
    }

    // =========================================================================
    // Main Autonomous Sequence
    // =========================================================================
    private void runAutonomousSequence() {
        autonStartMs = System.currentTimeMillis();

        // Clamp mechanism runtime strictly to the 20,000 - 25,000 ms requirement
        long safeMechMs = Math.max(20000L, Math.min(25000L, MECH_ACTIVE_MS));
        mechEndMs = autonStartMs + safeMechMs;
        autonEndMs = autonStartMs + AUTON_TOTAL_MS;
        mechanismsStopped = false;

        // Step 1: Spin up flywheel, then start intake and transfer
        startShootingSequence();

        // Step 2: Run movement segments in order while keeping mechanisms synced
        if (canContinue()) {
            moveMecanumInches(6.0, -18.0, activeStrafeSpeed(), SEGMENT_TIMEOUT_MS);
        }
        if (canContinue() && Math.abs(TURN_ANGLE_DEG) >= HEADING_TOLERANCE_DEG) {
            turnRelativeDegrees(TURN_ANGLE_DEG, activeTurnSpeed(), TURN_TIMEOUT_MS);
        }
        if (canContinue()) {
            moveMecanumInches(8.0, -24.0, activeStrafeSpeed(), SEGMENT_TIMEOUT_MS);
        }
        if (canContinue()) {
            moveMecanumInches(4.0, -6.0, activeDriveSpeed(), SEGMENT_TIMEOUT_MS);
        }

        // Step 3: Hold sustained drive power until the full 30,000 ms autonomous window finishes
        setDriveMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        while (canContinue()) {
            syncMechanisms();
            setDrivePower(activeSustainedPower());
            updateTelemetry("Sustained Drive Hold");
            idle();
        }

        stopMechanisms();
    }

    private boolean canContinue() {
        return opModeIsActive() && System.currentTimeMillis() < autonEndMs;
    }

    // =========================================================================
    // Shooting & Mechanism Control
    // =========================================================================
    private void startShootingSequence() {
        if (!canContinue() || System.currentTimeMillis() >= mechEndMs) return;

        // Start flywheel velocity control first so it has time to spin up
        turret.setVelocity(activeFlywheelVelocity());

        long spinupEnd = Math.min(System.currentTimeMillis() + SHOOT_SPINUP_MS, mechEndMs);
        while (opModeIsActive() && System.currentTimeMillis() < spinupEnd) {
            updateTelemetry("Flywheel Spinup");
            idle();
        }

        // Turn on intake and transfer together once the mechanism window is active
        syncMechanisms();
    }

    private void syncMechanisms() {
        if (mechanismsStopped || System.currentTimeMillis() >= mechEndMs) {
            stopMechanisms();
            return;
        }

        turret.setVelocity(activeFlywheelVelocity());
        intake.setPower(clamp(activeIntakePower(), -1.0, 1.0));
        transfer.setPower(clamp(activeTransferPower(), -1.0, 1.0));
    }

    private void stopMechanisms() {
        turret.setVelocity(0.0);
        turret.setPower(0.0);
        intake.setPower(0.0);
        transfer.setPower(0.0);
        mechanismsStopped = true;
    }

    // =========================================================================
    // Mecanum Translation & IMU Turning
    // =========================================================================
    private void moveMecanumInches(double forwardInches, double strafeInches, double maxSpeed, long timeoutMs) {
        if (!canContinue()) return;
        syncMechanisms();

        double forwardTicks = forwardInches * COUNTS_PER_INCH;
        double strafeTicks = strafeInches * COUNTS_PER_INCH * STRAFE_CORRECTION;

        // X-drive mecanum wheel formulas: forward > 0 is forward, strafe > 0 is right
        double rawFL = forwardTicks + strafeTicks;
        double rawFR = forwardTicks - strafeTicks;
        double rawBL = forwardTicks - strafeTicks;
        double rawBR = forwardTicks + strafeTicks;

        int targetFL = frontleft.getCurrentPosition() + (int) Math.round(rawFL);
        int targetFR = frontright.getCurrentPosition() + (int) Math.round(rawFR);
        int targetBL = backleft.getCurrentPosition() + (int) Math.round(rawBL);
        int targetBR = backright.getCurrentPosition() + (int) Math.round(rawBR);

        // Scale each wheel's power proportionally so all wheels arrive together
        double largestMove = Math.max(
                Math.max(Math.abs(rawFL), Math.abs(rawFR)),
                Math.max(Math.abs(rawBL), Math.abs(rawBR))
        );
        double speed = clamp(Math.abs(maxSpeed), 0.05, 1.0);

        frontleft.setTargetPosition(targetFL);
        frontright.setTargetPosition(targetFR);
        backleft.setTargetPosition(targetBL);
        backright.setTargetPosition(targetBR);

        setDriveMode(DcMotorEx.RunMode.RUN_TO_POSITION);

        frontleft.setPower(largestMove > 0 ? (Math.abs(rawFL) / largestMove) * speed : 0.0);
        frontright.setPower(largestMove > 0 ? (Math.abs(rawFR) / largestMove) * speed : 0.0);
        backleft.setPower(largestMove > 0 ? (Math.abs(rawBL) / largestMove) * speed : 0.0);
        backright.setPower(largestMove > 0 ? (Math.abs(rawBR) / largestMove) * speed : 0.0);

        long moveEnd = Math.min(System.currentTimeMillis() + timeoutMs, autonEndMs);
        while (opModeIsActive()
                && System.currentTimeMillis() < moveEnd
                && (frontleft.isBusy() || frontright.isBusy() || backleft.isBusy() || backright.isBusy())) {
            syncMechanisms();
            updateTelemetry(String.format("Move (%.1f F, %.1f S)", forwardInches, strafeInches));
            idle();
        }

        // Briefly hold sustained power at the end of the move without blocking later segments
        setDriveMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        setDrivePower(activeSustainedPower());
    }

    private void turnRelativeDegrees(double deltaDegrees, double turnSpeed, long timeoutMs) {
        if (!canContinue()) return;
        syncMechanisms();

        double targetHeading = normalizeAngle(getHeading() + deltaDegrees);
        double speed = clamp(Math.abs(turnSpeed), 0.05, 1.0);

        setDriveMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        // Positive deltaDegrees turns counter-clockwise (left side back, right side forward)
        double leftPower = (deltaDegrees > 0) ? -speed : speed;
        double rightPower = (deltaDegrees > 0) ? speed : -speed;
        frontleft.setPower(leftPower);
        backleft.setPower(leftPower);
        frontright.setPower(rightPower);
        backright.setPower(rightPower);

        long turnEnd = Math.min(System.currentTimeMillis() + timeoutMs, autonEndMs);
        while (opModeIsActive() && System.currentTimeMillis() < turnEnd) {
            syncMechanisms();
            double error = normalizeAngle(targetHeading - getHeading());
            if (Math.abs(error) < HEADING_TOLERANCE_DEG) {
                break;
            }
            telemetry.addData("Heading Error", "%.1f deg", error);
            updateTelemetry("IMU Turn");
            idle();
        }

        setDrivePower(activeSustainedPower());
        setDriveMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    // =========================================================================
    // Hardware Setup, Voltage Scaling & Telemetry
    // =========================================================================
    private void initHardware() {
        frontleft  = hardwareMap.get(DcMotorEx.class, "frontleft");
        frontright = hardwareMap.get(DcMotorEx.class, "frontright");
        backleft   = hardwareMap.get(DcMotorEx.class, "backleft");
        backright  = hardwareMap.get(DcMotorEx.class, "backright");
        turret     = hardwareMap.get(DcMotorEx.class, "turret");
        intake     = hardwareMap.get(DcMotorEx.class, "intake");
        transfer   = hardwareMap.get(DcMotorEx.class, "transfer");

        // Reverse left drive motors so positive power moves both sides forward
        frontleft.setDirection(DcMotorEx.Direction.REVERSE);
        backleft.setDirection(DcMotorEx.Direction.REVERSE);
        frontright.setDirection(DcMotorEx.Direction.FORWARD);
        backright.setDirection(DcMotorEx.Direction.FORWARD);

        DcMotorEx[] driveMotors = {frontleft, frontright, backleft, backright};
        for (DcMotorEx motor : driveMotors) {
            motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }

        // Turret uses encoder feedback for velocity control; float when stopped
        turret.setDirection(DcMotorEx.Direction.FORWARD);
        turret.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        turret.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        // Intake and transfer run directly by power with brake behavior
        intake.setDirection(DcMotorEx.Direction.FORWARD);
        intake.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        transfer.setDirection(DcMotorEx.Direction.FORWARD);
        transfer.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        BNO055IMU.Parameters imuParams = new BNO055IMU.Parameters();
        imuParams.mode = BNO055IMU.SensorMode.IMU;
        imuParams.angleUnit = BNO055IMU.AngleUnit.DEGREES;
        imu = hardwareMap.get(BNO055IMU.class, "imu");
        imu.initialize(imuParams);

        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            batterySensor = hardwareMap.voltageSensor.iterator().next();
        }
    }

    private void setDriveMode(DcMotorEx.RunMode mode) {
        frontleft.setMode(mode);
        frontright.setMode(mode);
        backleft.setMode(mode);
        backright.setMode(mode);
    }

    private void setDrivePower(double power) {
        double safePower = clamp(power, -1.0, 1.0);
        frontleft.setPower(safePower);
        frontright.setPower(safePower);
        backleft.setPower(safePower);
        backright.setPower(safePower);
    }

    private void stopAllMotors() {
        setDrivePower(0.0);
        stopMechanisms();
    }

    private void updateTelemetry(String step) {
        long now = System.currentTimeMillis();
        double elapsedSec = Math.max(0.0, (now - autonStartMs) / 1000.0);
        telemetry.addData("Step", step);
        telemetry.addData("Auton Time", "%.1f / %.1f s", elapsedSec, AUTON_TOTAL_MS / 1000.0);
        telemetry.addData("Mechs Active", !mechanismsStopped && now < mechEndMs);
        telemetry.addData("Battery", "%.2f V", getBatteryVoltage());
        telemetry.addData("Intake / Transfer", "%.2f / %.2f", intake.getPower(), transfer.getPower());
        telemetry.update();
    }

    private double getBatteryVoltage() {
        return (batterySensor != null) ? batterySensor.getVoltage() : -1.0;
    }

    private boolean isLowVoltage() {
        double voltage = getBatteryVoltage();
        return voltage > 0.5 && voltage < LOW_VOLTAGE_THRESHOLD;
    }

    private double activeDriveSpeed() {
        return isLowVoltage() ? 0.35 : DEFAULT_DRIVE_SPEED;
    }

    private double activeStrafeSpeed() {
        return isLowVoltage() ? 0.35 : DEFAULT_STRAFE_SPEED;
    }

    private double activeTurnSpeed() {
        return isLowVoltage() ? 0.35 : DEFAULT_TURN_SPEED;
    }

    private double activeSustainedPower() {
        return isLowVoltage() ? 0.10 : SUSTAINED_HOLD_POWER;
    }

    private double activeFlywheelVelocity() {
        return isLowVoltage() ? TARGET_FLYWHEEL_VELOCITY * 0.70 : TARGET_FLYWHEEL_VELOCITY;
    }

    private double activeIntakePower() {
        return isLowVoltage() ? 0.45 : DEFAULT_INTAKE_POWER;
    }

    private double activeTransferPower() {
        return isLowVoltage() ? 0.45 : DEFAULT_TRANSFER_POWER;
    }

    private double getHeading() {
        if (imu == null) return 0.0;
        Orientation angles = imu.getAngularOrientation(
                AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);
        return angles.firstAngle;
    }

    private double normalizeAngle(double angle) {
        angle = ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return (angle == -180.0) ? 180.0 : angle;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
} 