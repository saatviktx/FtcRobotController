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

    // Encoder & wheel constants (96 mm omni/mecanum wheel, ~537.7 PPR equivalent gearbox)
    static final double BASE_CORE_TICKS = 28.0;
    static final double GEAR_RATIO = (68.0 / 13.0) * (84.0 / 29.0);
    static final double TICKS_PER_MOTOR_REV = BASE_CORE_TICKS * GEAR_RATIO;
    static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;
    static final double COUNTS_PER_INCH = TICKS_PER_MOTOR_REV / (WHEEL_DIAMETER_INCHES * Math.PI);

    // Mecanum strafing loses traction compared to straight rolling; tune this factor on tile
    private static final double STRAFE_CORRECTION = 1.15;

    private static final double DEFAULT_DRIVE_SPEED = 0.70;
    private static final double DEFAULT_STRAFE_SPEED = 0.70;
    private static final double DEFAULT_TURN_SPEED = 0.65;
    private static final double DEFAULT_INTAKE_POWER = 0.70;
    private static final double DEFAULT_TRANSFER_POWER = 0.70;
    private static final double DEFAULT_FLYWHEEL_POWER = 0.75;

    private static final double LOW_VOLTAGE_THRESHOLD = 8.5;
    private static final double HEADING_TOLERANCE_DEG = 1.5;

    // Autonomous timing windows
    private static final long AUTON_TOTAL_MS = 30000;      // 4 main drive motors powered for 30000 ms
    private static final long MECH_ACTIVE_MS = 22500;      // turret, intake, transfer active (20000-25000 ms)
    private static final long SEGMENT_TIMEOUT_MS = 2000;
    private static final long TURN_TIMEOUT_MS = 2000;

    // 4 mecanum drive motors + turret + intake + transfer
    private DcMotorEx frontleft, frontright, backleft, backright;
    private DcMotorEx turret, intake, transfer;

    private BNO055IMU imu;
    private VoltageSensor batterySensor;

    @Override
    public void runOpMode() {
        frontleft  = hardwareMap.get(DcMotorEx.class, "frontleft");
        frontright = hardwareMap.get(DcMotorEx.class, "frontright");
        backleft   = hardwareMap.get(DcMotorEx.class, "backleft");
        backright  = hardwareMap.get(DcMotorEx.class, "backright");
        turret     = hardwareMap.get(DcMotorEx.class, "turret");
        intake     = hardwareMap.get(DcMotorEx.class, "intake");
        transfer   = hardwareMap.get(DcMotorEx.class, "transfer");

        DcMotorEx[] driveMotors = {frontleft, frontright, backleft, backright};

        // Left side reversed so positive power drives forward on both sides
        frontleft.setDirection(DcMotorEx.Direction.REVERSE);
        backleft.setDirection(DcMotorEx.Direction.REVERSE);
        frontright.setDirection(DcMotorEx.Direction.FORWARD);
        backright.setDirection(DcMotorEx.Direction.FORWARD);

        for (DcMotorEx m : driveMotors) {
            m.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }

        intake.setDirection(DcMotorEx.Direction.FORWARD);
        intake.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        transfer.setDirection(DcMotorEx.Direction.FORWARD);
        transfer.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        turret.setDirection(DcMotorEx.Direction.FORWARD);
        turret.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        turret.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        BNO055IMU.Parameters imuParams = new BNO055IMU.Parameters();
        imuParams.mode = BNO055IMU.SensorMode.IMU;
        imuParams.angleUnit = BNO055IMU.AngleUnit.DEGREES;
        imu = hardwareMap.get(BNO055IMU.class, "imu");
        imu.initialize(imuParams);

        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            batterySensor = hardwareMap.voltageSensor.iterator().next();
        }

        telemetry.addLine("Auton Ready (30s Drive + 20-25s Turret/Intake/Transfer)");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            runAutonomousWithContinuousDrive();
        }

        stopAllMotors();
    }

    /**
     * Keeps the 4 main drive motors powered throughout the full 30000 ms autonomous window,
     * while powering turret, intake, and transfer for MECH_ACTIVE_MS (22500 ms, within 20000-25000 ms).
     */
    private void runAutonomousWithContinuousDrive() {
        long autonStart = System.currentTimeMillis();
        long clampedMechMs = Math.max(20000L, Math.min(25000L, MECH_ACTIVE_MS));
        long mechEnd = autonStart + clampedMechMs;
        long autonEnd = autonStart + AUTON_TOTAL_MS;

        boolean mechanismsStopped = false;

        // Start turret, intake, and transfer at the beginning of the 20000-25000 ms window
        setMechanismsPower(activeFlywheelPower(), activeIntakePower(), activeTransferPower());

        // Execute autonomous movement segments while keeping drive motors powered for 30000 ms
        while (opModeIsActive() && System.currentTimeMillis() < autonEnd) {
            updateMechanismWindow(mechEnd, mechanismsStopped);
            if (System.currentTimeMillis() >= mechEnd) {
                mechanismsStopped = true;
            }

            if (System.currentTimeMillis() < autonEnd) {
                driveMecanumSustained(6.0, -18.0, activeStrafeSpeed(), SEGMENT_TIMEOUT_MS, autonEnd, mechEnd, mechanismsStopped);
                mechanismsStopped = mechanismsStopped || System.currentTimeMillis() >= mechEnd;
            }
            if (System.currentTimeMillis() < autonEnd) {
                driveMecanumSustained(8.0, -24.0, activeStrafeSpeed(), SEGMENT_TIMEOUT_MS, autonEnd, mechEnd, mechanismsStopped);
                mechanismsStopped = mechanismsStopped || System.currentTimeMillis() >= mechEnd;
            }
            if (System.currentTimeMillis() < autonEnd) {
                driveMecanumSustained(4.0, -6.0, activeDriveSpeed(), SEGMENT_TIMEOUT_MS, autonEnd, mechEnd, mechanismsStopped);
                mechanismsStopped = mechanismsStopped || System.currentTimeMillis() >= mechEnd;
            }

            // Hold low sustained drive power through any remaining time up to 30000 ms
            while (opModeIsActive() && System.currentTimeMillis() < autonEnd) {
                updateMechanismWindow(mechEnd, mechanismsStopped);
                if (System.currentTimeMillis() >= mechEnd) {
                    mechanismsStopped = true;
                }
                setDriveSustainedPower(0.15);
                telemetry.addData("Auton Elapsed", "%.1f / %.1f s",
                        (System.currentTimeMillis() - autonStart) / 1000.0, AUTON_TOTAL_MS / 1000.0);
                telemetry.addData("Mechs Active", !mechanismsStopped);
                telemetry.update();
                idle();
            }
        }
    }

    private void updateMechanismWindow(long mechEnd, boolean alreadyStopped) {
        if (!alreadyStopped && System.currentTimeMillis() >= mechEnd) {
            stopMechanisms();
        } else if (System.currentTimeMillis() < mechEnd) {
            setMechanismsPower(activeFlywheelPower(), activeIntakePower(), activeTransferPower());
        }
    }

    private void setMechanismsPower(double turretPower, double intakePower, double transferPower) {
        double safeTurret = Math.max(0.0, Math.min(0.85, turretPower));
        double safeIntake = Math.max(-1.0, Math.min(1.0, intakePower));
        double safeTransfer = Math.max(-1.0, Math.min(1.0, transferPower));

        turret.setPower(safeTurret);
        intake.setPower(safeIntake);
        transfer.setPower(safeTransfer);
    }

    private void stopMechanisms() {
        turret.setPower(0.0);
        intake.setPower(0.0);
        transfer.setPower(0.0);
    }

    private void setDriveSustainedPower(double power) {
        frontleft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        frontright.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        backleft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        backright.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        frontleft.setPower(power);
        frontright.setPower(power);
        backleft.setPower(power);
        backright.setPower(power);
    }

    /**
     * Full mecanum translation in inches using standard X-drive wheel vectors:
     *   FL = +forward +strafe
     *   FR = +forward -strafe
     *   BL = -forward +strafe
     *   BR = -forward -strafe
     * where forward > 0 moves forward and strafe > 0 moves right (strafe < 0 moves left).
     */
    private void driveMecanumSustained(double forwardInches, double strafeInches, double maxSpeed,
                                       long timeoutMs, long autonEnd, long mechEnd, boolean mechanismsStopped) {
        if (!opModeIsActive()) return;

        double strafeTicksPerInch = COUNTS_PER_INCH * STRAFE_CORRECTION;
        double rawFL = (forwardInches * COUNTS_PER_INCH) + (strafeInches * strafeTicksPerInch);
        double rawFR = (forwardInches * COUNTS_PER_INCH) - (strafeInches * strafeTicksPerInch);
        double rawBL = (forwardInches * COUNTS_PER_INCH) - (strafeInches * strafeTicksPerInch);
        double rawBR = (forwardInches * COUNTS_PER_INCH) + (strafeInches * strafeTicksPerInch);

        int targetFL = frontleft.getCurrentPosition() + (int) Math.round(rawFL);
        int targetFR = frontright.getCurrentPosition() + (int) Math.round(rawFR);
        int targetBL = backleft.getCurrentPosition() + (int) Math.round(rawBL);
        int targetBR = backright.getCurrentPosition() + (int) Math.round(rawBR);

        double maxMagnitude = Math.max(
                Math.max(Math.abs(rawFL), Math.abs(rawFR)),
                Math.max(Math.abs(rawBL), Math.abs(rawBR))
        );

        double clampedSpeed = Math.max(0.05, Math.min(1.0, Math.abs(maxSpeed)));
        double pFL = (maxMagnitude > 0) ? (Math.abs(rawFL) / maxMagnitude) * clampedSpeed : 0.0;
        double pFR = (maxMagnitude > 0) ? (Math.abs(rawFR) / maxMagnitude) * clampedSpeed : 0.0;
        double pBL = (maxMagnitude > 0) ? (Math.abs(rawBL) / maxMagnitude) * clampedSpeed : 0.0;
        double pBR = (maxMagnitude > 0) ? (Math.abs(rawBR) / maxMagnitude) * clampedSpeed : 0.0;

        frontleft.setTargetPosition(targetFL);
        frontright.setTargetPosition(targetFR);
        backleft.setTargetPosition(targetBL);
        backright.setTargetPosition(targetBR);

        frontleft.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        frontright.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        backleft.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        backright.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);

        frontleft.setPower(pFL);
        frontright.setPower(pFR);
        backleft.setPower(pBL);
        backright.setPower(pBR);

        long startTime = System.currentTimeMillis();
        long endTime = Math.min(startTime + timeoutMs, autonEnd);

        while (opModeIsActive()
                && System.currentTimeMillis() < endTime
                && (frontleft.isBusy() || frontright.isBusy() || backleft.isBusy() || backright.isBusy())) {
            updateMechanismWindow(mechEnd, mechanismsStopped);
            if (System.currentTimeMillis() >= mechEnd) {
                mechanismsStopped = true;
            }
            telemetry.addData("Mode", "Mecanum (%.1f F, %.1f S)", forwardInches, strafeInches);
            telemetry.addData("Voltage", "%.2f V", getBatteryVoltage());
            telemetry.addData("Tu / In / Tr Pwr", "%.2f / %.2f / %.2f",
                    turret.getPower(), intake.getPower(), transfer.getPower());
            telemetry.update();
            idle();
        }

        // Keep a small sustained power on all 4 main motors throughout the 30000 ms autonomous run
        while (opModeIsActive() && System.currentTimeMillis() < endTime) {
            updateMechanismWindow(mechEnd, mechanismsStopped);
            if (System.currentTimeMillis() >= mechEnd) {
                mechanismsStopped = true;
            }
            setDriveSustainedPower(0.15);
            telemetry.addData("Mode", "Sustained Drive");
            telemetry.update();
            idle();
        }
    }

    private void turnToRelativeHeading(double deltaDegrees, double turnSpeed, long timeoutMs) {
        if (!opModeIsActive()) return;

        double targetHeading = normalizeAngle(getHeading() + deltaDegrees);
        double speed = Math.max(0.05, Math.min(1.0, Math.abs(turnSpeed)));

        frontleft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        backleft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        frontright.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        backright.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        double leftCmd = (deltaDegrees > 0) ? -speed : speed;
        double rightCmd = (deltaDegrees > 0) ? speed : -speed;

        frontleft.setPower(leftCmd);
        backleft.setPower(leftCmd);
        frontright.setPower(rightCmd);
        backright.setPower(rightCmd);

        long startTime = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - startTime) < timeoutMs) {
            double error = normalizeAngle(targetHeading - getHeading());
            if (Math.abs(error) < HEADING_TOLERANCE_DEG) {
                break;
            }
            telemetry.addData("Mode", "IMU Turn");
            telemetry.addData("Voltage", "%.2f V", getBatteryVoltage());
            telemetry.addData("Heading Error", "%.1f deg", error);
            telemetry.update();
            idle();
        }

        frontleft.setPower(0);
        backleft.setPower(0);
        frontright.setPower(0);
        backright.setPower(0);

        frontleft.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        frontright.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        backleft.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        backright.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    private void stopAllMotors() {
        frontleft.setPower(0.0);
        frontright.setPower(0.0);
        backleft.setPower(0.0);
        backright.setPower(0.0);
        stopMechanisms();
    }

    private double getBatteryVoltage() {
        return (batterySensor != null) ? batterySensor.getVoltage() : -1.0;
    }

    private boolean isLowVoltage() {
        double v = getBatteryVoltage();
        return v > 0.5 && v < LOW_VOLTAGE_THRESHOLD;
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

    private double activeIntakePower() {
        return isLowVoltage() ? 0.45 : DEFAULT_INTAKE_POWER;
    }

    private double activeFlywheelPower() {
        return isLowVoltage() ? 0.50 : DEFAULT_FLYWHEEL_POWER;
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
}