package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import com.qualcomm.hardware.bosch.BNO055IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;

@Autonomous(name = "MainAuton")
public class MainAuton extends LinearOpMode {

    // 0 = backleft, 1 = backright, 2 = frontleft, 3 = frontright
    private DcMotor[] motors = new DcMotor[4];

    // ===== IMU & LOCALIZATION =====
    private BNO055IMU imu;

    // Constantly updated X, Y coordinates (in inches)
    private volatile double currentX = 0.0;
    private volatile double currentY = 0.0;
    private volatile double currentHeading = 0.0;

    // Localizer Thread
    private Thread localizerThread;
    private volatile boolean isTracking = false;

    // Previous encoder values
    private int lastFL = 0, lastFR = 0, lastBL = 0, lastBR = 0;

    // ===== ENCODER CONSTANTS =====
    private static final double COUNTS_PER_MOTOR_REV = 537.7;
    private static final double DRIVE_GEAR_REDUCTION  = 1.0;
    private static final double WHEEL_DIAMETER_INCHES = 3.78;
    private static final double COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION)
                    / (WHEEL_DIAMETER_INCHES * Math.PI);

    // ===== DRIVE SPEEDS =====
    private static final double SPEED_TRAVEL = 0.3;
    private static final double SPEED_TURN   = 0.3;
    private static final double SPEED_PARK   = 0.2;

    private static final long DRIVE_TIMEOUT_MS = 6000;

    @Override
    public void runOpMode() {
        // ===== HARDWARE MAPPING =====
        motors[0] = hardwareMap.get(DcMotor.class, "backleft");
        motors[1] = hardwareMap.get(DcMotor.class, "backright");
        motors[2] = hardwareMap.get(DcMotor.class, "frontleft");
        motors[3] = hardwareMap.get(DcMotor.class, "frontright");

        motors[0].setDirection(DcMotorSimple.Direction.REVERSE);
        motors[2].setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : motors) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        // ===== IMU SETUP =====
        BNO055IMU.Parameters parameters = new BNO055IMU.Parameters();
        parameters.mode = BNO055IMU.SensorMode.IMU;
        parameters.angleUnit = BNO055IMU.AngleUnit.DEGREES;
        imu = hardwareMap.get(BNO055IMU.class, "imu");
        imu.initialize(parameters);

        lastFL = motors[2].getCurrentPosition();
        lastFR = motors[3].getCurrentPosition();
        lastBL = motors[0].getCurrentPosition();
        lastBR = motors[1].getCurrentPosition();

        telemetry.addLine("Ready. Press START.");
        telemetry.update();
        waitForStart();

        if (opModeIsActive()) {
            startDriveEncoderLocalizer(); // Start background tracking

            sleep(2000); // Collision guard

            // 1. MOVE TO FIRST SHOOTING POSITION
            driveY(24, SPEED_TRAVEL);
            driveX(-96, SPEED_TRAVEL);
            driveY(12, SPEED_TRAVEL);

            // 2. SHOOT FIRST TIP
            sleep(500);
            turretAimAndShootTipOne();
            sleep(1000);

            // 3. TURN, INTAKE, AND SHOOT SECOND TIP
            turnIMU(90, SPEED_TURN);
            driveY(12, SPEED_TRAVEL);
            runIntake();
            turnIMU(-90, SPEED_TURN);

            sleep(300);
            turretAimAndShootTipTwo();
            sleep(1000);

            // 4. PARK
            driveY(-24, SPEED_PARK);
            driveX(-12, SPEED_PARK);
            finalParkAction();

            isTracking = false; // Stop tracking
        }
    }

    // ============================================================
    //  PLACEHOLDERS
    // ============================================================
    private void turretAimAndShootTipOne() { /* PLACEHOLDER */ }
    private void runIntake() { /* PLACEHOLDER */ }
    private void turretAimAndShootTipTwo() { /* PLACEHOLDER */ }
    private void finalParkAction() { /* PLACEHOLDER */ }

    // ============================================================
    //  DRIVE ENCODER LOCALIZER
    // ============================================================
    private void startDriveEncoderLocalizer() {
        isTracking = true;
        localizerThread = new Thread(() -> {
            while (isTracking && opModeIsActive()) {
                // 1. Read Encoders
                int fl = motors[2].getCurrentPosition();
                int fr = motors[3].getCurrentPosition();
                int bl = motors[0].getCurrentPosition();
                int br = motors[1].getCurrentPosition();

                // 2. Calculate Delta (change since last loop)
                double dFL = (fl - lastFL) / COUNTS_PER_INCH;
                double dFR = (fr - lastFR) / COUNTS_PER_INCH;
                double dBL = (bl - lastBL) / COUNTS_PER_INCH;
                double dBR = (br - lastBR) / COUNTS_PER_INCH;

                lastFL = fl; lastFR = fr; lastBL = bl; lastBR = br;

                // 3. Mecanum Math (Robot Local Space)
                double deltaForward = (dFL + dFR + dBL + dBR) / 4.0;
                double deltaStrafe  = (dFL - dFR + dBR - dBL) / 4.0;

                // 4. Get Heading
                currentHeading = getIMUHeading();
                double headingRad = Math.toRadians(currentHeading);

                // 5. Convert to Field Space
                currentX += deltaForward * -Math.sin(headingRad) + deltaStrafe * Math.cos(headingRad);
                currentY += deltaForward * Math.cos(headingRad)  + deltaStrafe * Math.sin(headingRad);

                // 6. Telemetry
                telemetry.addData("X (in)", "%.2f", currentX);
                telemetry.addData("Y (in)", "%.2f", currentY);
                telemetry.addData("Heading", "%.1f", currentHeading);
                telemetry.update();

                sleep(20); // ~50Hz
            }
        });
        localizerThread.start();
    }

    private double getIMUHeading() {
        Orientation angles = imu.getAngularOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);
        return angles.firstAngle;
    }

    // ============================================================
    //  IMU TURN & MOVEMENT CORE
    // ============================================================
    private void turnIMU(double targetDegrees, double power) {
        double startAngle = getIMUHeading();
        double targetAngle = startAngle + targetDegrees;
        while (targetAngle > 180) targetAngle -= 360;
        while (targetAngle <= -180) targetAngle += 360;

        for (DcMotor m : motors) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        double leftPower = (targetDegrees > 0) ? -power : power;
        double rightPower = (targetDegrees > 0) ? power : -power;

        motors[0].setPower(leftPower);
        motors[2].setPower(leftPower);
        motors[1].setPower(rightPower);
        motors[3].setPower(rightPower);

        while (opModeIsActive()) {
            double error = targetAngle - getIMUHeading();
            if (error > 180) error -= 360;
            if (error < -180) error += 360;
            if (Math.abs(error) < 1.0) break;
            idle();
        }

        for (DcMotor m : motors) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private void driveY(double inches, double power) {
        int target = (int) (inches * COUNTS_PER_INCH);
        setMotorTargets(target, target, target, target, power);
        runToPositionAndWait();
    }

    private void driveX(double inches, double power) {
        int target = (int) (inches * COUNTS_PER_INCH);
        setMotorTargets(-target, target, target, -target, power);
        runToPositionAndWait();
    }

    private void setMotorTargets(int d0, int d1, int d2, int d3, double power) {
        motors[0].setTargetPosition(motors[0].getCurrentPosition() + d0);
        motors[1].setTargetPosition(motors[1].getCurrentPosition() + d1);
        motors[2].setTargetPosition(motors[2].getCurrentPosition() + d2);
        motors[3].setTargetPosition(motors[3].getCurrentPosition() + d3);

        for (DcMotor m : motors) {
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            m.setPower(power);
        }
    }

    private void runToPositionAndWait() {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && anyMotorBusy()) {
            if (System.currentTimeMillis() - start > DRIVE_TIMEOUT_MS) break;
            idle();
        }
        for (DcMotor m : motors) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private boolean anyMotorBusy() {
        for (DcMotor m : motors) {
            if (m.isBusy()) return true;
        }
        return false;
    }
}