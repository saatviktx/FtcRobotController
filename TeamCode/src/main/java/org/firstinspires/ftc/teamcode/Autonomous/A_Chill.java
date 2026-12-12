package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.teamcode.Mechanisms.Turret;

@Autonomous(name = "A_Chill")
public class A_Chill extends LinearOpMode {

    static final double BASE_CORE_TICKS = 28.0;
    static final double GEAR_RATIO = (68.0 / 13.0) * (84.0 / 29.0);
    static final double TICKS_PER_MOTOR_REV = BASE_CORE_TICKS * GEAR_RATIO;
    static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;
    static final double COUNTS_PER_INCH = TICKS_PER_MOTOR_REV / (WHEEL_DIAMETER_INCHES * Math.PI);

    // Safe test speeds (keep below max power while observing robot behavior)
    private static final double TEST_DRIVE_SPEED = 0.6;
    private static final double TEST_STRAFE_SPEED = 0.6;
    private static final double TEST_TURN_SPEED = 0.6;
    private static final double TEST_SHOOTER_POWER = 0.7; // Partial power, not 1.0 max

    private static final double LOW_VOLTAGE_THRESHOLD = 8.5;

    private static final long DRIVE_TIMEOUT_MS = 2500;
    private static final long TURN_TIMEOUT_MS = 2500;

    private DcMotor backleft, backright, frontleft, frontright;
    private BNO055IMU imu;
    private Turret turret;

    private VoltageSensor batterySensor;

    @Override
    public void runOpMode() {
        backleft   = hardwareMap.get(DcMotor.class, "backleft");
        backright  = hardwareMap.get(DcMotor.class, "backright");
        frontleft  = hardwareMap.get(DcMotor.class, "frontleft");
        frontright = hardwareMap.get(DcMotor.class, "frontright");
        turret = new Turret(hardwareMap, "turret");

        backleft.setDirection(DcMotor.Direction.REVERSE);
        frontleft.setDirection(DcMotor.Direction.REVERSE);
        backright.setDirection(DcMotor.Direction.FORWARD);
        frontright.setDirection(DcMotor.Direction.FORWARD);

        DcMotor[] motors = {backleft, backright, frontleft, frontright};
        for (DcMotor m : motors) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        BNO055IMU.Parameters params = new BNO055IMU.Parameters();
        params.mode = BNO055IMU.SensorMode.IMU;
        params.angleUnit = BNO055IMU.AngleUnit.DEGREES;
        imu = hardwareMap.get(BNO055IMU.class, "imu");
        imu.initialize(params);

        // Safely grab built-in hub voltage sensor if present
        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            batterySensor = hardwareMap.voltageSensor.iterator().next();
        }

        telemetry.addLine("A_Chill Ready (Test Speeds)");
        telemetry.update();
        waitForStart();

        if (opModeIsActive()) {
            double currentVoltage = getBatteryVoltage();
            boolean lowVoltage = isLowVoltage(currentVoltage);

            double driveSpeed = lowVoltage ? 0.3 : TEST_DRIVE_SPEED;
            double strafeSpeed = lowVoltage ? 0.3 : TEST_STRAFE_SPEED;
            double turnSpeed = lowVoltage ? 0.3 : TEST_TURN_SPEED;
            double shooterPower = lowVoltage ? 0.45 : TEST_SHOOTER_POWER;

            telemetry.addData("Battery Voltage", "%.2f V", currentVoltage);
            telemetry.addData("Low Voltage Mode", lowVoltage);
            telemetry.update();

            // 1. Move out and strafe toward first shooting spot
            driveInches(18, driveSpeed, DRIVE_TIMEOUT_MS);
            strafeInches(-18, strafeSpeed, DRIVE_TIMEOUT_MS);

            // 2. Turn/aim and fire partial-speed test shot
            turnDegrees(30, turnSpeed, TURN_TIMEOUT_MS);
            shootPartialSpeed(shooterPower, 700);

            // 3. Shift for second shot and fire at partial speed
            strafeInches(-16, strafeSpeed, DRIVE_TIMEOUT_MS);
            shootPartialSpeed(shooterPower, 700);

            // 4. Move toward park zone
            driveInches(-12, driveSpeed, DRIVE_TIMEOUT_MS);
            strafeInches(-12, strafeSpeed, DRIVE_TIMEOUT_MS);
        }
    }

    private double getBatteryVoltage() {
        return (batterySensor != null) ? batterySensor.getVoltage() : -1.0;
    }

    private boolean isLowVoltage(double voltage) {
        return voltage > 0.5 && voltage < LOW_VOLTAGE_THRESHOLD;
    }

    private void driveInches(double inches, double power, long timeoutMs) {
        int delta = (int) Math.round(inches * COUNTS_PER_INCH);
        moveByDeltas(delta, delta, delta, delta, Math.abs(power), timeoutMs);
    }

    // Positive inches = strafe right, negative = strafe left (verify on your robot)
    private void strafeInches(double inches, double power, long timeoutMs) {
        int delta = (int) Math.round(inches * COUNTS_PER_INCH);
        moveByDeltas(-delta, delta, delta, -delta, Math.abs(power), timeoutMs);
    }

    private void moveByDeltas(int dBL, int dBR, int dFL, int dFR, double power, long timeoutMs) {
        if (!opModeIsActive()) return;
        DcMotor[] motors = {backleft, backright, frontleft, frontright};
        int[] deltas = {dBL, dBR, dFL, dFR};

        for (int i = 0; i < motors.length; i++) {
            motors[i].setTargetPosition(motors[i].getCurrentPosition() + deltas[i]);
            motors[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motors[i].setPower(power);
        }

        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < timeoutMs
                && (frontleft.isBusy() || frontright.isBusy() || backleft.isBusy() || backright.isBusy())) {
            telemetry.addData("FL / FR Pos", "%d / %d", frontleft.getCurrentPosition(), frontright.getCurrentPosition());
            telemetry.update();
            idle();
        }

        for (DcMotor m : motors) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private void turnDegrees(double targetDegrees, double power, long timeoutMs) {
        if (!opModeIsActive()) return;
        double startAngle = getHeading();
        double targetAngle = normalizeAngle(startAngle + targetDegrees);

        DcMotor[] motors = {backleft, backright, frontleft, frontright};
        for (DcMotor m : motors) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        double p = Math.abs(power);
        double leftPower = (targetDegrees > 0) ? -p : p;
        double rightPower = (targetDegrees > 0) ? p : -p;

        backleft.setPower(leftPower);
        frontleft.setPower(leftPower);
        backright.setPower(rightPower);
        frontright.setPower(rightPower);

        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < timeoutMs) {
            double error = normalizeAngle(targetAngle - getHeading());
            if (Math.abs(error) < 1.5) break;
            telemetry.addData("Heading Error", "%.1f deg", error);
            telemetry.update();
            idle();
        }

        for (DcMotor m : motors) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    // Log live flywheel velocity during Autonomous shots so you can tune shot speed on the field
    private void shootPartialSpeed(double power, long spinMs) {
        if (!opModeIsActive()) return;
        double shotPower = Math.max(0.0, Math.min(0.85, power));

        turret.feed(shotPower);
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < spinMs) {
            telemetry.addData("Turret Pwr / Vel", "%.2f / %.0f",
                    turret.getCurrentPower(), turret.getVelocity());
            telemetry.update();
            idle();
        }
        turret.stop();
    }

    private double getHeading() {
        Orientation angles = imu.getAngularOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);
        return angles.firstAngle;
    }

    private double normalizeAngle(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle <= -180.0) angle += 360.0;
        return angle;
    }
}