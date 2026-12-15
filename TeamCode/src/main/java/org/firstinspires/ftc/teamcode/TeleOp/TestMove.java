package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * CONTROLS (Gamepad 1)
 *   Left stick   : robot-oriented drive (forward/back + strafe)
 *   Right stick  : rotate around robot center (push right = clockwise)
 *   Right trigger: flywheel. Pull further = faster (up to FLYWHEEL_MAX_RPM)
 *   A / Y        : intake in / reverse
 *   B / X        : transfer feed / reverse
 *
 * MOTORS (7 total, all REV Ultraplanetary / HD Hex)
 *   frontleft, frontright, backleft, backright, intake, transfer, turret (flywheel)
 */
@TeleOp(name = "MOVEPLEASE")
public class TestMove extends LinearOpMode {

    // =====================================================================
    //  TUNING VALUES
    // =====================================================================

    // ---- Drive (all at maximum) ----
    static final double DRIVE_SPEED       = 1.0;
    static final double ROTATE_SPEED      = 1.0;
    static final double STICK_DEADZONE    = 0.05;
    static final double MAX_ACCEL_PER_SEC = 500.0; // drive power ramp. 500 = effectively off, ~4 = smooth

    // ---- Intake & Transfer (all at maximum) ----
    static final double INTAKE_POWER   = 1.0;
    static final double TRANSFER_POWER = 1.0;

    // ---- REV HD Hex motor constants ----
    static final double HD_HEX_FREE_SPEED_RPM = 6000.0; // motor shaft, no gearbox
    static final double HD_HEX_TICKS_PER_REV  = 28.0;   // encoder ticks per motor-shaft rev

    // ---- Flywheel ----
    // Total gearbox ratio on the flywheel motor (1.0 = no gearbox / direct drive).
    // Examples: one 3:1 cartridge = 3.0, 4:1 = 4.0, 3:1 + 4:1 stacked = 12.0
    static final double FLYWHEEL_GEAR_RATIO = 1.0;
    // Fraction of free speed we allow as the top target. A motor under load can't
    // hit 100% of free speed, so a little headroom keeps the controller stable.
    static final double FLYWHEEL_MAX_SPEED_FRACTION = 0.95;
    static final double FLYWHEEL_TRIGGER_DEADZONE   = 0.05;

    // Overshoot protection
    static final double FLYWHEEL_ACCEL_RPM_PER_SEC = 4000.0; // how fast target ramps UP (lower = gentler spin-up)
    static final double FLYWHEEL_DECEL_RPM_PER_SEC = 8000.0; // how fast target ramps DOWN
    static final double FLYWHEEL_KP = 10.0;
    static final double FLYWHEEL_KI = 0.0;  // keep 0 - integral term is the main cause of overshoot
    static final double FLYWHEEL_KD = 0.0;
    // kF is computed automatically from the max speed below (feedforward does most of the work)

    // Telemetry "READY" light when actual RPM is within this fraction of the target
    static final double FLYWHEEL_READY_TOLERANCE = 0.03;

    // Set to false if the flywheel motor has NO encoder plugged in (falls back to plain power)
    static final boolean FLYWHEEL_USE_ENCODER = true;

    // ---- Motor directions (flip if something spins the wrong way) ----
    static final DcMotorSimple.Direction FL_DIR       = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction BL_DIR       = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction FR_DIR       = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction BR_DIR       = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction INTAKE_DIR   = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction TRANSFER_DIR = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction FLYWHEEL_DIR = DcMotorSimple.Direction.FORWARD;

    // =====================================================================
    //  DERIVED VALUES (don't edit)
    // =====================================================================

    static final double FLYWHEEL_TICKS_PER_REV = HD_HEX_TICKS_PER_REV * FLYWHEEL_GEAR_RATIO;
    static final double FLYWHEEL_FREE_RPM      = HD_HEX_FREE_SPEED_RPM / FLYWHEEL_GEAR_RATIO;
    static final double FLYWHEEL_MAX_RPM       = FLYWHEEL_FREE_RPM * FLYWHEEL_MAX_SPEED_FRACTION;
    static final double FLYWHEEL_MAX_TICKS_PER_SEC = FLYWHEEL_FREE_RPM / 60.0 * FLYWHEEL_TICKS_PER_REV;
    static final double FLYWHEEL_KF = 32767.0 / FLYWHEEL_MAX_TICKS_PER_SEC;

    // =====================================================================
    //  HARDWARE & STATE
    // =====================================================================

    private DcMotor frontleft, frontright, backleft, backright;
    private DcMotor intake, transfer;
    private DcMotorEx flywheel;

    private double flPower, frPower, blPower, brPower;
    private double flywheelTargetRpm = 0.0; // ramped target actually sent to the motor

    // =====================================================================
    //  MAIN LOOP
    // =====================================================================

    @Override
    public void runOpMode() {
        initHardware();

        telemetry.addData("Status", "Initialized. Press Start.");
        telemetry.addData("Flywheel max RPM", "%.0f", FLYWHEEL_MAX_RPM);
        telemetry.update();

        ElapsedTime loopTimer = new ElapsedTime();
        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {
            double dt = Math.min(loopTimer.seconds(), 0.1);
            loopTimer.reset();

            updateDrive(MAX_ACCEL_PER_SEC * dt);
            updateFlywheel(dt);
            updateIntakeAndTransfer();
            updateTelemetry();
        }

        stopAllMotors();
    }

    // =====================================================================
    //  CONTROLS
    // =====================================================================

    /** Mecanum drive: left stick = forward/strafe, right stick X = rotate. */
    private void updateDrive(double maxStep) {
        double forward = deadzone(-gamepad1.left_stick_y) * DRIVE_SPEED;
        double strafe  = deadzone(gamepad1.left_stick_x)  * DRIVE_SPEED;
        double rotate  = deadzone(gamepad1.right_stick_x) * ROTATE_SPEED;

        double fl = forward + strafe + rotate;
        double fr = forward - strafe - rotate;
        double bl = forward - strafe + rotate;
        double br = forward + strafe - rotate;

        // Scale all wheels together if any would exceed full power
        double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br)));
        if (max > 1.0) {
            fl /= max;
            fr /= max;
            bl /= max;
            br /= max;
        }

        flPower = slewTowards(flPower, fl, maxStep);
        frPower = slewTowards(frPower, fr, maxStep);
        blPower = slewTowards(blPower, bl, maxStep);
        brPower = slewTowards(brPower, br, maxStep);

        frontleft.setPower(flPower);
        frontright.setPower(frPower);
        backleft.setPower(blPower);
        backright.setPower(brPower);
    }

    /**
     * Right trigger sets the flywheel speed (0 to FLYWHEEL_MAX_RPM).
     * The target is ramped so the flywheel accelerates smoothly instead of
     * slamming to full speed, which is what causes overshoot.
     */
    private void updateFlywheel(double dt) {
        double trigger = gamepad1.right_trigger;
        if (trigger < FLYWHEEL_TRIGGER_DEADZONE) trigger = 0.0;

        double desiredRpm = trigger * FLYWHEEL_MAX_RPM;

        // Ramp the target toward the desired value
        double rate = (desiredRpm > flywheelTargetRpm) ? FLYWHEEL_ACCEL_RPM_PER_SEC
                : FLYWHEEL_DECEL_RPM_PER_SEC;
        flywheelTargetRpm = slewTowards(flywheelTargetRpm, desiredRpm, rate * dt);

        if (FLYWHEEL_USE_ENCODER) {
            flywheel.setVelocity(rpmToTicksPerSec(flywheelTargetRpm));
        } else {
            flywheel.setPower(flywheelTargetRpm / FLYWHEEL_MAX_RPM);
        }
    }

    /** A/Y = intake in/reverse, B/X = transfer feed/reverse. */
    private void updateIntakeAndTransfer() {
        intake.setPower(buttonPower(gamepad1.a, gamepad1.y, INTAKE_POWER));
        transfer.setPower(buttonPower(gamepad1.b, gamepad1.x, TRANSFER_POWER));
    }

    private void updateTelemetry() {
        double actualRpm = FLYWHEEL_USE_ENCODER ? ticksPerSecToRpm(flywheel.getVelocity()) : 0.0;
        double desiredRpm = gamepad1.right_trigger * FLYWHEEL_MAX_RPM;
        boolean ready = desiredRpm > 1.0
                && Math.abs(actualRpm - desiredRpm) <= desiredRpm * FLYWHEEL_READY_TOLERANCE;

        telemetry.addData("Flywheel Target RPM", "%.0f", flywheelTargetRpm);
        telemetry.addData("Flywheel Actual RPM", "%.0f", actualRpm);
        telemetry.addData("Flywheel Ready", ready);
        telemetry.addData("Drive FL/FR", "%.2f / %.2f", flPower, frPower);
        telemetry.addData("Drive BL/BR", "%.2f / %.2f", blPower, brPower);
        telemetry.update();
    }

    // =====================================================================
    //  SETUP
    // =====================================================================

    private void initHardware() {
        frontleft  = hardwareMap.get(DcMotor.class, "frontleft");
        frontright = hardwareMap.get(DcMotor.class, "frontright");
        backleft   = hardwareMap.get(DcMotor.class, "backleft");
        backright  = hardwareMap.get(DcMotor.class, "backright");
        intake     = hardwareMap.get(DcMotor.class, "intake");
        transfer   = hardwareMap.get(DcMotor.class, "transfer");
        flywheel   = hardwareMap.get(DcMotorEx.class, "turret");

        frontleft.setDirection(FL_DIR);
        backleft.setDirection(BL_DIR);
        frontright.setDirection(FR_DIR);
        backright.setDirection(BR_DIR);
        intake.setDirection(INTAKE_DIR);
        transfer.setDirection(TRANSFER_DIR);
        flywheel.setDirection(FLYWHEEL_DIR);

        // Drive, intake, transfer: plain power control
        DcMotor[] powerMotors = {frontleft, frontright, backleft, backright, intake, transfer};
        for (DcMotor m : powerMotors) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0.0);
        }

        // Flywheel: closed-loop velocity control
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        if (FLYWHEEL_USE_ENCODER) {
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setVelocityPIDFCoefficients(FLYWHEEL_KP, FLYWHEEL_KI, FLYWHEEL_KD, FLYWHEEL_KF);
        } else {
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, easier on the motor
        flywheel.setPower(0.0);
    }

    private void stopAllMotors() {
        flPower = frPower = blPower = brPower = 0.0;
        flywheelTargetRpm = 0.0;
        frontleft.setPower(0.0);
        frontright.setPower(0.0);
        backleft.setPower(0.0);
        backright.setPower(0.0);
        intake.setPower(0.0);
        transfer.setPower(0.0);
        flywheel.setPower(0.0);
    }

    // =====================================================================
    //  HELPERS
    // =====================================================================

    /** Returns +power, -power, or 0 (if both or neither button is held). */
    private double buttonPower(boolean forwardButton, boolean reverseButton, double power) {
        if (forwardButton && !reverseButton) return power;
        if (reverseButton && !forwardButton) return -power;
        return 0.0;
    }

    private double rpmToTicksPerSec(double rpm) {
        return rpm / 60.0 * FLYWHEEL_TICKS_PER_REV;
    }

    private double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec / FLYWHEEL_TICKS_PER_REV * 60.0;
    }

    private double deadzone(double v) {
        if (Math.abs(v) < STICK_DEADZONE) return 0.0;
        return Math.signum(v) * ((Math.abs(v) - STICK_DEADZONE) / (1.0 - STICK_DEADZONE));
    }

    private double slewTowards(double current, double target, double maxStep) {
        double diff = target - current;
        if (Math.abs(diff) <= maxStep) return target;
        return current + Math.signum(diff) * maxStep;
    }
}