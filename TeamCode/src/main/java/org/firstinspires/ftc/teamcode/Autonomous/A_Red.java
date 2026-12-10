package org.firstinspires.ftc.teamcode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Disabled
@Autonomous(name = "A_Red", group = "Autonomous")
public class A_Red extends LinearOpMode {

    // 4 Mecanum Drive Motors
    private DcMotorEx frontleft = null;
    private DcMotorEx frontright = null;
    private DcMotorEx backleft = null;
    private DcMotorEx backright = null;

    // Convert from the counts per revolution of the encoder to counts per inch
    static final double HD_COUNTS_PER_REV = 28;
    static final double DRIVE_GEAR_REDUCTION = 20.15293;
    static final double WHEEL_CIRCUMFERENCE_MM = 90 * Math.PI;
    static final double DRIVE_COUNTS_PER_MM = (HD_COUNTS_PER_REV * DRIVE_GEAR_REDUCTION) / WHEEL_CIRCUMFERENCE_MM;
    static final double DRIVE_COUNTS_PER_IN = DRIVE_COUNTS_PER_MM * 25.4;

    @Override
    public void runOpMode() {

// 1. Hardware Mapping
        frontleft = hardwareMap.get(DcMotorEx.class, "frontleft");
        frontright = hardwareMap.get(DcMotorEx.class, "frontright");
        backleft = hardwareMap.get(DcMotorEx.class, "backleft");
        backright = hardwareMap.get(DcMotorEx.class, "backright");

// 2. Direction Configuration
        frontleft.setDirection(DcMotorEx.Direction.REVERSE);
        backleft.setDirection(DcMotorEx.Direction.REVERSE);
        frontright.setDirection(DcMotorEx.Direction.FORWARD);
        backright.setDirection(DcMotorEx.Direction.FORWARD);

// 3. Reset Encoders
        frontleft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontright.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backleft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backright.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        telemetry.addData("Status", "Biobuzz Checkpoints Ready!");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {

// --- CHECKPOINT 1: Gentle initial drive forward (12 inches) ---
            driveInches(14, 14, 14, 14, 0.14);
            sleep(500);

// --- CHECKPOINT 2: Gentle initial drive backward (2 inches) ---
            driveInches(-3, -3, -3, -3, 0.16);
            sleep(2000);

// --- CHECKPOINT 3: Strafe right 28 inches ---
            driveInches(28, -28, -28, 28, 0.18);

// --- CHECKPOINT 4: Controlled back up into shoot (-12 inches) ---
            driveInches(-8, -8, -8, -8, 0.2);

// --- CHECKPOINT 5: Turn into shoot (-12 inches) ---
            driveInches(8, 8, -8, -8, 0.16);
            sleep(2500);

//collect pollen
            driveInches(4, 4, 4, 4, 0.14);
            sleep(1500);

//move pack
            driveInches(-2, -2, -2, -2, 0.8);
            sleep(300);

//strafe left (parking!!!)
            driveInches(-10, 10, 10, -10, 0.18);

            telemetry.addData("Path", "Precision Checkpoints Complete!");
            telemetry.update();
        }
    }

    // Reusable helper method converting inches directly to encoder ticks
    private void driveInches(double flInches, double blInches, double frInches, double brInches, double power) {
        if (opModeIsActive()) {

            int flTarget = frontleft.getCurrentPosition() + (int)(flInches * DRIVE_COUNTS_PER_IN);
            int blTarget = backleft.getCurrentPosition() + (int)(blInches * DRIVE_COUNTS_PER_IN);
            int frTarget = frontright.getCurrentPosition() + (int)(frInches * DRIVE_COUNTS_PER_IN);
            int brTarget = backright.getCurrentPosition() + (int)(brInches * DRIVE_COUNTS_PER_IN);

            frontleft.setTargetPosition(flTarget);
            backleft.setTargetPosition(blTarget);
            frontright.setTargetPosition(frTarget);
            backright.setTargetPosition(brTarget);

            frontleft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            backleft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            frontright.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            backright.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            frontleft.setPower(power);
            backleft.setPower(power);
            frontright.setPower(power);
            backright.setPower(power);

            while (opModeIsActive() && (frontleft.isBusy() && frontright.isBusy())) {
                telemetry.addData("Status", "Reaching checkpoint...");
                telemetry.update();
            }

            frontleft.setPower(0);
            backleft.setPower(0);
            frontright.setPower(0);
            backright.setPower(0);
        }
    }
}
