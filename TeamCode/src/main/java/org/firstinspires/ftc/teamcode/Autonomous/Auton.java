package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Autonomous(name = "4INCH")
public class Auton extends LinearOpMode {

    private static final double BASE_CORE_TICKS = 28.0;
    private static final double GEAR_RATIO = (68.0 / 13.0) * (84.0 / 29.0);
    private static final double TICKS_PER_MOTOR_REV = BASE_CORE_TICKS * GEAR_RATIO;
    private static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;
    private static final double COUNTS_PER_INCH = TICKS_PER_MOTOR_REV / (WHEEL_DIAMETER_INCHES * Math.PI);

    private static final double DRIVE_SPEED = 0.50;
    private static final double TARGET_INCHES = 2.0;
    private static final long TIMEOUT_MS = 3000L;

    private DcMotorEx frontleft, frontright, backleft, backright;

    @Override
    public void runOpMode() {
        frontleft  = hardwareMap.get(DcMotorEx.class, "frontleft");
        frontright = hardwareMap.get(DcMotorEx.class, "frontright");
        backleft   = hardwareMap.get(DcMotorEx.class, "backleft");
        backright  = hardwareMap.get(DcMotorEx.class, "backright");

        frontleft.setDirection(DcMotorEx.Direction.REVERSE);
        backleft.setDirection(DcMotorEx.Direction.REVERSE);
        frontright.setDirection(DcMotorEx.Direction.FORWARD);
        backright.setDirection(DcMotorEx.Direction.FORWARD);

        DcMotorEx[] driveMotors = {frontleft, frontright, backleft, backright};
        for (DcMotorEx m : driveMotors) {
            m.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }

        waitForStart();

        if (opModeIsActive()) {
            int deltaTicks = (int) Math.round(TARGET_INCHES * COUNTS_PER_INCH);

            for (DcMotorEx m : driveMotors) {
                m.setTargetPosition(m.getCurrentPosition() + deltaTicks);
                m.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
                m.setPower(DRIVE_SPEED);
            }

            long start = System.currentTimeMillis();
            while (opModeIsActive()
                    && (System.currentTimeMillis() - start) < TIMEOUT_MS
                    && (frontleft.isBusy() || frontright.isBusy() || backleft.isBusy() || backright.isBusy())) {
                idle();
            }

            for (DcMotorEx m : driveMotors) {
                m.setPower(0.0);
                m.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            }
        }
    }
}