package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "AUTONPLEASE")
public class A_Red extends LinearOpMode {

    private DcMotor frontleft, frontright, backleft, backright;
    private DcMotor intake, transfer, turret;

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

        /*setMotorMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setMotorMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setMotorZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);*/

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

        waitForStart();

        if (opModeIsActive()) {
            // Spin turret, then feed with intake + transfer
            turret.setPower(0.75);
            sleep(5000);
            intake.setPower(0.70);
            transfer.setPower(0.70);
            sleep(2000);

            intake.setPower(0.0);
            transfer.setPower(0.0);
            turret.setPower(0.0);

            // Strafe left with mecanum drive (FL-, FR+, BL+, BR-)
            setMecanumPower(0.0, -0.50);
            sleep(1000);
            stopDrive();
        }
    }

    // forward > 0 = forward, strafe > 0 = right, strafe < 0 = left
    private void setMecanumPower(double forward, double strafe) {
        frontleft.setPower(forward + strafe);
        frontright.setPower(forward - strafe);
        backleft.setPower(forward - strafe);
        backright.setPower(forward + strafe);
    }

    private void stopDrive() {
        setMecanumPower(0.0, 0.0);
    }
}