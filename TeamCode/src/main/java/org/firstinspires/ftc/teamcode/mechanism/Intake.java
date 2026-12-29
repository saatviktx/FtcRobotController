package org.firstinspires.ftc.teamcode.mechanism;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake {

    DcMotor intake;
    public static final double MAX_POWER = 0.9;

    public void getIntake(HardwareMap hw) {
        intake = hw.get(DcMotor.class,"intake");
    }

    public double intakeBall(Telemetry telemetry) { //needs parameter inside? maybe intake motor
        intake.setPower(MAX_POWER);
        double iP = intake.getPower();
        telemetry.addData("Intake Power", iP);
        return intake.getPower();
    }

    public double reverseIntake(Telemetry telemetry) {
        intake.setPower(-MAX_POWER);
        double iP = intake.getPower();
        telemetry.addData("Intake Power", iP);
        return intake.getPower();
    }

    public double idleIntake(Telemetry telemetry) {
        intake.setPower(0.0);
        double iP = intake.getPower();
        telemetry.addData("Intake Power", iP);
        return intake.getPower();
    }
}
