package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class B_Intake {

    private DcMotor intake;
    //private static final double intakeSpeed = 0.8 we need a faster intake speed, transfer speed is amazing...
            ;


    public void init(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setPower(0.0);
    }

    public void IntakeControls(Gamepad gamepad, Telemetry telemetry, double feedSpeed) {
        double targetPower = 0.0;

        if (gamepad != null && gamepad.a) {
            targetPower = feedSpeed;
        }

        double clippedPower = Range.clip(targetPower, -1.0, 1.0);
        intake.setPower(clippedPower);

        if (telemetry != null) {
            telemetry.addData("Intake Motor Power", clippedPower);
        }
    }
}