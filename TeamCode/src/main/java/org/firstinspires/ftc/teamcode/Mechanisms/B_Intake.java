package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
public class B_Intake {

    private DcMotorEx iMotor;
    private static final double intakeSpeed = 0.5;
    private static final double outtakeSpeed = -0.5;

    public void init (HardwareMap hardwareMap) {
        iMotor = hardwareMap.get(DcMotorEx.class, "iMotor");
        iMotor.setPower(0.0);
    }

    public void IntakeControls(Gamepad gamepad, Telemetry telemetry) {

        if (gamepad.b) {
            iMotor.setPower(intakeSpeed);
        } //push balls into robot
        else if (gamepad.a) {
            iMotor.setPower(outtakeSpeed); //push balls out of robot
        }
        else {
            iMotor.setPower(0.0); //neutral
        }

        telemetry.addData("Intake Motor Power", iMotor.getPower()); //live data for intake power
        }
    }
