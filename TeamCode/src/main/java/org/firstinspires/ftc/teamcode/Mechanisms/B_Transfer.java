package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

public class B_Transfer {
    private final DcMotor transferMotor;
    private double currentPower = 0.0;

    public B_Transfer(HardwareMap hardwareMap, String transferMotorName) {
        transferMotor = hardwareMap.get(DcMotor.class, transferMotorName);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setDirection(DcMotor.Direction direction) {
        transferMotor.setDirection(direction);
    }

    public void setPower(double power) {
        currentPower = Range.clip(power, -1.0, 1.0);
        transferMotor.setPower(currentPower);
    }

    public void feed(double speed) {
        setPower(Math.abs(speed));
    }

    public void reverse(double speed) {
        setPower(-Math.abs(speed));
    }

    public void stop() {
        setPower(0.0);
    }

    public double getCurrentPower() {
        return currentPower;
    }
}