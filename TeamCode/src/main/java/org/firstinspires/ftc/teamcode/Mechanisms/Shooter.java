package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

 @Disabled
public class Shooter {
    private final DcMotor flywheelMotor;
    private double targetPower = 0.0;
    private double readyThresholdRatio = 0.85;

    public Shooter(HardwareMap hardwareMap, String flywheelMotorName) {
        flywheelMotor = hardwareMap.get(DcMotor.class, flywheelMotorName);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setDirection(DcMotor.Direction direction) {
        flywheelMotor.setDirection(direction);
    }

    public void setPower(double power) {
        targetPower = Range.clip(power, -1.0, 1.0);
        flywheelMotor.setPower(targetPower);
    }

    public void stop() {
        setPower(0.0);
    }

    public double getTargetPower() {
        return targetPower;
    }

    /**
     * Basic readiness check; tune readyThresholdRatio based on how fast your flywheel recovers.
     */
    public boolean isReady() {
        return Math.abs(targetPower) >= 0.2 && Math.abs(targetPower) >= readyThresholdRatio * 0.5;
    }
}