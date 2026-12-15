package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

public class Turret {
    public static final double DEFAULT_SHOOT_SPEED = 0.7;
    public static final double DEFAULT_TRIGGER_THRESHOLD = 0.15;

    
    private final DcMotorEx turret;
    private double currentPower = 0.0;

    public Turret(HardwareMap hardwareMap, String turretMotor) {
        turret = hardwareMap.get(DcMotorEx.class, turretMotor);
        turret.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        turret.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
    }

    public void setDirection(DcMotorEx.Direction direction) {
        turret.setDirection(direction);
    }

    public void setPower(double power) {
        currentPower = Range.clip(power, -1.0, 1.0);
        turret.setPower(currentPower);
    }

    public void feed(double speed) {
        setPower(Math.abs(speed));
    }

    public void shoot() {
        feed(DEFAULT_SHOOT_SPEED);
    }

    public void shoot(double speed) {
        feed(speed);
    }

    public void reverse(double speed) {
        setPower(-Math.abs(speed));
    }

    public void stop() {
        setPower(0.0);
    }

    /**
     * Moves the turret positive with right trigger/D-Pad right and negative with left trigger/D-Pad left.
     * Stops if neither or both sides are held.
     */
    public void updateWithTriggers(Gamepad gamepad, double maxSpeed) {
        if (gamepad == null) {
            stop();
            return;
        }

        double speed = Math.abs(maxSpeed);
        boolean rightHeld = gamepad.right_trigger > DEFAULT_TRIGGER_THRESHOLD || gamepad.dpad_right;
        boolean leftHeld  = gamepad.left_trigger > DEFAULT_TRIGGER_THRESHOLD || gamepad.dpad_left;

        if (rightHeld && !leftHeld) {
            setPower(speed);
        } else if (leftHeld && !rightHeld) {
            setPower(-speed);
        } else {
            stop();
        }
    }

    /**
     * Feeds forward while the B button is held; stops when released.
     */
    public void updateWithXButton(Gamepad gamepad, double feedSpeed) {
        if (gamepad == null) {
            stop();
            return;
        }

        if (gamepad.b) {
            feed(feedSpeed);
        } else {
            stop();
        }
    }

    public double getCurrentPower() {
        return currentPower;
    }

    public double getVelocity() {
        return turret.getVelocity();
    }

    public int getCurrentPosition() {
        return turret.getCurrentPosition();
    }
}