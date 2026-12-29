package org.firstinspires.ftc.teamcode.mechanism;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Mecanum {

    DcMotor front_left, front_right, back_left, back_right;
    public IMU imu;

    //setup time!
    public void init(HardwareMap hwMap) {
        front_left = hwMap.get(DcMotor.class, "front_left");
        front_right = hwMap.get(DcMotor.class, "front_right");
        back_left = hwMap.get(DcMotor.class, "back_left");
        back_right = hwMap.get(DcMotor.class, "back_right");

        imu = hwMap.get(IMU.class, "imu"); //isn't there like orientation setup?

        //Ok, now we have to set motor behaviors adn rev orientation, correct?
        front_left.setDirection(DcMotorSimple.Direction.REVERSE);
        front_right.setDirection(DcMotorSimple.Direction.FORWARD);
        back_left.setDirection(DcMotorSimple.Direction.REVERSE);
        back_right.setDirection(DcMotorSimple.Direction.FORWARD);

        setZeroBehavior();
        imuOrientation();
    }

    public void setZeroBehavior() {
       front_left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
       front_right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
       back_left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
       back_right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void imuOrientation() {
        RevHubOrientationOnRobot setOrientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP, //double-check
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD); //double-check

        imu.initialize(new IMU.Parameters(setOrientation));
        imu.resetYaw();

    }

    //Mecanum Math 🌶️🔥
    public void drive(double y, double x, double rx) {

        double flPower  = y + x + rx;
        double blPower   = y - x + rx;
        double frPower = y - x - rx;
        double brPower  = y + x - rx;

        front_left.setPower(flPower);
        front_right.setPower(frPower);
        back_left.setPower(blPower);
        back_right.setPower(brPower);
    }



}
