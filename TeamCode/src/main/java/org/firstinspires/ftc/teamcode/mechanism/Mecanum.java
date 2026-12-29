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

        imu = hwMap.get(IMU.class, "imu"); //isnt there like orientation setup?

        //Ok, now we have to set motor behaviors adn rev orientation, correct?
        front_left.setDirection(DcMotorSimple.Direction.REVERSE);
        front_right.setDirection(DcMotorSimple.Direction.FORWARD);
        back_left.setDirection(DcMotorSimple.Direction.REVERSE);
        back_right.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public void ZeroBehavior() {
        //set zero power behavior for all four motors
    }

    public void imuOrientation(RevHubOrientationOnRobot revHubOrientationOnRobot) {
        //set imu orientation and allat
    }

    //Mecanum math 🌶️🔥

}
