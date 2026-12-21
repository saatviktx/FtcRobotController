package org.firstinspires.ftc.teamcode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

@TeleOp
public class ROT_Move {

    private DcMotor frontleft, backleft, frontright, backright;


    public void init(HardwareMap hwMap) {
        frontleft = hwMap.get(DcMotor.class, "frontleft");
        backleft = hwMap.get(DcMotor.class, "backleft");
        frontright = hwMap.get(DcMotor.class, "frontright");
        backright = hwMap.get(DcMotor.class, "backright");
        //gets class properties from Hardware Map.

        frontleft.setDirection(DcMotor.Direction.REVERSE);
        backleft.setDirection(DcMotor.Direction.REVERSE);
        frontright.setDirection(DcMotor.Direction.FORWARD);
        backright.setDirection(DcMotor.Direction.FORWARD);
        //usually left motors are reverse and right are forward

        frontleft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backleft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontright.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backright.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //Run encoder means instead of set position, all motors try to achieve set speed/velocity
    }

    public void drive(double forward, double strafe, double rotate) {
        double flPower = forward + strafe + rotate;
        double blPower = forward - strafe + rotate;
        double frPower = forward - strafe - rotate;
        double brPower = forward + strafe - rotate; //mecanum kinematic math!!!

        double maxPower = 1.0;
        double maxSpeed = 1.0; //maximum values = 1.0, easy speed change

        maxPower = Math.max(maxPower, Math.abs(flPower));
        maxPower = Math.max(maxPower, Math.abs(blPower));
        maxPower = Math.max(maxPower, Math.abs(frPower));
        maxPower = Math.max(maxPower, Math.abs(brPower));
        //checks if maxpower is higher than 1, and clamps/controls them

        frontleft.setPower(maxSpeed * (flPower / maxPower));
        backleft.setPower(maxSpeed * (blPower / maxPower));
        frontright.setPower(maxSpeed * (frPower / maxPower));
        backright.setPower(maxSpeed * (brPower / maxPower));
    }

    }

