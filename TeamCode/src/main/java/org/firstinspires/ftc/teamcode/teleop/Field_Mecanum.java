package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

public class Field_Mecanum extends OpMode {

    FOT_Move drive = new FOT_Move();
    double forward, strafe, rotate;

    @Override
    public void init() {
        drive.init(hardwareMap);
    }

    @Override
    public void loop() {
        forward = gamepad1.left_stick_y;
        strafe = gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_y; //EDIT CONTROLS LATER!

        drive.driveField(forward, strafe, rotate);
    }
}
