package org.firstinspires.ftc.teamcode.teleop;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.mechanism.Transfer;
import org.firstinspires.ftc.teamcode.mechanism.Intake;
import org.firstinspires.ftc.teamcode.mechanism.Turret;

public class GameControls extends LinearOpMode {
    public Gamepad gamepad1;

    Intake state = Intake.IDLE;
    Transfer mode = Transfer.IDLE;

    enum Intake {
        IDLE,
        INTAKE,
        REVERSE
    }

    enum Transfer {
        IDLE,
        TRANSFER,
        REVERSE
    }

    @Override
    public void runOpMode() {

        waitForStart();

        while (opModeIsActive()) {

        }

    }
}
