package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class Movement extends OpMode {


    public enum Intake {
        IDLE,
        INTAKE,
        REVERSE_INTAKE
    }

    public enum Transfer {
        IDLE,
        TRANSFER,
        REVERSE_TRANSFER
    }

    public enum Flywheel {
        IDLE,
        TURRET,
        REVERSE_TURRET
    }

    Intake state = Intake.IDLE;
    Transfer mode = Transfer.IDLE;
    Flywheel flywheel = Flywheel.IDLE;


    @Override
    public void init() {

    }

    @Override
    public void loop() {
        switch (state) {
            case IDLE:
                //set intake motor power to 0!
                break;

            case INTAKE:
                if (gamepad1.a) {
                    //set the constant max speed from an intake class
                    telemetry.addData("Intake Power","intake_power_CHANGETHIS");
                }
                break;

            case REVERSE_INTAKE:
                if (gamepad1.y) {
                    telemetry.addData("Intake Power","revintake_power_CHANGETHIS");
                }
                break;
        }

        switch (mode) {
            case IDLE:
                //set transfer motor power to 0!
                break;

            case TRANSFER:
                if (gamepad1.b) {
                    //set the constant max speed from a transfer class
                    telemetry.addData("Transfer Power","transfer_power_CHANGETHIS");
                }
                break;

            case REVERSE_TRANSFER:
                if (gamepad1.x) {
                    telemetry.addData("Transfer Power","revtransfer_power_CHANGETHIS");
                }
                break;
        }

        switch (flywheel) {
            case IDLE:
                //set turret motor power to 0!
                break;

            case TURRET:
                if (gamepad1.right_trigger > 0.0) {
                    //set the constant max speed from a transfer class
                    telemetry.addData("Turret Power","turret motor = 0.8-1.0");
                }
                break;

            case REVERSE_TURRET:
                if (gamepad1.right_trigger < 0.0) {
                    telemetry.addData("Turret Power","turret motor = 0.8-1.0");
                }
                break;
        }



    }
}
