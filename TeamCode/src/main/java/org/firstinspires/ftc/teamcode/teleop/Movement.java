package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.mechanism.Intake;
import org.firstinspires.ftc.teamcode.mechanism.Transfer;
import org.firstinspires.ftc.teamcode.mechanism.Mecanum;

@TeleOp
public class Movement extends OpMode {

    Mecanum mecanum = new Mecanum();
    Intake intake = new Intake();

    Transfer transfer = new Transfer();

    public enum Intaking {
        IDLE,
        INTAKING,
        REVERSE_INTAKING
    }

    public enum Transfering {
        IDLE,
        TRANSFER,
        REVERSE_TRANSFER
    }

    public enum Flywheel {
        IDLE,
        TURRET,
        REVERSE_TURRET
    }

    Intaking state = Intaking.IDLE;
    Transfering mode = Transfering.IDLE;
    Flywheel flywheel = Flywheel.IDLE;


    @Override
    public void init() {

        mecanum.init(hardwareMap);
        intake.getIntake(hardwareMap);
        transfer.getTransfer(hardwareMap);

    }

    @Override
    public void loop() {

        //DRIVING METHOD
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        if (Math.abs(forward) < 0.1) {
            forward = 0.0;
        }

        if (Math.abs(strafe) < 0.1) {
            strafe = 0.0;
        }

        if (Math.abs(rotate) < 0.1) {
            rotate = 0.0;
        } //DEADZONES NEED TO BE CLEANED UP NOT URGENT!!!

        mecanum.drive(forward, strafe, rotate);


        //intaking CONTROLS

        if (gamepad1.a) {
            state = Intaking.INTAKING;
        } else if (gamepad1.y) {
            state = Intaking.REVERSE_INTAKING;
        } else {
            state = Intaking.IDLE;
        }

        //TRANSFER CONTROLS

        if (gamepad1.b) {
            mode = Transfering.TRANSFER;
        } else if (gamepad1.x) {
            mode = Transfering.REVERSE_TRANSFER;
        } else {
            mode = Transfering.IDLE;
        }

        //FLYWHEEL CONTROLS

        if (gamepad1.right_trigger > 0.5) {
            flywheel = Flywheel.TURRET;
        }

        else if (gamepad1.right_trigger < 0.5 && gamepad1.right_trigger > 0.1) {
            flywheel = Flywheel.REVERSE_TURRET;
        }

        else {
            flywheel = Flywheel.IDLE;
        }

        switch (state) {
            case IDLE:
                intake.idleIntake(telemetry);
                break;

            case INTAKING:
                intake.intakeBall(telemetry);
                break;

            case REVERSE_INTAKING:
                intake.reverseIntake(telemetry);
                break;
        }

        switch (mode) {
            case IDLE:
                transfer.idleTransfer(telemetry);
                break;

            case TRANSFER:
                transfer.transferBall(telemetry);
                break;

            case REVERSE_TRANSFER:
                transfer.reverseTransfer(telemetry);;
                break;
        }

        switch (flywheel) {
            case IDLE:
                //set turret motor power to 0!
                break;

            case TURRET:
                //set the constant max speed from a transfer class
                break;

            case REVERSE_TURRET:
                break;
        }



    }
}
