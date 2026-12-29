package org.firstinspires.ftc.teamcode.mechanism;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Transfer {

    DcMotor transfer;
    private static final double MAX_POWER = 0.9;

    public void getTransfer(HardwareMap hw) {
        transfer = hw.get(DcMotor.class, "transfer");
    }

    public double transferBall(Telemetry telemetry) {
        transfer.setPower(MAX_POWER);
        double tP = transfer.getPower();
        telemetry.addData("Transfer Power", tP);
        return tP;
    }

    public double reverseTransfer(Telemetry telemetry) {
        transfer.setPower(-MAX_POWER);
        double tP = transfer.getPower();
        telemetry.addData("Transfer Power", tP);
        return tP;
    }

    public double idleTransfer(Telemetry telemetry) {
        transfer.setPower(0.0);
        double tP = transfer.getPower();
        telemetry.addData("Transfer Power", tP);
        return tP;
    }

    /*
    THINGS TO NOTE:
    - one motor powers three layers of transfer
    - this means there will be an editing/conditional of some sort

     */

}
