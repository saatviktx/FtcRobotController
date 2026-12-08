package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

public class Turret {
    private final DcMotorEx motor;
    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;

    // Tuning constants
    private int targetTagId = 1;
    private double kP = 0.025;
    private double maxPower = 0.4;
    private double angleToleranceDeg = 2.0;

    // Latest state
    private boolean tagVisible = false;
    private boolean aligned = false;
    private double bearingDeg = 0.0;
    private double rangeIn = 0.0;
    private double lastPower = 0.0;

    public Turret(HardwareMap hardwareMap, String motorName, String webcamName) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        aprilTag = new AprilTagProcessor.Builder().build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, webcamName))
                .addProcessor(aprilTag)
                .build();
    }

    public void setDirection(DcMotorEx.Direction direction) {
        motor.setDirection(direction);
    }

    public void setTargetTagId(int id) {
        this.targetTagId = id;
    }

    public void setTuning(double kP, double maxPower, double angleToleranceDeg) {
        this.kP = kP;
        this.maxPower = maxPower;
        this.angleToleranceDeg = angleToleranceDeg;
    }

    /**
     * Updates AprilTag tracking and applies power to the bevel-gear motor.
     * @param manualOverrideX Optional manual stick input (-1 to 1); overrides auto-aim if |input| > deadzone.
     */
    public void update(double manualOverrideX) {
        tagVisible = false;
        aligned = false;
        bearingDeg = 0.0;
        rangeIn = 0.0;
        double power = 0.0;

        List<AprilTagDetection> detections = aprilTag.getDetections();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDetection = (AprilTagSingleDetection) detection;

                if (singleDetection.id == targetTagId && singleDetection.ftcPose != null) {
                    tagVisible = true;
                    bearingDeg = singleDetection.ftcPose.bearing;
                    rangeIn = singleDetection.ftcPose.range;

                    // Flip sign ('-' -> '+') if the turret turns away from the tag
                    power = -bearingDeg * kP;
                    power = Range.clip(power, -maxPower, maxPower);

                    if (Math.abs(bearingDeg) <= angleToleranceDeg) {
                        power = 0.0;
                        aligned = true;
                    }
                    break;
                }
            }
        }

        if (Math.abs(manualOverrideX) > 0.1) {
            power = Range.clip(manualOverrideX * 0.3, -maxPower, maxPower);
            aligned = false;
        }

        motor.setPower(power);
        lastPower = power;
    }

    public void stop() {
        motor.setPower(0.0);
        lastPower = 0.0;
    }

    public void close() {
        stop();
        visionPortal.close();
    }

    public boolean isTagVisible() {
        return tagVisible;
    }

    public boolean isAligned() {
        return aligned;
    }

    public double getBearingDeg() {
        return bearingDeg;
    }

    public double getRangeIn() {
        return rangeIn;
    }

    public double getLastPower() {
        return lastPower;
    }
}