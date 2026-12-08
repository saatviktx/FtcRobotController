package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

public class Turret {
    private final DcMotor motor;
    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;

    // Optional exact/partial cluster name filter (leave empty "" to accept any RED cluster)
    private String preferredClusterName = "";

    // Tuning constants
    private double kP = 0.025;
    private double maxPower = 0.4;
    private double angleToleranceDeg = 2.0;

    // Latest state
    private boolean tagVisible = false;
    private boolean aligned = false;
    private String detectedClusterName = "None";
    private double bearingDeg = 0.0;
    private double rangeIn = 0.0;
    private double rollDeg = 0.0;
    private double lastPower = 0.0;

    public Turret(HardwareMap hardwareMap, String motorName, String webcamName) {
        this(hardwareMap, motorName, webcamName, AprilTagGameDatabase.getCurrentGameTagLibrary());
    }

    public Turret(HardwareMap hardwareMap, String motorName, String webcamName, AprilTagLibrary tagLibrary) {
        motor = hardwareMap.get(DcMotor.class, motorName);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        AprilTagProcessor.Builder processorBuilder = new AprilTagProcessor.Builder();
        if (tagLibrary != null) {
            processorBuilder.setTagLibrary(tagLibrary);
        }
        aprilTag = processorBuilder.build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, webcamName))
                .addProcessor(aprilTag)
                .build();
    }

    public void setDirection(DcMotor.Direction direction) {
        motor.setDirection(direction);
    }

    public void setPreferredClusterName(String clusterName) {
        this.preferredClusterName = (clusterName == null) ? "" : clusterName;
    }

    public void setTuning(double kP, double maxPower, double angleToleranceDeg) {
        this.kP = kP;
        this.maxPower = maxPower;
        this.angleToleranceDeg = angleToleranceDeg;
    }

    private boolean isRedCluster(AprilTagClusterDetection clusterDet) {
        String name = (clusterDet.metadata != null && clusterDet.metadata.name != null)
                ? clusterDet.metadata.name
                : "";

        if (!preferredClusterName.isEmpty()) {
            return name.equalsIgnoreCase(preferredClusterName);
        }
        return name.toUpperCase().contains("RED");
    }

    /**
     * Tracks red 36h11 AprilTag clusters and drives the bevel-gear turret motor.
     */
    public void update(double manualOverrideX) {
        tagVisible = false;
        aligned = false;
        detectedClusterName = "None";
        bearingDeg = 0.0;
        rangeIn = 0.0;
        rollDeg = 0.0;
        double power = 0.0;

        List<AprilTagDetection> detections = aprilTag.getDetections();
        AprilTagClusterDetection chosenCluster = null;

        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                if (clusterDet.ftcPose != null && isRedCluster(clusterDet)) {
                    chosenCluster = clusterDet;
                    break;
                }
            }
        }

        if (chosenCluster != null) {
            tagVisible = true;
            detectedClusterName = (chosenCluster.metadata != null && chosenCluster.metadata.name != null)
                    ? chosenCluster.metadata.name
                    : "Red Cluster";
            bearingDeg = chosenCluster.ftcPose.bearing;
            rangeIn = chosenCluster.ftcPose.range;
            rollDeg = chosenCluster.ftcPose.roll;

            // Flip sign ('-' -> '+') if the turret turns away from the red cluster
            power = -bearingDeg * kP;
            power = Range.clip(power, -maxPower, maxPower);

            if (Math.abs(bearingDeg) <= angleToleranceDeg) {
                power = 0.0;
                aligned = true;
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

    public String getDetectedClusterName() {
        return detectedClusterName;
    }

    public double getBearingDeg() {
        return bearingDeg;
    }

    public double getRangeIn() {
        return rangeIn;
    }

    public double getRollDeg() {
        return rollDeg;
    }

    public double getLastPower() {
        return lastPower;
    }
}