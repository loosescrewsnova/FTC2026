package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class LimelightLocalizer {

    private final Limelight3A limelight;
    private LLResult latestResult;
    private boolean seesAprilTag = false;

    public LimelightLocalizer(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(8); // your AprilTag pipeline
    }

    public void start() {
        limelight.start();
    }

    /** Call once per loop BEFORE reading pose. Pass the corrected robot yaw in degrees. */
    public void update(double robotYawDegrees) {
        limelight.updateRobotOrientation(robotYawDegrees);
        latestResult = limelight.getLatestResult();

        seesAprilTag = latestResult != null
                && latestResult.isValid()
                && !latestResult.getFiducialResults().isEmpty();
    }

    /** True if the Limelight currently sees any AprilTag. */
    public boolean hasValidTarget() {
        return seesAprilTag;
    }

    public double getFieldXInches() {
        Pose3D pose = latestResult.getBotpose();
        return pose.getPosition().toUnit(DistanceUnit.INCH).x;
    }

    public double getFieldYInches() {
        Pose3D pose = latestResult.getBotpose();
        return pose.getPosition().toUnit(DistanceUnit.INCH).y;
    }

    public double getFieldHeadingRadians() {
        Pose3D pose = latestResult.getBotpose();
        return pose.getOrientation().getYaw(AngleUnit.RADIANS);
    }

    public double getTx() {
        if (!seesAprilTag || latestResult == null) {
            return 0;
        }

        LLResultTypes.FiducialResult closestToCenter = null;
        for (LLResultTypes.FiducialResult tag : latestResult.getFiducialResults()) {
            if (closestToCenter == null
                    || Math.abs(tag.getTargetXDegrees())
                    < Math.abs(closestToCenter.getTargetXDegrees())) {
                closestToCenter = tag;
            }
        }

        return closestToCenter == null ? 0 : closestToCenter.getTargetXDegrees();
    }
}
