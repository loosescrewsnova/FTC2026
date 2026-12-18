package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Rotates the robot until the closest allowed AprilTag is centered in the Limelight. */
public class limelightAutoalign {

    private static final int APRILTAG_PIPELINE = 8;

    public static double kP_TURN = 0.015;
    public static double TURN_TOLERANCE = 5.0; // degrees
    public static double MAX_POWER = 0.4;
    public static double MIN_POWER = 0.08;
    public static double READY_TIME = 0.1; // seconds
    public static double MAX_READY_YAW_RATE_DEGREES_PER_SECOND = 5.0;
    public static double MAX_STALENESS_MS = 100;

    private final Limelight3A limelight;
    private final int[] allowedTagIds;
    private final ElapsedTime steadyTimer = new ElapsedTime();
    private boolean settling;
    private int preferredTagId = -1;

    // Output for the drivetrain. The aligner only commands rotation.
    public double turn;
    public double tx;
    public int lockedTagId = -1;
    public boolean tagVisible;
    public boolean allianceTagSeen;
    public boolean ready;

    public limelightAutoalign(Limelight3A limelight) {
        this(limelight, new int[0]);
    }

    /** Pass alliance hive tag IDs to ignore tags from the other alliance. */
    public limelightAutoalign(Limelight3A limelight, int... allowedTagIds) {
        this.limelight = limelight;
        this.allowedTagIds = allowedTagIds;
        this.limelight.pipelineSwitch(APRILTAG_PIPELINE);
    }

    /** Call once per loop while the align button is held. */
    public void update(double yawRateDegreesPerSecond) {
        turn = 0.0;
        tagVisible = false;
        allianceTagSeen = false;
        lockedTagId = -1;
        ready = false;

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()
                || result.getStaleness() >= MAX_STALENESS_MS) {
            loseTarget();
            return;
        }

        LLResultTypes.FiducialResult best = null;
        LLResultTypes.FiducialResult preferred = null;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (!isAllowedTag(tag.getFiducialId())) {
                continue;
            }
            allianceTagSeen = true;
            if (tag.getFiducialId() == preferredTagId) {
                preferred = tag;
            }
            if (best == null
                    || Math.abs(tag.getTargetXDegrees()) < Math.abs(best.getTargetXDegrees())) {
                best = tag;
            }
        }

        // Keep following the same middle tag while it is visible, using its newest
        // position from this Limelight result. Fall back to the closest allowed tag
        // if the preferred one leaves view.
        if (preferred != null) {
            best = preferred;
        }

        if (best == null) {
            loseTarget();
            return;
        }

        tagVisible = true;
        lockedTagId = best.getFiducialId();
        preferredTagId = lockedTagId;
        tx = best.getTargetXDegrees();

        if (Math.abs(tx) > TURN_TOLERANCE) {
            // Limelight tx is positive when the tag is right of center; positive
            // drivetrain turn is clockwise, so this steers the camera toward it.
            turn = applyLimits(kP_TURN * tx);
            settling = false;
            steadyTimer.reset();
        } else if (Math.abs(yawRateDegreesPerSecond)
                <= MAX_READY_YAW_RATE_DEGREES_PER_SECOND) {
            if (!settling) {
                settling = true;
                steadyTimer.reset();
            }
            ready = steadyTimer.seconds() >= READY_TIME;
        } else {
            settling = false;
            steadyTimer.reset();
        }
    }

    /** Call when the trigger is released. */
    public void reset() {
        loseTarget();
        allianceTagSeen = false;
        preferredTagId = -1;
    }

    private void loseTarget() {
        turn = 0.0;
        tx = 0.0;
        tagVisible = false;
        lockedTagId = -1;
        ready = false;
        settling = false;
        steadyTimer.reset();
    }

    private boolean isAllowedTag(int tagId) {
        if (allowedTagIds.length == 0) {
            return true;
        }
        for (int allowedId : allowedTagIds) {
            if (tagId == allowedId) {
                return true;
            }
        }
        return false;
    }

    private double applyLimits(double power) {
        double clipped = Range.clip(power, -MAX_POWER, MAX_POWER);
        if (clipped != 0.0 && Math.abs(clipped) < MIN_POWER) {
            clipped = Math.signum(clipped) * MIN_POWER;
        }
        return clipped;
    }
}
