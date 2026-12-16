package org.firstinspires.ftc.teamcode.Subsystems.AutoAlign;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Subsystems.IMUOrthogonalNew;
import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrive;

/** Red and blue autonomous modes that rotate to center an alliance AprilTag. */
public abstract class HiveAutoAlignBase extends LinearOpMode {

    private static final int APRILTAG_PIPELINE = 8;
    private static final double MAX_ALIGNMENT_SECONDS = 8.0;
    private static final double MAX_STALENESS_MS = 100.0;
    private static final double TURN_KP = 0.015;
    private static final double TURN_TOLERANCE_DEGREES = 1.0;
    private static final double MAX_READY_YAW_RATE_DEGREES_PER_SECOND = 5.0;
    private static final double MAX_TURN_POWER = 0.4;
    private static final double MIN_TURN_POWER = 0.08;
    private static final double SETTLE_SECONDS = 0.25;

    protected abstract int[] getAllianceTagIds();

    protected abstract String getAllianceName();

    @Override
    public final void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        IMUOrthogonalNew imu = new IMUOrthogonalNew(hardwareMap);
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        AlignController aligner = new AlignController(limelight, getAllianceTagIds());
        ElapsedTime alignmentTimer = new ElapsedTime();

        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();
        imu.resetYaw();
        drive.resetPose();

        telemetry.addData("Mode", "%s hive facing alignment", getAllianceName());
        telemetry.addLine("This mode only rotates; it does not drive forward or strafe.");
        telemetry.addLine("Place the robot where the hive tag is visible, then press START.");
        telemetry.update();

        waitForStart();

        try {
            alignmentTimer.reset();
            while (opModeIsActive()
                    && !aligner.ready
                    && alignmentTimer.seconds() < MAX_ALIGNMENT_SECONDS) {
                aligner.update(imu.getYawVelocity());
                drive.updateOdometry(imu.getYawRadians());
                drive.mecanumDrive(0.0, 0.0, aligner.turn);

                telemetry.addData("Alliance", getAllianceName());
                telemetry.addData("State", aligner.tagVisible ? "Facing tag"
                        : aligner.allianceTagSeen ? "Waiting for current tag data"
                        : "Searching for hive tag");
                telemetry.addData("Tag ID", aligner.lockedTagId);
                telemetry.addData("Tag visible", aligner.tagVisible);
                telemetry.addData("Horizontal error tx", "%.2f°", aligner.tx);
                telemetry.addData("Yaw rate", "%.1f°/s", aligner.yawRateDegreesPerSecond);
                telemetry.addData("Turn power", "%.2f", aligner.turn);
                telemetry.addData("Odometry pose", "X %.1f | Y %.1f | H %.1f°",
                        drive.getX(), drive.getY(), drive.getHeadingDegrees());
                telemetry.addData("Elapsed", "%.1f / %.1f s",
                        alignmentTimer.seconds(), MAX_ALIGNMENT_SECONDS);
                telemetry.update();
                idle();
            }
        } finally {
            drive.stop();
            limelight.stop();
        }

        if (aligner.ready) {
            telemetry.addData("Result", "%s tag centered", getAllianceName());
        } else if (opModeIsActive() && alignmentTimer.seconds() >= MAX_ALIGNMENT_SECONDS) {
            telemetry.addLine("Alignment timed out; robot stopped.");
        } else {
            telemetry.addLine("Alignment stopped.");
        }
        telemetry.update();
    }

    private static class AlignController {
        private final Limelight3A limelight;
        private final int[] allowedTagIds;
        private final ElapsedTime settleTimer = new ElapsedTime();
        private boolean settling;
        private boolean allianceTagSeen;
        private double turn;
        private double tx;
        private double yawRateDegreesPerSecond;
        private int lockedTagId = -1;
        private boolean tagVisible;
        private boolean ready;

        private AlignController(Limelight3A limelight, int[] allowedTagIds) {
            this.limelight = limelight;
            this.allowedTagIds = allowedTagIds;
        }

        private void update(double yawRateDegreesPerSecond) {
            turn = 0.0;
            this.yawRateDegreesPerSecond = yawRateDegreesPerSecond;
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
            for (LLResultTypes.FiducialResult candidate : result.getFiducialResults()) {
                if (!isAllowedTag(candidate.getFiducialId())) {
                    continue;
                }
                allianceTagSeen = true;
                if (best == null
                        || Math.abs(candidate.getTargetXDegrees())
                        < Math.abs(best.getTargetXDegrees())) {
                    best = candidate;
                }
            }

            if (best == null) {
                loseTarget();
                return;
            }

            tagVisible = true;
            lockedTagId = best.getFiducialId();
            tx = best.getTargetXDegrees();

            if (Math.abs(tx) > TURN_TOLERANCE_DEGREES) {
                turn = applyLimits(TURN_KP * tx);
                settling = false;
                settleTimer.reset();
            } else if (Math.abs(yawRateDegreesPerSecond)
                    <= MAX_READY_YAW_RATE_DEGREES_PER_SECOND) {
                if (!settling) {
                    settling = true;
                    settleTimer.reset();
                }
                ready = settleTimer.seconds() >= SETTLE_SECONDS;
            } else {
                settling = false;
                settleTimer.reset();
            }
        }

        private boolean isAllowedTag(int tagId) {
            for (int allowedId : allowedTagIds) {
                if (tagId == allowedId) {
                    return true;
                }
            }
            return false;
        }

        private void loseTarget() {
            turn = 0.0;
            tx = 0.0;
            tagVisible = false;
            lockedTagId = -1;
            ready = false;
            settling = false;
            settleTimer.reset();
        }

        private double applyLimits(double power) {
            double clipped = Range.clip(power, -MAX_TURN_POWER, MAX_TURN_POWER);
            if (clipped != 0.0 && Math.abs(clipped) < MIN_TURN_POWER) {
                clipped = Math.signum(clipped) * MIN_TURN_POWER;
            }
            return clipped;
        }
    }
}
