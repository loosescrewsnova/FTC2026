package org.firstinspires.ftc.teamcode.Auto.Red;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Limelight Scoring Red (Vihaan)", group = "Reds")
public class LimelightScoringRedVihaan extends OpMode {

    private static final int APRILTAG_PIPELINE = 8;
    private static final double FEEDER_START_DELAY_SECONDS = 1.5;
    private static final double FIRST_FEEDING_TIME_SECONDS = 7.5;
    private static final double APRILTAG_CHECK_SECONDS = 2.0;
    private static final double SECOND_FEEDING_TIME_SECONDS = 5.0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(54.7, 8.0, 270);
    private final Pose shootingPose = poseFactory.of(58.63, 14.5, 270);
    private final Pose extraScoringPose = poseFactory.of(12, 10.08, 260);
    private final Pose curveControlPose = poseFactory.of(15.3, 43.31, 0);
    // No end heading was provided; keep the robot facing the same field direction as the control point.
    private final Pose curveEndPose = poseFactory.of(9.31, 103.7, 0);

    private com.pedropathing.follower.Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Feeder feeder;
    private Limelight3A limelight;
    private ElapsedTime stateTimer;

    private Path pathToShooting;
    private Path pathToExtraScoring;
    private Path pathBackToShooting;
    private Path pathToCurveEnd;

    private enum AutoState {
        TO_SHOOTING_POINT,
        WAITING_TO_FEED,
        FIRST_FEEDING_PERIOD,
        CHECKING_APRILTAG,
        TO_EXTRA_SCORING_POINT,
        RETURNING_TO_SHOOTING_POINT,
        SECOND_FEEDING_PERIOD,
        TO_CURVE_END,
        COMPLETE
    }

    private AutoState state;
    private boolean seesAprilTag;
    private String selectedOption = "Waiting for AprilTag check";

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        feeder = new Feeder(hardwareMap);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        stateTimer = new ElapsedTime();

        limelight.pipelineSwitch(APRILTAG_PIPELINE);

        pathToShooting = line(startPose, shootingPose)
                .linear(startPose, shootingPose);
        pathToExtraScoring = line(shootingPose, extraScoringPose)
                .linear(shootingPose, extraScoringPose);
        pathBackToShooting = line(extraScoringPose, shootingPose)
                .linear(extraScoringPose, shootingPose);
        pathToCurveEnd = curve(shootingPose, curveControlPose, curveEndPose)
                .linear(shootingPose, curveEndPose);

        follower.setPose(startPose);
        feeder.stop();

        telemetry.addLine("Limelight Scoring Red Vihaan ready");
        telemetry.addData("Start", "(%.2f, %.2f) | %.0f°",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addData("Shooting point", "(%.2f, %.2f) | %.0f°",
                shootingPose.x(), shootingPose.y(), Math.toDegrees(shootingPose.heading()));
        telemetry.addData("Extra scoring point", "(%.2f, %.2f) | %.0f°",
                extraScoringPose.x(), extraScoringPose.y(), Math.toDegrees(extraScoringPose.heading()));
        telemetry.addData("Curve end", "(%.2f, %.2f) | %.0f°",
                curveEndPose.x(), curveEndPose.y(), Math.toDegrees(curveEndPose.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        limelight.start();
        intake.run();
        shooter.run(0.5);
        feeder.stop();

        state = AutoState.TO_SHOOTING_POINT;
        follower.follow(pathToShooting);
    }

    @Override
    public void loop() {
        follower.update();
        seesAprilTag = seesRedAprilTag();

        switch (state) {
            case TO_SHOOTING_POINT:
                if (!follower.isBusy()) {
                    stateTimer.reset();
                    state = AutoState.WAITING_TO_FEED;
                }
                break;

            case WAITING_TO_FEED:
                if (stateTimer.seconds() >= FEEDER_START_DELAY_SECONDS) {
                    feeder.run();
                    stateTimer.reset();
                    state = AutoState.FIRST_FEEDING_PERIOD;
                }
                break;

            case FIRST_FEEDING_PERIOD:
                if (stateTimer.seconds() >= FIRST_FEEDING_TIME_SECONDS) {
                    feeder.stop();
                    stateTimer.reset();
                    state = AutoState.CHECKING_APRILTAG;
                }
                break;

            case CHECKING_APRILTAG:
                if (stateTimer.seconds() >= APRILTAG_CHECK_SECONDS) {
                    if (seesAprilTag) {
                        selectedOption = "AprilTags tracked: extra scoring trip";
                        state = AutoState.TO_EXTRA_SCORING_POINT;
                        follower.follow(pathToExtraScoring);
                    } else {
                        selectedOption = "AprilTags not tracked: direct curve";
                        state = AutoState.TO_CURVE_END;
                        follower.follow(pathToCurveEnd);
                    }
                }
                break;

            case TO_EXTRA_SCORING_POINT:
                if (!follower.isBusy()) {
                    state = AutoState.RETURNING_TO_SHOOTING_POINT;
                    follower.follow(pathBackToShooting);
                }
                break;

            case RETURNING_TO_SHOOTING_POINT:
                if (!follower.isBusy()) {
                    feeder.run();
                    stateTimer.reset();
                    state = AutoState.SECOND_FEEDING_PERIOD;
                }
                break;

            case SECOND_FEEDING_PERIOD:
                if (stateTimer.seconds() >= SECOND_FEEDING_TIME_SECONDS) {
                    feeder.stop();
                    state = AutoState.TO_CURVE_END;
                    follower.follow(pathToCurveEnd);
                }
                break;

            case TO_CURVE_END:
                if (!follower.isBusy()) {
                    follower.stop();
                    feeder.stop();
                    state = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                // Intake and shooter stay on until the OpMode is stopped.
                break;
        }

        telemetry.addData("Route state", state);
        telemetry.addData("Selected route", selectedOption);
        telemetry.addData("AprilTag visible", seesAprilTag);
        telemetry.addData("Follower busy", follower.isBusy());
        telemetry.addData("Pose", "X %.2f | Y %.2f | H %.1f°",
                follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        if (state == AutoState.WAITING_TO_FEED) {
            telemetry.addData("Feeder starts in", "%.1f s",
                    Math.max(0.0, FEEDER_START_DELAY_SECONDS - stateTimer.seconds()));
        } else if (state == AutoState.FIRST_FEEDING_PERIOD) {
            telemetry.addData("First feeding period", "%.1f / %.1f s",
                    stateTimer.seconds(), FIRST_FEEDING_TIME_SECONDS);
        } else if (state == AutoState.CHECKING_APRILTAG) {
            telemetry.addData("AprilTag check", "%.1f / %.1f s",
                    stateTimer.seconds(), APRILTAG_CHECK_SECONDS);
        } else if (state == AutoState.SECOND_FEEDING_PERIOD) {
            telemetry.addData("Second feeding period", "%.1f / %.1f s",
                    stateTimer.seconds(), SECOND_FEEDING_TIME_SECONDS);
        }
        telemetry.update();
    }

    private boolean seesRedAprilTag() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return false;
        }

        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int tagId = tag.getFiducialId();
            if (tagId == 30 || tagId == 31 || tagId == 32 || tagId == 33) {
                return true;
            }
        }
        return false;
    }

    private void stopMechanisms() {
        intake.stop();
        shooter.stop();
        feeder.stop();
        if (follower != null) {
            follower.stop();
        }
    }

    @Override
    public void stop() {
        stopMechanisms();
    }
}
