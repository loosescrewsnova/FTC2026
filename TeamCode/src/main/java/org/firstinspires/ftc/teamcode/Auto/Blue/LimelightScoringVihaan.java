package org.firstinspires.ftc.teamcode.Auto.Blue;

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

@Autonomous(name = "Limelight Scoring (Vihaan)", group = "Blues")
public class LimelightScoringVihaan extends OpMode {

    private static final int APRILTAG_PIPELINE = 8;
    private static final double FEEDING_TIME_SECONDS = 7.5;
    private static final double VISIBILITY_CHECK_SECONDS = 2.5;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(133.2, 8.0, 90);
    private final Pose firstWaypointPose = poseFactory.of(109.15, 114.47, 90);
    private final Pose shootingPose = poseFactory.of(83.6, 126.5, 90);
    private final Pose extraScoringPose = poseFactory.of(131.58, 135.0, 85);
    private final Pose curveControlPose = poseFactory.of(116.05, 91.61, 90);
    private final Pose curveEndPose = poseFactory.of(130.91, 32.83, 85);

    private com.pedropathing.follower.Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Feeder feeder;
    private Limelight3A limelight;
    private ElapsedTime stateTimer;

    private Path pathToWaypoint;
    private Path pathToShooting;
    private Path pathToExtraScoring;
    private Path pathBackToShooting;
    private Path pathToEnd;

    private enum AutoState {
        TO_FIRST_WAYPOINT,
        TO_SHOOTING_POINT,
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
    private String selectedOption = "Waiting for visibility check";

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        feeder = new Feeder(hardwareMap);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        stateTimer = new ElapsedTime();

        limelight.pipelineSwitch(APRILTAG_PIPELINE);

        pathToWaypoint = line(startPose, firstWaypointPose)
                .linear(startPose, firstWaypointPose);
        pathToShooting = line(firstWaypointPose, shootingPose)
                .linear(firstWaypointPose, shootingPose);
        pathToExtraScoring = line(shootingPose, extraScoringPose)
                .linear(shootingPose, extraScoringPose);
        pathBackToShooting = line(extraScoringPose, shootingPose)
                .linear(extraScoringPose, shootingPose);
        pathToEnd = curve(shootingPose, curveControlPose, curveEndPose)
                .linear(shootingPose, curveEndPose);

        follower.setPose(startPose);
        feeder.stop();

        telemetry.addLine("Limelight Scoring Vihaan ready");
        telemetry.addData("Start", "(%.2f, %.2f) | %.0f°",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addData("First waypoint", "(%.2f, %.2f) | %.0f°",
                firstWaypointPose.x(), firstWaypointPose.y(), Math.toDegrees(firstWaypointPose.heading()));
        telemetry.addData("Shooting point", "(%.2f, %.2f) | %.0f°",
                shootingPose.x(), shootingPose.y(), Math.toDegrees(shootingPose.heading()));
        telemetry.addData("Option 1 point", "(%.2f, %.2f) | %.0f°",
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

        state = AutoState.TO_FIRST_WAYPOINT;
        follower.follow(pathToWaypoint);
    }

    @Override
    public void loop() {
        follower.update();
        seesAprilTag = seesBlueAprilTag();

        switch (state) {
            case TO_FIRST_WAYPOINT:
                if (!follower.isBusy()) {
                    state = AutoState.TO_SHOOTING_POINT;
                    follower.follow(pathToShooting);
                }
                break;

            case TO_SHOOTING_POINT:
                if (!follower.isBusy()) {
                    feeder.run();
                    stateTimer.reset();
                    state = AutoState.FIRST_FEEDING_PERIOD;
                }
                break;

            case FIRST_FEEDING_PERIOD:
                if (stateTimer.seconds() >= FEEDING_TIME_SECONDS) {
                    feeder.stop();
                    stateTimer.reset();
                    state = AutoState.CHECKING_APRILTAG;
                }
                break;

            case CHECKING_APRILTAG:
                if (stateTimer.seconds() >= VISIBILITY_CHECK_SECONDS) {
                    if (seesAprilTag) {
                        selectedOption = "Option 1: AprilTag visible";
                        state = AutoState.TO_EXTRA_SCORING_POINT;
                        follower.follow(pathToExtraScoring);
                    } else {
                        selectedOption = "Option 2: AprilTag not visible";
                        state = AutoState.TO_CURVE_END;
                        follower.follow(pathToEnd);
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
                if (stateTimer.seconds() >= FEEDING_TIME_SECONDS) {
                    feeder.stop();
                    state = AutoState.TO_CURVE_END;
                    follower.follow(pathToEnd);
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
        if (state == AutoState.FIRST_FEEDING_PERIOD || state == AutoState.SECOND_FEEDING_PERIOD) {
            telemetry.addData("Feeding", "%.1f / %.1f s",
                    stateTimer.seconds(), FEEDING_TIME_SECONDS);
        } else if (state == AutoState.CHECKING_APRILTAG) {
            telemetry.addData("Visibility check", "%.1f / %.1f s",
                    stateTimer.seconds(), VISIBILITY_CHECK_SECONDS);
        }
        telemetry.update();
    }

    private boolean seesBlueAprilTag() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return false;
        }

        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int tagId = tag.getFiducialId();
            if (tagId == 38 || tagId == 39 || tagId == 40 || tagId == 41) {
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
