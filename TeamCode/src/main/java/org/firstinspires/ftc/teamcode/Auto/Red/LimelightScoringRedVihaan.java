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
    private static final double INITIAL_INTAKE_SECONDS = 1.0;
    private static final double FIRST_FEEDING_TIME_SECONDS = 8.0;
    private static final double GARDEN_INTAKE_SECONDS = 4.0;
    private static final double SECOND_FEEDING_TIME_SECONDS = 7.5;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(58.66, 9.2, 270);
    private final Pose shootingPose = poseFactory.of(58.66, 10.9, 270);
    private final Pose gardenPose = poseFactory.of(10.4, 10.4, 265);
    private final Pose curveControlPose = poseFactory.of(31.62, 65.37, 270);
    private final Pose curveEndPose = poseFactory.of(58.66, 10.91, 270);

    private com.pedropathing.follower.Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Feeder feeder;
    private Limelight3A limelight;
    private ElapsedTime stateTimer;

    private Path pathToShooting;
    private Path pathToGarden;
    private Path pathBackToShooting;
    private Path pathToCurveEnd;

    private enum AutoState {
        TO_SHOOTING_POINT,
        INITIAL_INTAKE,
        FIRST_FEEDING_PERIOD,
        CHECKING_APRILTAG,
        TO_GARDEN,
        INTAKING_AT_GARDEN,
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
        pathToGarden = line(shootingPose, gardenPose)
                .linear(shootingPose, gardenPose);
        pathBackToShooting = line(gardenPose, shootingPose)
                .linear(gardenPose, shootingPose);
        pathToCurveEnd = curve(shootingPose, curveControlPose, curveEndPose)
                .linear(shootingPose, curveEndPose);

        follower.setPose(startPose);
        feeder.stop();

        telemetry.addLine("Limelight Scoring Red Vihaan ready");
        telemetry.addData("Start", "(%.2f, %.2f) | %.0f°",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addData("Shooting point", "(%.2f, %.2f) | %.0f°",
                shootingPose.x(), shootingPose.y(), Math.toDegrees(shootingPose.heading()));
        telemetry.addData("Garden point", "(%.2f, %.2f) | %.0f°",
                gardenPose.x(), gardenPose.y(), Math.toDegrees(gardenPose.heading()));
        telemetry.addData("Curve control", "(%.2f, %.2f) | %.0f°",
                curveControlPose.x(), curveControlPose.y(), Math.toDegrees(curveControlPose.heading()));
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
                    state = AutoState.INITIAL_INTAKE;
                }
                break;

            case INITIAL_INTAKE:
                if (stateTimer.seconds() >= INITIAL_INTAKE_SECONDS) {
                    feeder.run();
                    stateTimer.reset();
                    state = AutoState.FIRST_FEEDING_PERIOD;
                }
                break;

            case FIRST_FEEDING_PERIOD:
                if (stateTimer.seconds() >= FIRST_FEEDING_TIME_SECONDS) {
                    feeder.stop();
                    state = AutoState.CHECKING_APRILTAG;
                }
                break;

            case CHECKING_APRILTAG:
                if (seesAprilTag) {
                    selectedOption = "Red AprilTag detected: direct curve";
                    state = AutoState.TO_CURVE_END;
                    follower.follow(pathToCurveEnd);
                } else {
                    selectedOption = "No red AprilTag: garden, return, then curve";
                    shooter.stop();
                    feeder.stop();
                    intake.run();
                    state = AutoState.TO_GARDEN;
                    follower.follow(pathToGarden);
                }
                break;

            case TO_GARDEN:
                if (!follower.isBusy()) {
                    stateTimer.reset();
                    state = AutoState.INTAKING_AT_GARDEN;
                }
                break;

            case INTAKING_AT_GARDEN:
                if (stateTimer.seconds() >= GARDEN_INTAKE_SECONDS) {
                    state = AutoState.RETURNING_TO_SHOOTING_POINT;
                    follower.follow(pathBackToShooting);
                }
                break;

            case RETURNING_TO_SHOOTING_POINT:
                if (!follower.isBusy()) {
                    shooter.run(0.5);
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
        if (state == AutoState.INITIAL_INTAKE) {
            telemetry.addData("Initial intake", "%.1f / %.1f s",
                    stateTimer.seconds(), INITIAL_INTAKE_SECONDS);
        } else if (state == AutoState.FIRST_FEEDING_PERIOD) {
            telemetry.addData("First feeding period", "%.1f / %.1f s",
                    stateTimer.seconds(), FIRST_FEEDING_TIME_SECONDS);
        } else if (state == AutoState.SECOND_FEEDING_PERIOD) {
            telemetry.addData("Second feeding period", "%.1f / %.1f s",
                    stateTimer.seconds(), SECOND_FEEDING_TIME_SECONDS);
        } else if (state == AutoState.INTAKING_AT_GARDEN) {
            telemetry.addData("Garden intake", "%.1f / %.1f s",
                    stateTimer.seconds(), GARDEN_INTAKE_SECONDS);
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
