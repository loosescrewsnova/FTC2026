package org.firstinspires.ftc.teamcode.Auto.Red;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Red Scoring (Vihaan)", group = "Reds")
public class ScoringRedVihaan extends OpMode {

    private static final double FEEDER_START_DELAY_SECONDS = 1.0;
    private static final double FEEDING_TIME_SECONDS = 7.5;
    // Tune these against the measured pose shown in telemetry at each alignment point.
    public static double ALIGNMENT_POSITION_TOLERANCE_INCHES = 0.75;
    public static double ALIGNMENT_HEADING_TOLERANCE_DEGREES = 2.0;
    public static double ALIGNMENT_SETTLE_SECONDS = 0.25;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Route headings are field-facing angles in degrees.
    private final Pose startPose = poseFactory.of(9, 134, 270);
    private final Pose path1EndPose = poseFactory.of(29.59, 28.96, 270);
    private final Pose shootingPose = poseFactory.of(56.91, 12.5, 270);
    private final Pose path3EndPose = poseFactory.of(9, 11, 265);
    private final Pose path4ControlPose = poseFactory.of(39.95, 50.17, 0);
    private final Pose path4EndPose = poseFactory.of(12.87, 100.33, 0);

    private com.pedropathing.follower.Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Feeder feeder;
    private ElapsedTime stateTimer;

    private Path pathToFirstPoint;
    private Path path2ToShooting;
    private Path path3ToEnd;
    private Path path4;
    private enum AutoState {
        TO_FIRST_POINT,
        TO_SHOOTING_POSITION,
        ALIGNING_AT_SHOOTING_POSITION,
        WAITING_TO_FEED,
        FEEDING,
        TO_PATH3_END,
        ALIGNING_AT_PATH3_END,
        TO_PATH4_END,
        ALIGNING_AT_PATH4_END,
        COMPLETE
    }

    private AutoState state;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        feeder = new Feeder(hardwareMap);
        stateTimer = new ElapsedTime();

        pathToFirstPoint = line(startPose, path1EndPose)
                .linear(startPose, path1EndPose);
        path2ToShooting = line(path1EndPose, shootingPose)
                .linear(path1EndPose, shootingPose);
        path3ToEnd = line(shootingPose, path3EndPose)
                .linear(shootingPose, path3EndPose);
        path4 = curve(path3EndPose, path4ControlPose, path4EndPose)
                .linear(path3EndPose, path4EndPose);

        follower.setPose(startPose);
        feeder.stop();

        telemetry.addLine("Pedropath1Red ready");
        telemetry.addData("Start", "(%.2f, %.2f) | %.0f°",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addData("Path 1 end", "(%.2f, %.2f) | %.0f°",
                path1EndPose.x(), path1EndPose.y(), Math.toDegrees(path1EndPose.heading()));
        telemetry.addData("Shooting position", "(%.2f, %.2f) | %.0f°",
                shootingPose.x(), shootingPose.y(), Math.toDegrees(shootingPose.heading()));
        telemetry.addData("Path 3 end", "(%.2f, %.2f) | %.0f°",
                path3EndPose.x(), path3EndPose.y(), Math.toDegrees(path3EndPose.heading()));
        telemetry.addData("Path 4 end", "(%.2f, %.2f) | %.0f°",
                path4EndPose.x(), path4EndPose.y(), Math.toDegrees(path4EndPose.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        intake.run();
        shooter.run(0.5);
        feeder.stop();
        state = AutoState.TO_FIRST_POINT;
        follower.follow(pathToFirstPoint);
    }

    @Override
    public void loop() {
        follower.update();

        switch (state) {
            case TO_FIRST_POINT:
                if (!follower.isBusy()) {
                    state = AutoState.TO_SHOOTING_POSITION;
                    follower.follow(path2ToShooting);
                }
                break;

            case TO_SHOOTING_POSITION:
                if (!follower.isBusy()) {
                    stateTimer.reset();
                    follower.hold(shootingPose);
                    state = AutoState.ALIGNING_AT_SHOOTING_POSITION;
                }
                break;

            case ALIGNING_AT_SHOOTING_POSITION:
                if (isAlignedTo(shootingPose)) {
                    if (stateTimer.seconds() >= ALIGNMENT_SETTLE_SECONDS) {
                        stateTimer.reset();
                        state = AutoState.WAITING_TO_FEED;
                    }
                } else {
                    stateTimer.reset();
                }
                break;

            case WAITING_TO_FEED:
                if (stateTimer.seconds() >= FEEDER_START_DELAY_SECONDS) {
                    feeder.run();
                    stateTimer.reset();
                    state = AutoState.FEEDING;
                }
                break;

            case FEEDING:
                if (stateTimer.seconds() >= FEEDING_TIME_SECONDS) {
                    feeder.stop();
                    shooter.stop();
                    state = AutoState.TO_PATH3_END;
                    follower.follow(path3ToEnd);
                }
                break;

            case TO_PATH3_END:
                if (!follower.isBusy()) {
                    follower.hold(path3EndPose);
                    stateTimer.reset();
                    state = AutoState.ALIGNING_AT_PATH3_END;
                }
                break;

            case ALIGNING_AT_PATH3_END:
                if (isAlignedTo(path3EndPose)) {
                    if (stateTimer.seconds() >= ALIGNMENT_SETTLE_SECONDS) {
                        state = AutoState.TO_PATH4_END;
                        follower.follow(path4);
                    }
                } else {
                    stateTimer.reset();
                }
                break;

            case TO_PATH4_END:
                if (!follower.isBusy()) {
                    follower.hold(path4EndPose);
                    stateTimer.reset();
                    state = AutoState.ALIGNING_AT_PATH4_END;
                }
                break;

            case ALIGNING_AT_PATH4_END:
                if (isAlignedTo(path4EndPose)) {
                    if (stateTimer.seconds() >= ALIGNMENT_SETTLE_SECONDS) {
                        state = AutoState.COMPLETE;
                    }
                } else {
                    stateTimer.reset();
                }
                break;

            case COMPLETE:
                // Keep the intake on through the end of the autonomous route.
                break;
        }

        telemetry.addData("Route state", state);
        telemetry.addData("Follower busy", follower.isBusy());
        telemetry.addData("Pose", "X %.2f | Y %.2f | H %.1f°",
                follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        Pose alignmentTarget = getAlignmentTarget();
        if (alignmentTarget != null) {
            Pose currentPose = follower.pose();
            telemetry.addData("Alignment target", "X %.2f | Y %.2f | H %.1f°",
                    alignmentTarget.x(), alignmentTarget.y(), Math.toDegrees(alignmentTarget.heading()));
            telemetry.addData("Alignment error", "X %.2f | Y %.2f | H %.1f° | Settled %s",
                    alignmentTarget.x() - currentPose.x(),
                    alignmentTarget.y() - currentPose.y(),
                    Math.toDegrees(normalizeRadians(alignmentTarget.heading() - currentPose.heading())),
                    isAlignedTo(alignmentTarget));
        }
        if (state == AutoState.WAITING_TO_FEED) {
            telemetry.addData("Feeder starts in", "%.1f s",
                    Math.max(0.0, FEEDER_START_DELAY_SECONDS - stateTimer.seconds()));
        } else if (state == AutoState.FEEDING) {
            telemetry.addData("Feeding", "%.1f / %.1f s",
                    stateTimer.seconds(), FEEDING_TIME_SECONDS);
        }
        telemetry.update();
    }

    private void stopMechanisms() {
        intake.stop();
        shooter.stop();
        feeder.stop();
        if (follower != null) {
            follower.stop();
        }
    }

    private Pose getAlignmentTarget() {
        switch (state) {
            case ALIGNING_AT_SHOOTING_POSITION:
                return shootingPose;
            case ALIGNING_AT_PATH3_END:
                return path3EndPose;
            case ALIGNING_AT_PATH4_END:
                return path4EndPose;
            default:
                return null;
        }
    }

    private boolean isAlignedTo(Pose targetPose) {
        Pose currentPose = follower.pose();
        double positionError = Math.hypot(
                targetPose.x() - currentPose.x(),
                targetPose.y() - currentPose.y());
        double headingErrorDegrees = Math.toDegrees(
                Math.abs(normalizeRadians(targetPose.heading() - currentPose.heading())));
        return positionError <= ALIGNMENT_POSITION_TOLERANCE_INCHES
                && headingErrorDegrees <= ALIGNMENT_HEADING_TOLERANCE_DEGREES;
    }

    private double normalizeRadians(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    @Override
    public void stop() {
        stopMechanisms();
    }
}
