/** package org.firstinspires.ftc.teamcode.Auto.Blue;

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

@Autonomous(name = "Scoring Blue (Vihaan)", group = "Blues")
public class ScoringBlueVihaan extends OpMode {

    private static final double STATIONARY_WAIT_SECONDS = 7.5;
    private static final double GARDEN_WAIT_SECONDS = 4.0;
    // Tune these against the measured pose shown in telemetry at point 2.
    public static double POINT_2_POSITION_TOLERANCE_INCHES = 0.75;
    public static double POINT_2_HEADING_TOLERANCE_DEGREES = 2.0;
    public static double POINT_2_ALIGNMENT_SETTLE_SECONDS = 0.25;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Coordinates and headings supplied for this route (heading values are degrees).
    private final Pose startPose = poseFactory.of(82.5, 132.7, 90);
    private final Pose firstControlPose = poseFactory.of(107.57, 83.07, 90);
    private final Pose firstPointPose = poseFactory.of(102.6, 128.2, 106);
    private final Pose secondPointPose = poseFactory.of(82.2, 130.3, 90);
    private final Pose gardenPose = poseFactory.of(129, 132, 78);
    private final Pose gardenOffsetPose = poseFactory.of(133, 132, 80);
    private final Pose parkingCurveControlPose = poseFactory.of(106.0, 82.0, 0);
    private final Pose parkingPose = poseFactory.of(128.3, 32.5, 0);

    // The package also has a teamcode class named Follower, so explicitly use Pedro's.
    private com.pedropathing.follower.Follower follower;

    private Intake intake;
    private Shooter shooter;
    private Feeder feeder;
    private ElapsedTime stateTimer;

    private Path path1;
    private Path path1b;
    private Path path2;
    private Path pathToGarden;
    private Path pathGardenOffset;
    private Path pathToParking;

    private enum AutoState {
        TO_FIRST_CONTROL_POINT,
        TO_POINT_1,
        TO_POINT_2,
        ALIGNING_AT_POINT_2,
        STATIONARY_AT_POINT_2,
        TO_GARDEN,
        TO_GARDEN_OFFSET,
        WAITING_AT_GARDEN,
        TO_PARKING,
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

        // Pass through the supplied control waypoint with its 90-degree heading.
        path1 = line(startPose, firstControlPose)
                .linear(startPose, firstControlPose);
        path1b = line(firstControlPose, firstPointPose)
                .linear(firstControlPose, firstPointPose);
        path2 = line(firstPointPose, secondPointPose)
                .linear(firstPointPose, secondPointPose);
        pathToGarden = line(secondPointPose, gardenPose)
                .linear(secondPointPose, gardenPose);
        pathGardenOffset = line(gardenPose, gardenOffsetPose)
                .linear(gardenPose, gardenOffsetPose);
        pathToParking = curve(gardenOffsetPose, parkingCurveControlPose, parkingPose)
                .linear(gardenOffsetPose, parkingPose);

        follower.setPose(startPose);
        feeder.stop();

        telemetry.addLine("Pedropath1 ready");
        telemetry.addData("Start", "(%.2f, %.2f) | %.0f°",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addData("Control point", "(%.2f, %.2f) | %.0f°",
                firstControlPose.x(), firstControlPose.y(), Math.toDegrees(firstControlPose.heading()));
        telemetry.addData("Point 1", "(%.2f, %.2f) | %.0f°",
                firstPointPose.x(), firstPointPose.y(), Math.toDegrees(firstPointPose.heading()));
        telemetry.addData("Point 2", "(%.2f, %.2f) | %.0f°",
                secondPointPose.x(), secondPointPose.y(), Math.toDegrees(secondPointPose.heading()));
        telemetry.addData("Garden", "(%.2f, %.2f) | %.0f°",
                gardenPose.x(), gardenPose.y(), Math.toDegrees(gardenPose.heading()));
        telemetry.addData("Parking", "(%.2f, %.2f) | %.0f°",
                parkingPose.x(), parkingPose.y(), Math.toDegrees(parkingPose.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        intake.run();
        shooter.run(0.5);
        feeder.stop();
        state = AutoState.TO_FIRST_CONTROL_POINT;
        follower.follow(path1);
    }

    @Override
    public void loop() {
        follower.update();

        switch (state) {
            case TO_FIRST_CONTROL_POINT:
                if (!follower.isBusy()) {
                    state = AutoState.TO_POINT_1;
                    follower.follow(path1b);
                }
                break;

            case TO_POINT_1:
                if (!follower.isBusy()) {
                    state = AutoState.TO_POINT_2;
                    follower.follow(path2);
                }
                break;

            case TO_POINT_2:
                if (!follower.isBusy()) {
                    // Pedro's hold controller uses the deadwheel and IMU pose to
                    // make final corrections and keep the robot on the exact target.
                    follower.hold(secondPointPose);
                    stateTimer.reset();
                    state = AutoState.ALIGNING_AT_POINT_2;
                }
                break;

            case ALIGNING_AT_POINT_2:
                if (isAtPoint2WithinTolerance()) {
                    if (stateTimer.seconds() >= POINT_2_ALIGNMENT_SETTLE_SECONDS) {
                        feeder.run();
                        stateTimer.reset();
                        state = AutoState.STATIONARY_AT_POINT_2;
                    }
                } else {
                    stateTimer.reset();
                }
                break;

            case STATIONARY_AT_POINT_2:
                if (stateTimer.seconds() >= STATIONARY_WAIT_SECONDS) {
                    shooter.stop();
                    feeder.stop();
                    state = AutoState.TO_GARDEN;
                    follower.follow(pathToGarden);
                }
                break;

            case TO_GARDEN:
                if (!follower.isBusy()) {
                    follower.stop();
                    state = AutoState.TO_GARDEN_OFFSET;
                    follower.follow(pathGardenOffset);
                }
                break;

            case TO_GARDEN_OFFSET:
                if (!follower.isBusy()) {
                    follower.stop();
                    stateTimer.reset();
                    state = AutoState.WAITING_AT_GARDEN;
                }
                break;

            case WAITING_AT_GARDEN:
                if (stateTimer.seconds() >= GARDEN_WAIT_SECONDS) {
                    state = AutoState.TO_PARKING;
                    follower.follow(pathToParking);
                }
                break;

            case TO_PARKING:
                if (!follower.isBusy()) {
                    follower.stop();
                    state = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                // Intake and shooter remain on until STOP; stop() shuts everything down.
                break;
        }

        telemetry.addData("Route state", state);
        telemetry.addData("Follower busy", follower.isBusy());
        telemetry.addData("Pose", "X %.2f | Y %.2f | H %.1f°",
                follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        if (state == AutoState.ALIGNING_AT_POINT_2 || state == AutoState.STATIONARY_AT_POINT_2) {
            Pose currentPose = follower.pose();
            telemetry.addData("Point 2 error", "X %.2f | Y %.2f | H %.1f°",
                    secondPointPose.x() - currentPose.x(),
                    secondPointPose.y() - currentPose.y(),
                    Math.toDegrees(normalizeRadians(secondPointPose.heading() - currentPose.heading())));
        }
        if (state == AutoState.ALIGNING_AT_POINT_2) {
            telemetry.addData("Alignment settled", isAtPoint2WithinTolerance());
        }
        if (state == AutoState.STATIONARY_AT_POINT_2) {
            telemetry.addData("Point 2 stationary; feeder on", "%.1f / %.1f s",
                    stateTimer.seconds(), STATIONARY_WAIT_SECONDS);
        }
        if (state == AutoState.WAITING_AT_GARDEN) {
            telemetry.addData("Garden wait", "%.1f / %.1f s",
                    stateTimer.seconds(), GARDEN_WAIT_SECONDS);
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

    private boolean isAtPoint2WithinTolerance() {
        Pose currentPose = follower.pose();
        double positionError = Math.hypot(
                secondPointPose.x() - currentPose.x(),
                secondPointPose.y() - currentPose.y());
        double headingErrorDegrees = Math.toDegrees(
                Math.abs(normalizeRadians(secondPointPose.heading() - currentPose.heading())));
        return positionError <= POINT_2_POSITION_TOLERANCE_INCHES
                && headingErrorDegrees <= POINT_2_HEADING_TOLERANCE_DEGREES;
    }

    private double normalizeRadians(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    @Override
    public void stop() {
        stopMechanisms();
    }
}**/