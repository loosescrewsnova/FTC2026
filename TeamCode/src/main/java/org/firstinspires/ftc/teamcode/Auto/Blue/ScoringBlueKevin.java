/**package org.firstinspires.ftc.teamcode.Auto.Blue;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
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

@Autonomous(name = "Scoring Blue (Kevin)", group = "Blues")
public class ScoringBlueKevin extends OpMode {

    private static final double FEEDING_TIME_SECONDS = 9.0;
    private static final double PATH_3_WAIT_SECONDS = 3.0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Coordinates and headings are taken from the route screenshots and start instructions.
    private final Pose startPose = poseFactory.of(82.5, 132.7, 90);
    private final Pose shootingPose = poseFactory.of(82.2, 130.3, 90);
    private final Pose path1ControlPose = poseFactory.of(127.26, 100.05, 90);
    private final Pose path2EndPose = poseFactory.of(133, 128, 90);
    private final Pose path3EndPose = poseFactory.of(130, 131, 80);
    private final Pose path4ControlPose = poseFactory.of(99.17, 76.91, 80);
    private final Pose path4EndPose = poseFactory.of(127.64, 48.56, 80);

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Feeder feeder;
    private ElapsedTime stateTimer;

    private Path path1;
    private Path path2;
    private Path path3;
    private Path path4;

    private enum AutoState {
        PATH_1,
        FEEDING_AT_SHOOTING_POSE,
        PATH_2,
        PATH_3,
        WAITING_AT_PATH_3,
        PATH_4,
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

        path1 = curve(startPose, path1ControlPose, shootingPose)
                .constant(shootingPose);
        path2 = line(shootingPose, path2EndPose)
                .constant(path2EndPose);
        path3 = line(path2EndPose, path3EndPose)
                .linear(path2EndPose, path3EndPose);
        path4 = curve(path3EndPose, path4ControlPose, path4EndPose)
                .constant(path3EndPose);

        follower.setPose(startPose);
        feeder.stop();

        telemetry.addLine("Four Path Blue ready");
        telemetry.addData("Start", "(%.2f, %.2f) | %.0f째",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addData("Shooting pose", "(%.2f, %.2f) | %.0f째",
                shootingPose.x(), shootingPose.y(), Math.toDegrees(shootingPose.heading()));
        telemetry.addData("Path 2 end", "(%.2f, %.2f)", path2EndPose.x(), path2EndPose.y());
        telemetry.addData("Path 3 end", "(%.2f, %.2f) | %.0f째",
                path3EndPose.x(), path3EndPose.y(), Math.toDegrees(path3EndPose.heading()));
        telemetry.addData("Path 4 end", "(%.2f, %.2f)", path4EndPose.x(), path4EndPose.y());
        telemetry.update();
    }

    @Override
    public void start() {
        intake.run();
        // Shooter.run() uses the subsystem's RUN_USING_ENCODER velocity target.
        shooter.run();
        feeder.stop();

        state = AutoState.PATH_1;
        follower.follow(path1);
    }

    @Override
    public void loop() {
        follower.update();

        switch (state) {
            case PATH_1:
                if (!follower.isBusy()) {
                    follower.hold(shootingPose);
                    feeder.run();
                    stateTimer.reset();
                    state = AutoState.FEEDING_AT_SHOOTING_POSE;
                }
                break;

            case FEEDING_AT_SHOOTING_POSE:
                if (stateTimer.seconds() >= FEEDING_TIME_SECONDS) {
                    feeder.stop();
                    shooter.stop();
                    state = AutoState.PATH_2;
                    follower.follow(path2);
                }
                break;

            case PATH_2:
                if (!follower.isBusy()) {
                    state = AutoState.PATH_3;
                    follower.follow(path3);
                }
                break;

            case PATH_3:
                if (!follower.isBusy()) {
                    follower.hold(path3EndPose);
                    stateTimer.reset();
                    state = AutoState.WAITING_AT_PATH_3;
                }
                break;

            case WAITING_AT_PATH_3:
                if (stateTimer.seconds() >= PATH_3_WAIT_SECONDS) {
                    state = AutoState.PATH_4;
                    follower.follow(path4);
                }
                break;

            case PATH_4:
                if (!follower.isBusy()) {
                    follower.stop();
                    intake.stop();
                    state = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                break;
        }

        telemetry.addData("Route state", state);
        telemetry.addData("Follower busy", follower.isBusy());
        telemetry.addData("Pose", "X %.2f | Y %.2f | H %.1f째",
                follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        if (state == AutoState.FEEDING_AT_SHOOTING_POSE) {
            telemetry.addData("Feeding", "%.1f / %.1f s",
                    stateTimer.seconds(), FEEDING_TIME_SECONDS);
        } else if (state == AutoState.WAITING_AT_PATH_3) {
            telemetry.addData("Path 3 wait", "%.1f / %.1f s",
                    stateTimer.seconds(), PATH_3_WAIT_SECONDS);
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

    @Override
    public void stop() {
        stopMechanisms();
    }
} **/