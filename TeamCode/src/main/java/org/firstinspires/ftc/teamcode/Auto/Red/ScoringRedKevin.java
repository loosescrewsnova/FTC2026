package org.firstinspires.ftc.teamcode.Auto.Red;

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

@Autonomous(name = "Scoring Red (Kevin)", group = "Reds")
public class ScoringRedKevin extends OpMode {

    private static final double FEEDING_TIME_SECONDS = 9.0;
    private static final double PATH_3_WAIT_SECONDS = 3.0;
    private static final double SHOOTER_SPEED_FRACTION = 0.5;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(9, 134, 270);
    private final Pose path1EndPose = poseFactory.of(29.59, 28.96, 270);
    private final Pose shootingPose = poseFactory.of(56.91, 12.5, 270);
    private final Pose path3EndPose = poseFactory.of(9, 11, 265);
    private final Pose path4ControlPose = poseFactory.of(39.95, 50.17, 0);
    private final Pose path4EndPose = poseFactory.of(12.87, 96.33, 0);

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
        PATH_2,
        FEEDING_AT_PATH_2,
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

        path1 = line(startPose, path1EndPose)
                .linear(startPose, path1EndPose);
        path2 = line(path1EndPose, shootingPose)
                .constant(shootingPose);
        path3 = line(shootingPose, path3EndPose)
                .constant(path3EndPose);
        path4 = curve(path3EndPose, path4ControlPose, path4EndPose)
                .constant(path3EndPose);

        follower.setPose(startPose);
        feeder.stop();

        telemetry.addLine("Four Path Red ready");
        telemetry.addData("Start", "(%.2f, %.2f) | %.0f°",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addData("Path 1 end", "(%.2f, %.2f)", path1EndPose.x(), path1EndPose.y());
        telemetry.addData("Path 2 end", "(%.2f, %.2f)", shootingPose.x(), shootingPose.y());
        telemetry.addData("Path 3 end", "(%.2f, %.2f)", path3EndPose.x(), path3EndPose.y());
        telemetry.addData("Path 4 end", "(%.2f, %.2f)", path4EndPose.x(), path4EndPose.y());
        telemetry.update();
    }

    @Override
    public void start() {
        intake.run();
        shooter.run(SHOOTER_SPEED_FRACTION);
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
                    state = AutoState.PATH_2;
                    follower.follow(path2);
                }
                break;

            case PATH_2:
                if (!follower.isBusy()) {
                    follower.stop();
                    feeder.run();
                    stateTimer.reset();
                    state = AutoState.FEEDING_AT_PATH_2;
                }
                break;

            case FEEDING_AT_PATH_2:
                if (stateTimer.seconds() >= FEEDING_TIME_SECONDS) {
                    feeder.stop();
                    shooter.stop();
                    state = AutoState.PATH_3;
                    follower.follow(path3);
                }
                break;

            case PATH_3:
                if (!follower.isBusy()) {
                    follower.stop();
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
        telemetry.addData("Pose", "X %.2f | Y %.2f | H %.1f°",
                follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        if (state == AutoState.FEEDING_AT_PATH_2) {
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
}
