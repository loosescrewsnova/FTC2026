package org.firstinspires.ftc.teamcode.Auto.Red;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Red Dead Parking", group = "Reds")
public class RedDeadParking extends OpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPose = poseFactory.of(10.8, 104.1, 109);
    private final Pose parkingPose = poseFactory.of(21.17, 79.81, 109);

    private Follower follower;
    private Path pathToParking;
    private Path pathBackToStart;

    private enum AutoState {
        DRIVING_TO_PARKING,
        RETURNING_TO_START,
        COMPLETE
    }

    private AutoState state;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        pathToParking = line(startPose, parkingPose)
                .linear(startPose, parkingPose);
        pathBackToStart = line(parkingPose, startPose)
                .linear(parkingPose, startPose);

        follower.setPose(startPose);

        telemetry.addLine("Red Parking ready");
        telemetry.addData("Start", "(%.2f, %.2f) | %.0f°",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addData("Parking pose", "(%.2f, %.2f) | %.0f°",
                parkingPose.x(), parkingPose.y(), Math.toDegrees(parkingPose.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        state = AutoState.DRIVING_TO_PARKING;
        follower.follow(pathToParking);
    }

    @Override
    public void loop() {
        follower.update();

        switch (state) {
            case DRIVING_TO_PARKING:
                if (!follower.isBusy()) {
                    state = AutoState.RETURNING_TO_START;
                    follower.follow(pathBackToStart);
                }
                break;

            case RETURNING_TO_START:
                if (!follower.isBusy()) {
                    follower.stop();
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
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
        }
    }
}
