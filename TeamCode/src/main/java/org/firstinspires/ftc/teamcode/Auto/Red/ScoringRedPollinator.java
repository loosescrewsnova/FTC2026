package org.firstinspires.ftc.teamcode.Auto.Red;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.NoOdometryMecanum;
import org.firstinspires.ftc.teamcode.Subsystems.PollenPusher;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.pollenpusherbutton;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

/**
 * Shoots the 4 pre-loads into the red HIVE, drives to the Red Alliance FLOWER, uses the
 * pollen pusher to pull POLLEN out of the FLOWER's bottom retrieval opening, intakes them,
 * comes back to shoot them, then parks.
 *
 * FAST VERSION: the robot starts lined up with the shooting spot (one short straight move),
 * and every other drive is one smooth Bezier curve, so the robot never stops between
 * waypoints. The robot turns while it drives (heading finishes partway along the curve),
 * and it moves on as soon as it reaches the end of a curve (atParametricEnd) instead of
 * waiting to fully settle. It only settles where it matters: the shooting spot, the FLOWER
 * and the park spot.
 *
 * FLOWER location (Pedro Pathing Visualizer, biobuzz field, inches):
 *   Red Alliance FLOWER is on the red (left) wall, x = 0 to 3.8, y = 43.65 to 50.35,
 *   so its center is about (0, 47) and its retrieval opening faces +x (into the field).
 *   Manual 9.7 / G418: POLLEN may only be removed through the bottom retrieval opening
 *   (about 3.55 in tall), never pulled through the side or shaken out. Each FLOWER
 *   starts with 4 POLLEN (10.3.1).
 *
 * Every curve below was checked against the HIVE and all four FLOWERS with an 18 x 18 in
 * robot. If you move a control point, re-check it in the Pedro Pathing Visualizer.
 *
 * Pollinate sequence:
 *   drive intake-first up to the FLOWER -> extend the pollen pusher (it sits over the
 *   intake and reaches a little past it) -> run the SAME sweep as the TeleOp L2 button
 *   (pollenpusherbutton: turn 45 deg one way, then 90 deg the other way) -> retract pusher
 *   -> back off a few inches (turning back to straight) and drive in again with the intake
 *   running to grab any POLLEN that rolled away.
 *   The sweep is NOT part of any path: pollenpusherbutton turns the robot itself.
 *
 * TUNE ON THE REAL FIELD: flowerPose x, and the sweep angles in pollenpusherbutton
 * (see the corner warning below).
 */
@Autonomous(name = "Scoring Red Pollinator", group = "Reds")
public class ScoringRedPollinator extends OpMode {

    // ---------------- timing ----------------
    private static final double FEEDER_START_DELAY_SECONDS = 1.0;
    private static final double FIRST_FEEDING_TIME_SECONDS = 7.5;   // same as ScoringRedVihaan
    private static final double SECOND_FEEDING_TIME_SECONDS = 4.0;  // only flower POLLEN left
    private static final double PUSHER_EXTEND_SECONDS = 0.4;        // servo travel time
    private static final double PUSHER_RETRACT_SECONDS = 0.3;
    // pollenpusherbutton gives up on each turn after 2 s on its own; this is a backup for the whole sweep.
    private static final double SWEEP_TIMEOUT_SECONDS = 4.5;
    private static final double INTAKE_DWELL_SECONDS = 0.75;        // sit on the POLLEN so the intake grabs them
    private static final double MOVE_TIMEOUT_SECONDS = 1.5;         // safety for short hold() moves near the wall
    // If the clock is past this when we finish collecting, skip the second shot and just park.
    private static final double LATEST_SECOND_SHOT_START_SECONDS = 22.0;

    // ---------------- alignment (same values as ScoringRedVihaan) ----------------
    public static double ALIGNMENT_POSITION_TOLERANCE_INCHES = 0.75;
    public static double ALIGNMENT_HEADING_TOLERANCE_DEGREES = 2.0;
    public static double ALIGNMENT_SETTLE_SECONDS = 0.25;
    // Looser window for the sweep turns, wall moves and parking, where we don't need to be exact.
    public static double LOOSE_POSITION_TOLERANCE_INCHES = 1.5;
    public static double LOOSE_HEADING_TOLERANCE_DEGREES = 5.0;

    // ---------------- pollinator setup ----------------
    // Our pusher is on the FRONT: it extends out over the full width of the intake,
    // so the robot drives in intake-first.
    // The sweep itself (45 deg, then 90 deg) comes from pollenpusherbutton, the same code the
    // TeleOp L2 button runs. Its angles are FIRST_SWEEP_DEGREES / SECOND_SWEEP_DEGREES there.
    // CORNER WARNING: an 18 x 18 in robot's corners are ~12.7 in from its center. Turning
    // 45 deg at flowerPose (13.5 in off the wall) swings a front corner to about 0.8 in
    // from the wall, which is inside the FLOWER (it sticks out 3.8 in). Hitting the FLOWER
    // to knock POLLEN loose is a G418 violation. Watch the first test closely: if a corner
    // touches the FLOWER, lower the angles in pollenpusherbutton (about 20 deg clears it)
    // or move flowerPose farther from the wall. Changing them there changes TeleOp too.

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Field-facing headings in degrees: 0 = toward the blue wall (+x), 180 = toward the red wall.
    // The intake (front) faces the red wall FLOWER.
    private static final double FLOWER_HEADING = 180;

    // ---------------- key poses ----------------
    // Start directly in front of the red HIVE, lined up with the shooting spot: same x and
    // same heading as shootingPose, flush against the audience wall (y = 9, half of 18 in).
    // The robot only drives straight 3.5 in to the shooting spot - no turning, no curve.
    private final Pose startPose = poseFactory.of(56.91, 9, 270);
    private final Pose shootingPose = poseFactory.of(56.91, 12.5, 270);      // same as ScoringRedVihaan

    // Red Alliance FLOWER center is about (0, 47); its body sticks out 3.8 in from the wall.
    // Robot center sits 9 in (half of 18 in) + 3.8 in + ~0.7 in gap = 13.5 in off the wall,
    // so the front of the intake is just short of the FLOWER and the extended pusher
    // reaches into the retrieval opening. Tune this x so the pusher reaches in without
    // the robot touching the FLOWER.
    private static final double FLOWER_Y = 47.0;
    private final Pose flowerPose = poseFactory.of(13.5, FLOWER_Y, FLOWER_HEADING);
    // The curve ends a few inches short; hold() creeps the rest of the way so we don't slam it.
    private final Pose flowerPrePose = poseFactory.of(17.0, FLOWER_Y, FLOWER_HEADING);
    // Back off, then drive back in over the POLLEN that came out.
    private final Pose collectStartPose = poseFactory.of(19.0, FLOWER_Y, FLOWER_HEADING);
    private final Pose collectPose = poseFactory.of(13.0, FLOWER_Y, FLOWER_HEADING);

    private final Pose parkPose = poseFactory.of(12.87, 96.33, 0);           // same as ScoringRedVihaan

    // ---------------- curve control points (inches) ----------------
    // Shooting -> FLOWER: control point straight out from the FLOWER, so the robot
    // arrives moving straight at it (not sideways).
    private final Pose shootToFlowerControl = poseFactory.of(32, FLOWER_Y, 0);
    // FLOWER -> shooting: backs straight out from the FLOWER first, then curves to the shooting spot.
    private final Pose flowerToShootControl = poseFactory.of(32, FLOWER_Y, 0);
    // Shooting -> park. The old ScoringRedVihaan control (39.95, 50.17) runs into the red
    // HIVE when the curve starts from the shooting spot, so this one stays left of it.
    private final Pose shootToParkControl = poseFactory.of(22, 40, 0);
    // FLOWER -> park (only used when we're out of time for the second shot). Two controls so
    // the robot swings out from the wall before it turns, keeping its corners off the FLOWER.
    private final Pose flowerToParkControl1 = poseFactory.of(30, 52, 0);
    private final Pose flowerToParkControl2 = poseFactory.of(22, 90, 0);

    private com.pedropathing.follower.Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Feeder feeder;
    private PollenPusher pollenPusher;
    // Used only for the pollen-pusher sweep. Same motors and directions as Pedro's drivetrain.
    private NoOdometryMecanum sweepDrive;
    private pollenpusherbutton pusherSweep;
    private ElapsedTime stateTimer;
    private ElapsedTime autoTimer;

    private Path pathStartToShooting;
    private Path pathShootingToFlower;
    private Path pathFlowerToShooting;
    private Path pathShootingToPark;
    private Path pathFlowerToPark;

    private Pose holdTarget;   // whatever hold() is currently aiming at, for telemetry
    private boolean secondShotDone = false;

    private enum AutoState {
        TO_SHOOTING_POSITION,
        ALIGNING_AT_SHOOTING_POSITION,
        WAITING_TO_FEED,
        FEEDING,
        TO_FLOWER,
        DRIVING_INTO_FLOWER,
        EXTENDING_PUSHER,
        SWEEPING,
        RETRACTING_PUSHER,
        BACKING_OFF_TO_COLLECT,
        COLLECTING,
        INTAKE_DWELL,
        RETURN_TO_SHOOTING,
        TO_PARK,
        ALIGNING_AT_PARK,
        COMPLETE
    }

    private AutoState state;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        feeder = new Feeder(hardwareMap);
        pollenPusher = new PollenPusher(hardwareMap);
        sweepDrive = new NoOdometryMecanum(hardwareMap);
        pusherSweep = new pollenpusherbutton(sweepDrive);
        stateTimer = new ElapsedTime();
        autoTimer = new ElapsedTime();

        // linear(start, end, endT): the turn finishes at endT (0-1) of the way along the
        // curve, so the robot is already facing the right way before it gets there.
        // Straight line, heading never changes.
        pathStartToShooting = line(startPose, shootingPose)
                .constant(shootingPose);
        pathShootingToFlower = curve(shootingPose, shootToFlowerControl, flowerPrePose)
                .linear(shootingPose, flowerPrePose, 0.6);
        pathFlowerToShooting = curve(collectPose, flowerToShootControl, shootingPose)
                .linear(collectPose, shootingPose, 0.7);
        pathShootingToPark = curve(shootingPose, shootToParkControl, parkPose)
                .linear(shootingPose, parkPose, 0.8);
        pathFlowerToPark = curve(collectPose, flowerToParkControl1, flowerToParkControl2, parkPose)
                .linear(collectPose, parkPose, 0.6);

        follower.setPose(startPose);
        feeder.stop();
        pollenPusher.retract();

        telemetry.addLine("Red Scoring Pollinator (fast curves) ready");
        telemetry.addData("Shooting position", "(%.2f, %.2f) | %.0f°",
                shootingPose.x(), shootingPose.y(), Math.toDegrees(shootingPose.heading()));
        telemetry.addData("Flower pose", "(%.2f, %.2f) | %.0f°",
                flowerPose.x(), flowerPose.y(), Math.toDegrees(flowerPose.heading()));
        telemetry.addData("Park", "(%.2f, %.2f) | %.0f°",
                parkPose.x(), parkPose.y(), Math.toDegrees(parkPose.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        intake.run();
        shooter.run(0.5);
        feeder.stop();
        pollenPusher.retract();
        state = AutoState.TO_SHOOTING_POSITION;
        follower.follow(pathStartToShooting);
    }

    @Override
    public void loop() {
        if (state == AutoState.SWEEPING) {
            // pollenpusherbutton owns the wheels during the sweep. Only update the odometry
            // here: follower.update() would zero the motors (Pedro is stopped) and fight it.
            follower.localizer.update();
        } else {
            follower.update();
        }

        switch (state) {
            // ---------- shoot the pre-loads ----------
            case TO_SHOOTING_POSITION:
                if (follower.atParametricEnd()) {
                    startHold(shootingPose, AutoState.ALIGNING_AT_SHOOTING_POSITION);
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

            case FEEDING: {
                double feedTime = secondShotDone ? SECOND_FEEDING_TIME_SECONDS : FIRST_FEEDING_TIME_SECONDS;
                if (stateTimer.seconds() >= feedTime) {
                    feeder.stop();
                    shooter.stop();
                    if (!secondShotDone) {
                        secondShotDone = true;
                        state = AutoState.TO_FLOWER;
                        follower.follow(pathShootingToFlower);
                    } else {
                        state = AutoState.TO_PARK;
                        follower.follow(pathShootingToPark);
                    }
                }
                break;
            }

            // ---------- pollinate the Red Alliance FLOWER ----------
            case TO_FLOWER:
                if (follower.atParametricEnd()) {
                    // Creep the last few inches in with hold() so we don't slam the FLOWER (G418).
                    startHold(flowerPose, AutoState.DRIVING_INTO_FLOWER);
                }
                break;

            case DRIVING_INTO_FLOWER:
                if (isWithin(flowerPose, ALIGNMENT_POSITION_TOLERANCE_INCHES, ALIGNMENT_HEADING_TOLERANCE_DEGREES)
                        || stateTimer.seconds() >= MOVE_TIMEOUT_SECONDS) {
                    pollenPusher.push();
                    stateTimer.reset();
                    state = AutoState.EXTENDING_PUSHER;
                }
                break;

            case EXTENDING_PUSHER:
                if (stateTimer.seconds() >= PUSHER_EXTEND_SECONDS) {
                    // Hand the wheels to pollenpusherbutton for the sweep.
                    follower.stop();
                    holdTarget = null;
                    stateTimer.reset();
                    state = AutoState.SWEEPING;
                    // Same as pressing L2: starts the 45 / 90 deg sweep.
                    pusherSweep.update(1.0, follower.pose().heading());
                }
                break;

            case SWEEPING:
                // Keep "holding L2" (1.0) so the sweep keeps going; it stops itself when done.
                pusherSweep.update(1.0, follower.pose().heading());
                if (!pusherSweep.isBusy() || stateTimer.seconds() >= SWEEP_TIMEOUT_SECONDS) {
                    pusherSweep.cancel();   // makes sure the wheels are stopped
                    pollenPusher.retract();
                    stateTimer.reset();
                    state = AutoState.RETRACTING_PUSHER;
                }
                break;

            case RETRACTING_PUSHER:
                if (stateTimer.seconds() >= PUSHER_RETRACT_SECONDS) {
                    // Back off from the FLOWER (this also turns the robot back to straight
                    // after the sweep), then drive back in with the intake running.
                    startHold(collectStartPose, AutoState.BACKING_OFF_TO_COLLECT);
                }
                break;

            case BACKING_OFF_TO_COLLECT:
                if (isWithin(collectStartPose, LOOSE_POSITION_TOLERANCE_INCHES, LOOSE_HEADING_TOLERANCE_DEGREES)
                        || stateTimer.seconds() >= MOVE_TIMEOUT_SECONDS) {
                    startHold(collectPose, AutoState.COLLECTING);
                }
                break;

            case COLLECTING:
                if (isWithin(collectPose, LOOSE_POSITION_TOLERANCE_INCHES, LOOSE_HEADING_TOLERANCE_DEGREES)
                        || stateTimer.seconds() >= MOVE_TIMEOUT_SECONDS) {
                    stateTimer.reset();
                    state = AutoState.INTAKE_DWELL;
                }
                break;

            case INTAKE_DWELL:
                if (stateTimer.seconds() >= INTAKE_DWELL_SECONDS) {
                    if (autoTimer.seconds() <= LATEST_SECOND_SHOT_START_SECONDS) {
                        shooter.run(0.5);   // spin up on the way back
                        state = AutoState.RETURN_TO_SHOOTING;
                        follower.follow(pathFlowerToShooting);
                    } else {
                        // Not enough time to shoot again; park so we still get park points.
                        state = AutoState.TO_PARK;
                        follower.follow(pathFlowerToPark);
                    }
                }
                break;

            // ---------- second shot with the FLOWER POLLEN ----------
            case RETURN_TO_SHOOTING:
                if (follower.atParametricEnd()) {
                    startHold(shootingPose, AutoState.ALIGNING_AT_SHOOTING_POSITION);
                }
                break;

            // ---------- park (same spot as ScoringRedVihaan) ----------
            case TO_PARK:
                if (follower.atParametricEnd()) {
                    startHold(parkPose, AutoState.ALIGNING_AT_PARK);
                }
                break;

            case ALIGNING_AT_PARK:
                // Parking only needs to be inside the zone, so the loose window is enough.
                if (isWithin(parkPose, LOOSE_POSITION_TOLERANCE_INCHES, LOOSE_HEADING_TOLERANCE_DEGREES)) {
                    if (stateTimer.seconds() >= ALIGNMENT_SETTLE_SECONDS) {
                        state = AutoState.COMPLETE;
                    }
                } else {
                    stateTimer.reset();
                }
                break;

            case COMPLETE:
                // Keep the intake on through the end of auto, like ScoringRedVihaan.
                break;
        }

        telemetry.addData("Route state", state);
        telemetry.addData("Auto time", "%.1f s", autoTimer.seconds());
        telemetry.addData("Follower busy", follower.isBusy());
        telemetry.addData("Pusher", pollenPusher.isPushing() ? "PUSHED" : "REST");
        telemetry.addData("Sweep", pusherSweep.getStateName());
        Pose currentPose = follower.pose();
        telemetry.addData("Pose", "X %.2f | Y %.2f | H %.1f°",
                currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
        if (holdTarget != null) {
            telemetry.addData("Hold target", "X %.2f | Y %.2f | H %.1f°",
                    holdTarget.x(), holdTarget.y(), Math.toDegrees(holdTarget.heading()));
            telemetry.addData("Hold error", "X %.2f | Y %.2f | H %.1f°",
                    holdTarget.x() - currentPose.x(),
                    holdTarget.y() - currentPose.y(),
                    Math.toDegrees(normalizeRadians(holdTarget.heading() - currentPose.heading())));
        }
        if (state == AutoState.WAITING_TO_FEED) {
            telemetry.addData("Feeder starts in", "%.1f s",
                    Math.max(0.0, FEEDER_START_DELAY_SECONDS - stateTimer.seconds()));
        } else if (state == AutoState.FEEDING) {
            telemetry.addData("Feeding", "%.1f s", stateTimer.seconds());
        }
        telemetry.update();
    }

    /** Hold a pose with the follower and move to the given state with a fresh timer. */
    private void startHold(Pose target, AutoState nextState) {
        follower.hold(target);
        holdTarget = target;
        stateTimer.reset();
        state = nextState;
    }

    private void stopMechanisms() {
        intake.stop();
        shooter.stop();
        feeder.stop();
        pollenPusher.stop();
        if (pusherSweep != null) {
            pusherSweep.cancel();
        }
        if (follower != null) {
            follower.stop();
        }
    }

    private boolean isAlignedTo(Pose targetPose) {
        return isWithin(targetPose, ALIGNMENT_POSITION_TOLERANCE_INCHES, ALIGNMENT_HEADING_TOLERANCE_DEGREES);
    }

    private boolean isWithin(Pose targetPose, double positionToleranceInches, double headingToleranceDegrees) {
        Pose currentPose = follower.pose();
        double positionError = Math.hypot(
                targetPose.x() - currentPose.x(),
                targetPose.y() - currentPose.y());
        double headingErrorDegrees = Math.toDegrees(
                Math.abs(normalizeRadians(targetPose.heading() - currentPose.heading())));
        return positionError <= positionToleranceInches
                && headingErrorDegrees <= headingToleranceDegrees;
    }

    private double normalizeRadians(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    @Override
    public void stop() {
        stopMechanisms();
    }
}
