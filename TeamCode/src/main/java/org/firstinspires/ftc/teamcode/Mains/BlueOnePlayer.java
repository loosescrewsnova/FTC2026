package org.firstinspires.ftc.teamcode.Mains;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.IMUOrthogonalNew;
import org.firstinspires.ftc.teamcode.Subsystems.NoOdometryMecanum;
import org.firstinspires.ftc.teamcode.Subsystems.PollenPusher;
import org.firstinspires.ftc.teamcode.Subsystems.TeleOpFeeder;
import org.firstinspires.ftc.teamcode.Subsystems.TeleOpShooter;
import org.firstinspires.ftc.teamcode.Subsystems.limelightAutoalign;

/** One-player controls with blue hive auto-alignment while the right trigger is held. */
@TeleOp(name = "BlueOnePlayer", group = "Mains")
public class BlueOnePlayer extends LinearOpMode {

    private static final double AUTO_ALIGN_TRIGGER_THRESHOLD = 0.5;
    private static final double FEED_DELAY_AFTER_ALIGNMENT_SECONDS = 1.0;

    @Override
    public void runOpMode() {
        NoOdometryMecanum mecanum = new NoOdometryMecanum(hardwareMap);
        TeleOpShooter shooter = new TeleOpShooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        TeleOpFeeder feeder = new TeleOpFeeder(hardwareMap);
        PollenPusher pollenPusher = new PollenPusher(hardwareMap);
        IMUOrthogonalNew imu = new IMUOrthogonalNew(hardwareMap);

        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelightAutoalign blueAutoalign = new limelightAutoalign(limelight, 39, 40);
        limelight.start();

        telemetry.addLine("BlueOnePlayer initialized - press START");
        telemetry.addLine("Shooter runs at fixed speed. X toggles feed after alignment.");
        telemetry.addLine("Right trigger aligns without feeding.");
        telemetry.update();

        waitForStart();

        imu.resetYaw();
        shooter.runAtFixedSpeed();
        boolean feedRequested = false;
        boolean previousX = false;
        boolean feedAlignmentLatched = false;
        ElapsedTime feedDelayTimer = new ElapsedTime();

        while (opModeIsActive()) {
            if (org.firstinspires.ftc.teamcode.Subsystems.Shutdown.stopIfPressed(gamepad1, hardwareMap)) {
                requestOpModeStop();
                break;
            }

            if (gamepad1.x && !previousX) {
                feedRequested = !feedRequested;
            }
            previousX = gamepad1.x;

            boolean autoAlignRequested = gamepad1.right_trigger > AUTO_ALIGN_TRIGGER_THRESHOLD;
            boolean alignmentRequested = autoAlignRequested || feedRequested;
            double yawRateDegreesPerSecond = imu.getYawVelocity();
            if (alignmentRequested) {
                blueAutoalign.update(yawRateDegreesPerSecond);
                mecanum.drive(0.0, 0.0, blueAutoalign.turn);
            } else {
                blueAutoalign.reset();
                mecanum.drive(gamepad1);
            }

            if (!feedRequested) {
                feedAlignmentLatched = false;
                feedDelayTimer.reset();
            } else if (!feedAlignmentLatched && blueAutoalign.ready) {
                feedAlignmentLatched = true;
                feedDelayTimer.reset();
            }

            boolean feedDelayComplete = feedAlignmentLatched
                    && feedDelayTimer.seconds() >= FEED_DELAY_AFTER_ALIGNMENT_SECONDS;
            boolean feederRunning = feedRequested && feedDelayComplete;
            feeder.setFeeding(feederRunning);
            intake.intake(gamepad1);
            pollenPusher.pollenPusher(gamepad1);

            telemetry.addData("Auto-align", alignmentRequested ? "BLUE ACTIVE" : "off");
            telemetry.addData("Hive tag", blueAutoalign.tagVisible
                    ? String.valueOf(blueAutoalign.lockedTagId)
                    : blueAutoalign.allianceTagSeen ? "Tag seen" : "none");
            telemetry.addData("Aligned", blueAutoalign.ready);
            telemetry.addData("Feed requested / running", "%s / %s", feedRequested, feederRunning);
            telemetry.addData("Feed status", !feedRequested ? "OFF"
                    : !feedAlignmentLatched ? (blueAutoalign.tagVisible ? "Aligning" : "Waiting for tag")
                    : !feedDelayComplete ? "1-second post-alignment delay" : "RUNNING");
            telemetry.addData("Feed delay remaining", "%.1f s",
                    feedAlignmentLatched
                            ? Math.max(0.0, FEED_DELAY_AFTER_ALIGNMENT_SECONDS - feedDelayTimer.seconds())
                            : FEED_DELAY_AFTER_ALIGNMENT_SECONDS);
            telemetry.addData("Robot yaw rate", "%.1f deg/s", yawRateDegreesPerSecond);
            telemetry.addData("Tag tx", "%.1f deg", blueAutoalign.tx);
            telemetry.addData("Shooter target (ticks/s)", shooter.getTargetVelocityTicksPerSecond());
            telemetry.addData("Shooter speed (ticks/s)", shooter.getMeasuredVelocityTicksPerSecond());
            telemetry.addData("Intake power", Intake.getIntakePower());
            telemetry.addData("Outtake power", Intake.getOuttakePower());
            telemetry.addData("Feeder power", feederRunning ? TeleOpFeeder.getFeedPower() : 0.0);
            telemetry.update();
        }

        mecanum.stop();
        shooter.stop();
        intake.stop();
        feeder.stop();
        pollenPusher.stop();
        limelight.stop();
    }
}
