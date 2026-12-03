package org.firstinspires.ftc.teamcode.Mains;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.NoOdometryMecanum;
import org.firstinspires.ftc.teamcode.Subsystems.PollenPusher;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

/**
 * TeleOp with no Limelight and no odometry.
 *
 * gamepad1 controls:
 *   Left stick    = drive / strafe
 *   Right stick X = turn
 *   Y (top)       = shooter toggle; feeder starts after 1.5 seconds
 *   X (left)      = unused (feeder follows the shooter)
 *   B (right)     = intake toggle (click on, click again off)
 *   A (bottom)    = pollen pusher (toggle)
 */
@TeleOp(name = "OnePlayer", group = "Mains")
public class OnePlayer extends LinearOpMode {

    private static final long FEEDER_START_DELAY_NANOS = 1_500_000_000L;

    @Override
    public void runOpMode() {

        NoOdometryMecanum mecanum = new NoOdometryMecanum(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Feeder feeder = new Feeder(hardwareMap);
        PollenPusher pollenPusher = new PollenPusher(hardwareMap);

        telemetry.addLine("Initialized - press START");
        telemetry.update();

        waitForStart();

        boolean shooterOn = false;
        boolean previousShooterButton = false;
        long shooterStartedAtNanos = 0L;

        while (opModeIsActive()) {

            mecanum.drive(gamepad1);

            if (gamepad1.y && !previousShooterButton) {
                shooterOn = !shooterOn;
                if (shooterOn) {
                    shooterStartedAtNanos = System.nanoTime();
                }
            }
            previousShooterButton = gamepad1.y;

            if (shooterOn) {
                shooter.run();
                if (System.nanoTime() - shooterStartedAtNanos >= FEEDER_START_DELAY_NANOS) {
                    feeder.run();
                } else {
                    feeder.stop();
                }
            } else {
                shooter.stop();
                feeder.stop();
            }

            intake.intake(gamepad1);
            pollenPusher.pollenPusher(gamepad1);

            telemetry.addData("Shooter target (ticks/s)", shooter.getTargetVelocityTicksPerSecond());
            telemetry.addData("Shooter speed (ticks/s)", shooter.getMeasuredVelocityTicksPerSecond());
            telemetry.addData("Intake power", Intake.getIntakePower());
            telemetry.addData("Outtake power", Intake.getOuttakePower());
            telemetry.addData("Feeder power", Feeder.getFeedPower());
            telemetry.update();
        }

        mecanum.stop();
        shooter.stop();
        intake.stop();
        feeder.stop();
        pollenPusher.stop();
    }
}
