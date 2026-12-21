package org.firstinspires.ftc.teamcode.Mains;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.NoOdometryMecanum;
import org.firstinspires.ftc.teamcode.Subsystems.PollenPusher;
import org.firstinspires.ftc.teamcode.Subsystems.TeleOpFeeder;
import org.firstinspires.ftc.teamcode.Subsystems.TeleOpShooter;
import org.firstinspires.ftc.teamcode.Subsystems.shooterOveride;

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

    @Override
    public void runOpMode() {

        NoOdometryMecanum mecanum = new NoOdometryMecanum(hardwareMap);
        TeleOpShooter shooter = new TeleOpShooter(hardwareMap);
        shooterOveride shooterOverride = new shooterOveride(shooter);
        Intake intake = new Intake(hardwareMap);
        TeleOpFeeder feeder = new TeleOpFeeder(hardwareMap);
        PollenPusher pollenPusher = new PollenPusher(hardwareMap);

        telemetry.addLine("Initialized - press START");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (org.firstinspires.ftc.teamcode.Subsystems.Shutdown.stopIfPressed(gamepad1, hardwareMap)) {
                requestOpModeStop();
                break;
            }

            mecanum.drive(gamepad1);
            shooterOverride.update(gamepad2, gamepad1);
            feeder.update(shooter.isOn());
            intake.intake(gamepad1);
            pollenPusher.pollenPusher(gamepad1);

            telemetry.addData("Shooter target (ticks/s)", shooter.getTargetVelocityTicksPerSecond());
            telemetry.addData("Shooter speed (ticks/s)", shooter.getMeasuredVelocityTicksPerSecond());
            telemetry.addData("Intake power", Intake.getIntakePower());
            telemetry.addData("Outtake power", Intake.getOuttakePower());
            telemetry.addData("Feeder power", TeleOpFeeder.getFeedPower());
            telemetry.update();
        }

        mecanum.stop();
        shooter.stop();
        intake.stop();
        feeder.stop();
        pollenPusher.stop();
    }
}
