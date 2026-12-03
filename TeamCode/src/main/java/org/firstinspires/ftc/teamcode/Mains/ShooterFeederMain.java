package org.firstinspires.ftc.teamcode.Mains;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.NoOdometryMecanum;
import org.firstinspires.ftc.teamcode.Subsystems.PollenPusher;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterfeederRun;

/**
 * OnePlayer controls with a combined shooter and feeder sequence.
 *
 * gamepad1 controls:
 *   Left stick    = drive / strafe
 *   Right stick X = turn
 *   D-pad left    = shooter, then feeder (toggle on/off)
 *   B (right)     = intake toggle (click on, click again off)
 *   A (bottom)    = pollen pusher (toggle)
 */
@TeleOp(name = "ShooterFeederMain", group = "Mains")
public class ShooterFeederMain extends LinearOpMode {

    @Override
    public void runOpMode() {

        NoOdometryMecanum mecanum = new NoOdometryMecanum(hardwareMap);
        ShooterfeederRun shooterFeederRun = new ShooterfeederRun(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        PollenPusher pollenPusher = new PollenPusher(hardwareMap);

        telemetry.addLine("Initialized - press START");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            mecanum.drive(gamepad1);
            shooterFeederRun.update(gamepad1);
            intake.intake(gamepad1);
            pollenPusher.pollenPusher(gamepad1);

            telemetry.addData(
                    "Shooter target (ticks/s)",
                    shooterFeederRun.getTargetVelocityTicksPerSecond()
            );
            telemetry.addData(
                    "Shooter speed (ticks/s)",
                    shooterFeederRun.getMeasuredVelocityTicksPerSecond()
            );
            telemetry.addData("Intake power", Intake.getIntakePower());
            telemetry.addData("Outtake power", Intake.getOuttakePower());
            telemetry.addData("Feeder power", shooterFeederRun.getFeederPower());
            telemetry.update();
        }

        mecanum.stop();
        shooterFeederRun.stop();
        intake.stop();
        pollenPusher.stop();
    }
}
