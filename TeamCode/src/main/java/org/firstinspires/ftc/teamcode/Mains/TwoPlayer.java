package org.firstinspires.ftc.teamcode.Mains;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.lynx.LynxModule;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import java.util.List;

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
 *
 * gamepad2 controls:
 *   Y (top)       = shooter toggle; feeder starts after 1.5 seconds
 *   X (left)      = unused (feeder follows the shooter)
 *   B (right)     = intake toggle (click on, click again off)
 *   A (bottom)    = pollen pusher (toggle)
 */
@TeleOp(name = "TwoPlayer", group = "Mains")
public class TwoPlayer extends LinearOpMode {

    // FTC assigns address 173 to the Control Hub's built-in Lynx module.
    private static final int CONTROL_HUB_ADDRESS = 173;

    @Override
    public void runOpMode() {

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);

        NoOdometryMecanum mecanum = new NoOdometryMecanum(hardwareMap);
        TeleOpShooter shooter = new TeleOpShooter(hardwareMap);
        shooterOveride shooterOverride = new shooterOveride(shooter);
        Intake intake = new Intake(hardwareMap);
        TeleOpFeeder feeder = new TeleOpFeeder(hardwareMap);
        PollenPusher pollenPusher = new PollenPusher(hardwareMap);

        telemetry.addLine("Initialized - press START");
        telemetry.update();

        waitForStart();

        double[] hubVoltages = new double[hubs.size()];
        long lastVoltageReadTime = 0;

        while (opModeIsActive()) {

            if (org.firstinspires.ftc.teamcode.Subsystems.Shutdown.stopIfPressed(gamepad1, hardwareMap)) {
                requestOpModeStop();
                break;
            }

            mecanum.drive(gamepad1);
            shooterOverride.update(gamepad2, gamepad2);
            feeder.update(shooter.isOn());
            intake.intake(gamepad2);
            pollenPusher.pollenPusher(gamepad2);

            telemetry.addData("Shooter target (ticks/s)", shooter.getTargetVelocityTicksPerSecond());
            telemetry.addData("Shooter speed (ticks/s)", shooter.getMeasuredVelocityTicksPerSecond());
            telemetry.addData("Intake power", Intake.getIntakePower());
            telemetry.addData("Outtake power", Intake.getOuttakePower());
            telemetry.addData("Feeder power", TeleOpFeeder.getFeedPower());

            long currentTime = System.currentTimeMillis();
            if (currentTime - lastVoltageReadTime >= 500) {
                for (int i = 0; i < hubs.size(); i++) {
                    hubVoltages[i] = hubs.get(i).getInputVoltage(VoltageUnit.VOLTS);
                }
                lastVoltageReadTime = currentTime;
            }

            for (int i = 0; i < hubs.size(); i++) {
                LynxModule hub = hubs.get(i);
                String hubName = hub.getModuleAddress() == CONTROL_HUB_ADDRESS
                        ? "Control Hub"
                        : "Expansion Hub (address " + hub.getModuleAddress() + ")";
                telemetry.addData(hubName + " battery", "%.2f V", hubVoltages[i]);
            }

            telemetry.update();
        }

        mecanum.stop();
        shooter.stop();
        intake.stop();
        feeder.stop();
        pollenPusher.stop();
    }
}
