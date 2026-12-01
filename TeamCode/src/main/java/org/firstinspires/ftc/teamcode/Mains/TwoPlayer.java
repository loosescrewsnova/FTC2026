package org.firstinspires.ftc.teamcode.Mains;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.lynx.LynxModule;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import java.util.List;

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
 *   Y (top)       = shooter (hold)
 *   X (left)      = feeder servo (hold)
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
        Shooter shooter = new Shooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Feeder feeder = new Feeder(hardwareMap);
        PollenPusher pollenPusher = new PollenPusher(hardwareMap);

        telemetry.addLine("Initialized - press START");
        telemetry.update();

        waitForStart();

        double[] hubVoltages = new double[hubs.size()];
        long lastVoltageReadTime = 0;

        while (opModeIsActive()) {

            mecanum.drive(gamepad1);
            shooter.shooter(gamepad2);
            intake.intake(gamepad2);
            feeder.feeder(gamepad2);
            pollenPusher.pollenPusher(gamepad2);

            telemetry.addData("Shooter target (ticks/s)", shooter.getTargetVelocityTicksPerSecond());
            telemetry.addData("Shooter speed (ticks/s)", shooter.getMeasuredVelocityTicksPerSecond());
            telemetry.addData("Intake power", Intake.getIntakePower());
            telemetry.addData("Outtake power", Intake.getOuttakePower());
            telemetry.addData("Feeder power", Feeder.getFeedPower());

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
