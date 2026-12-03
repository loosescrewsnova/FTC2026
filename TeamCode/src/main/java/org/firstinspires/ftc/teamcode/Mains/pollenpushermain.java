package org.firstinspires.ftc.teamcode.Mains;


import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.NoOdometryMecanum;
import org.firstinspires.ftc.teamcode.Subsystems.PollenPusher;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.pollenpusherbutton;


/**
 * TeleOp with no Limelight and no odometry.
 *
 * gamepad1 controls:
 *   Left stick    = drive / strafe
 *   Right stick X = turn
 *   L2 (hold)     = pollen pusher sweep: back swings 45 left, then 90 right.
 *                   Let go of L2 to stop.
 *
 * gamepad2 controls:
 *   Y             = shooter toggle; feeder starts after 1.5 seconds
 *   X             = unused (feeder follows the shooter)
 *   B             = intake toggle (click on, click again off)
 *   A             = outtake toggle (click on, click again off)
 */
@TeleOp(name = "pollenpushermain", group = "Mains")
public class pollenpushermain extends OpMode {

    private static final long FEEDER_START_DELAY_NANOS = 1_500_000_000L;


    // IMPORTANT: set these to match how the Control Hub is mounted on the robot.
    private static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;


    private NoOdometryMecanum mecanum;
    private Shooter shooter;
    private Intake intake;
    private Feeder feeder;
    private PollenPusher pollenPusher;
    private pollenpusherbutton pusherButton;
    private IMU imu;
    private boolean shooterOn;
    private boolean previousShooterButton;
    private long shooterStartedAtNanos;


    // Runs once when you press INIT.
    @Override
    public void init() {


        mecanum = new NoOdometryMecanum(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        feeder = new Feeder(hardwareMap);
        pollenPusher = new PollenPusher(hardwareMap);
        pusherButton = new pollenpusherbutton(mecanum);


        // Control Hub's built-in IMU. "imu" is the default name in the robot config.
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(LOGO_DIRECTION, USB_DIRECTION)));
        imu.resetYaw();


        telemetry.addLine("Initialized - press START");
        telemetry.update();
    }


    // Runs once when you press START.
    @Override
    public void start() {
        imu.resetYaw();
    }


    // Runs over and over after START.
    @Override
    public void loop() {


        // Yaw in radians, counterclockwise-positive.
        double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);


        // The sweep runs first. If it is active, it owns the wheels.
        pusherButton.update(gamepad1.left_trigger, heading);


        if (!pusherButton.isBusy()) {
            mecanum.drive(gamepad1);
        }


        if (gamepad2.y && !previousShooterButton) {
            shooterOn = !shooterOn;
            if (shooterOn) {
                shooterStartedAtNanos = System.nanoTime();
            }
        }
        previousShooterButton = gamepad2.y;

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

        intake.intake(gamepad2);
        pollenPusher.pollenPusher(gamepad2);


        telemetry.addData("Sweep state", pusherButton.getStateName());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(heading));
        telemetry.addData("Shooter target (ticks/s)", shooter.getTargetVelocityTicksPerSecond());
        telemetry.addData("Shooter speed (ticks/s)", shooter.getMeasuredVelocityTicksPerSecond());
        telemetry.addData("Intake power", Intake.getIntakePower());
        telemetry.addData("Outtake power", Intake.getOuttakePower());
        telemetry.addData("Feeder power", Feeder.getFeedPower());
        telemetry.update();
    }


    // Runs once when you press STOP.
    @Override
    public void stop() {
        mecanum.stop();
        pusherButton.cancel();
        shooter.stop();
        intake.stop();
        feeder.stop();
        pollenPusher.stop();
    }
}

