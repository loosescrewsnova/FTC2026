package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class NoOdometryMecanum {

    // Motor power changes by at most this much per second. A rate limit gives
    // the robot a controlled ramp when a stick is released or a command changes.
    private static final double DRIVE_SLEW_RATE = 1.0 / 0.180;
    private static final double MAX_SLEW_STEP_SECONDS = 0.05;

    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;

    private double currentFrontLeftPower;
    private double currentFrontRightPower;
    private double currentBackLeftPower;
    private double currentBackRightPower;
    private long lastDriveUpdateNanos;

    public NoOdometryMecanum(HardwareMap hardwareMap) {

        frontLeft = hardwareMap.get(DcMotor.class, "leftFrontMotor");
        frontRight = hardwareMap.get(DcMotor.class, "rightFrontMotor");
        backLeft = hardwareMap.get(DcMotor.class, "leftBackMotor");
        backRight = hardwareMap.get(DcMotor.class, "rightBackMotor");

        // Match the drivetrain motor directions used by MecanumDriveMain.
        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void drive(Gamepad gamepad) {

        double y = -gamepad.left_stick_y; // forward/back
        double x = gamepad.left_stick_x;  // strafe
        double rx = gamepad.right_stick_x; // turn

        drive(y, x, rx);
    }

    /** Drive with an independently chosen turn value, such as PID output. */
    public void drive(double y, double x, double rx) {

        double frontLeftPower = y + x + rx;
        double frontRightPower = y - x - rx;
        double backLeftPower = y - x + rx;
        double backRightPower = y + x - rx;

        double max = Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
        );

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        long nowNanos = System.nanoTime();
        double elapsedSeconds = lastDriveUpdateNanos == 0
                ? 0.02
                : (nowNanos - lastDriveUpdateNanos) / 1_000_000_000.0;
        lastDriveUpdateNanos = nowNanos;

        // Cap elapsed time so a delayed loop cannot skip the ramp and make a
        // large, sudden motor-power change on the next iteration.
        double maxPowerStep = DRIVE_SLEW_RATE
                * Math.min(elapsedSeconds, MAX_SLEW_STEP_SECONDS);

        currentFrontLeftPower = slew(currentFrontLeftPower, frontLeftPower, maxPowerStep);
        currentFrontRightPower = slew(currentFrontRightPower, frontRightPower, maxPowerStep);
        currentBackLeftPower = slew(currentBackLeftPower, backLeftPower, maxPowerStep);
        currentBackRightPower = slew(currentBackRightPower, backRightPower, maxPowerStep);

        frontLeft.setPower(currentFrontLeftPower);
        frontRight.setPower(currentFrontRightPower);
        backLeft.setPower(currentBackLeftPower);
        backRight.setPower(currentBackRightPower);
    }

    private double slew(double current, double target, double maxStep) {
        double difference = target - current;
        if (Math.abs(difference) <= maxStep) {
            return target;
        }
        return current + Math.copySign(maxStep, difference);
    }

    public void stop() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
        currentFrontLeftPower = 0;
        currentFrontRightPower = 0;
        currentBackLeftPower = 0;
        currentBackRightPower = 0;
        lastDriveUpdateNanos = 0;
    }
}
