package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Shooter control for TeleOp: Y toggles a fixed encoder velocity on and off. */
public class TeleOpShooter {

    private static final double SHOOTER_SPEED_FRACTION = 0.5;

    private final DcMotorEx shooterMotor;
    private final double maxTicksPerSecond;
    private final ElapsedTime atSpeedTimer = new ElapsedTime();

    private boolean shooterOn;
    private boolean previousY;
    private boolean checkingAtSpeed;

    private static final double SPEED_TOLERANCE_FRACTION = 0.10;
    private static final double AT_SPEED_STABLE_SECONDS = 0.15;

    public TeleOpShooter(HardwareMap hardwareMap) {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        maxTicksPerSecond = shooterMotor.getMotorType().getAchieveableMaxTicksPerSecond();

        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setPower(0);
    }

    /** Call once per TeleOp loop. */
    public void update(Gamepad gamepad) {
        if (gamepad.y && !previousY) {
            shooterOn = !shooterOn;
        }
        previousY = gamepad.y;

        if (shooterOn) {
            shooterMotor.setVelocity(getTargetVelocityTicksPerSecond());
        } else {
            shooterMotor.setPower(0);
        }
    }

    /** Starts and holds the configured fixed shooter speed without a gamepad toggle. */
    public void runAtFixedSpeed() {
        shooterOn = true;
        checkingAtSpeed = false;
        atSpeedTimer.reset();
        shooterMotor.setVelocity(getTargetVelocityTicksPerSecond());
    }

    /** True after measured velocity stays within 10% of target for 0.15 seconds. */
    public boolean isAtSpeed() {
        double targetVelocity = getTargetVelocityTicksPerSecond();
        double measuredVelocity = getMeasuredVelocityTicksPerSecond();
        boolean withinTolerance = shooterOn
                && targetVelocity > 0.0
                && Math.abs(measuredVelocity - targetVelocity)
                <= targetVelocity * SPEED_TOLERANCE_FRACTION;

        if (!withinTolerance) {
            checkingAtSpeed = false;
            atSpeedTimer.reset();
            return false;
        }

        if (!checkingAtSpeed) {
            checkingAtSpeed = true;
            atSpeedTimer.reset();
        }
        return atSpeedTimer.seconds() >= AT_SPEED_STABLE_SECONDS;
    }

    public boolean isOn() {
        return shooterOn;
    }

    public void stop() {
        shooterOn = false;
        checkingAtSpeed = false;
        atSpeedTimer.reset();
        shooterMotor.setPower(0);
    }

    /** Stops and records the toggle state so a held Y cannot restart the motor. */
    public void stop(Gamepad gamepad) {
        previousY = gamepad.y;
        stop();
    }

    public double getTargetVelocityTicksPerSecond() {
        return SHOOTER_SPEED_FRACTION * maxTicksPerSecond;
    }

    public double getMeasuredVelocityTicksPerSecond() {
        return shooterMotor.getVelocity();
    }
}
