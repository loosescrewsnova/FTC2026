package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Shooter {

    private final DcMotorEx shooterMotor;
    private final double maxTicksPerSecond;

    private double targetSpeedFraction = 0;
    private boolean shooterOn = false;
    private boolean previousY = false;

    // Interpreted as a fraction of the configured motor's achievable max speed.
    private static final double SHOOTER_SPEED_FRACTION = 0.6;

    public Shooter(HardwareMap hardwareMap) {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        maxTicksPerSecond = shooterMotor.getMotorType().getAchieveableMaxTicksPerSecond();

        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setPower(0);
    }

    /** Y toggles the shooter between its configured speed and stopped. */
    public void shooter(Gamepad gamepad) {
        if (gamepad.y && !previousY) {
            shooterOn = !shooterOn;
        }
        previousY = gamepad.y;

        if (shooterOn) {
            setSpeedFraction(SHOOTER_SPEED_FRACTION);
        } else {
            targetSpeedFraction = 0;
            shooterMotor.setPower(0);
        }
    }

    public void stop() {
        shooterOn = false;
        targetSpeedFraction = 0;
        shooterMotor.setPower(0);
    }

    /** Runs the shooter at 55% of the motor's configured achievable speed. */
    public void run() {
        run(SHOOTER_SPEED_FRACTION);
    }

    /**
     * Runs the shooter at a fraction of its configured achievable speed.
     * For example, 0.55 requests 55% of maximum encoder speed.
     */
    public void run(double speedFraction) {
        shooterOn = true;
        setSpeedFraction(speedFraction);
    }

    private void setSpeedFraction(double speedFraction) {
        targetSpeedFraction = Math.max(0, Math.min(1, speedFraction));
        shooterMotor.setVelocity(getTargetVelocityTicksPerSecond());
    }

    public double getTargetSpeedFraction() {
        return targetSpeedFraction;
    }

    public double getTargetVelocityTicksPerSecond() {
        return targetSpeedFraction * maxTicksPerSecond;
    }

    public double getMeasuredVelocityTicksPerSecond() {
        return shooterMotor.getVelocity();
    }
}
