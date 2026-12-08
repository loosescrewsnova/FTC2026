package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Shooter control for TeleOp: Y toggles a fixed encoder velocity on and off. */
public class TeleOpShooter {

    private static final double SHOOTER_SPEED_FRACTION = 0.495;

    private final DcMotorEx shooterMotor;
    private final double maxTicksPerSecond;

    private boolean shooterOn;
    private boolean previousY;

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

    public boolean isOn() {
        return shooterOn;
    }

    public void stop() {
        shooterOn = false;
        shooterMotor.setPower(0);
    }

    public double getTargetVelocityTicksPerSecond() {
        return SHOOTER_SPEED_FRACTION * maxTicksPerSecond;
    }

    public double getMeasuredVelocityTicksPerSecond() {
        return shooterMotor.getVelocity();
    }
}
