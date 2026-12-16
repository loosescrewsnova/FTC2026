package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Feeder control for TeleOp: runs 1.5 seconds after the shooter is toggled on. */
public class TeleOpFeeder {

    private static final double FEED_POWER = 1.0;
    private static final double STOP_POWER = 0.0;
    private static final long START_DELAY_NANOS = 4_000_000_000L;

    private final DcMotor feederMotor;
    private boolean delayStarted;
    private long shooterStartedAtNanos;

    public TeleOpFeeder(HardwareMap hardwareMap) {
        feederMotor = hardwareMap.get(DcMotor.class, "feederMotor");
        feederMotor.setPower(STOP_POWER);
    }

    /** Call once per TeleOp loop with the current shooter state. */
    public void update(boolean shooterOn) {
        if (!shooterOn) {
            stop();
            return;
        }

        if (!delayStarted) {
            shooterStartedAtNanos = System.nanoTime();
            delayStarted = true;
        }

        if (System.nanoTime() - shooterStartedAtNanos >= START_DELAY_NANOS) {
            feederMotor.setPower(FEED_POWER);
        } else {
            feederMotor.setPower(STOP_POWER);
        }
    }

    /** Direct feeder control for modes where feeding is not linked to shooter state. */
    public void setFeeding(boolean feeding) {
        feederMotor.setPower(feeding ? FEED_POWER : STOP_POWER);
    }

    public void stop() {
        delayStarted = false;
        feederMotor.setPower(STOP_POWER);
    }

    public static double getFeedPower() {
        return FEED_POWER;
    }
}
