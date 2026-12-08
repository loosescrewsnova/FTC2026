package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Feeder control for TeleOp: runs 1.5 seconds after the shooter is toggled on. */
public class TeleOpFeeder {

    private static final double FEED_POWER = 1.0;
    private static final double STOP_POWER = 0.0;
    private static final double START_DELAY_SECONDS = 1.5;

    private final DcMotor feederMotor;
    private final ElapsedTime shooterTimer = new ElapsedTime();
    private boolean delayStarted;

    public TeleOpFeeder(HardwareMap hardwareMap) {
        feederMotor = hardwareMap.get(DcMotor.class, "feederMotor");
        feederMotor.setPower(STOP_POWER);
        feederMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    /** Call once per TeleOp loop with the current shooter state. */
    public void update(boolean shooterOn) {
        if (!shooterOn) {
            stop();
            return;
        }

        if (!delayStarted) {
            shooterTimer.reset();
            delayStarted = true;
        }

        if (shooterTimer.seconds() >= START_DELAY_SECONDS) {
            feederMotor.setPower(FEED_POWER);
        } else {
            feederMotor.setPower(STOP_POWER);
        }
    }

    public void stop() {
        delayStarted = false;
        feederMotor.setPower(STOP_POWER);
    }

    public static double getFeedPower() {
        return FEED_POWER;
    }
}
