package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Feeder {

    private final DcMotor feederMotor;

    private static final double FEED_POWER = 1.0;
    private static final double STOP_POWER = 0.0;

    public Feeder(HardwareMap hardwareMap) {
        feederMotor = hardwareMap.get(DcMotor.class, "feederMotor");
        feederMotor.setPower(STOP_POWER);
        feederMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void feeder(Gamepad gamepad) {

        // Hold X (left button) to run the feeder; release to stop.
        if (gamepad.x) {
            feederMotor.setPower(FEED_POWER);
        } else {
            feederMotor.setPower(STOP_POWER);
        }
    }

    public void stop() {
        feederMotor.setPower(STOP_POWER);
    }

    /** Runs the feeder continuously for autonomous use. */
    public void run() {
        feederMotor.setPower(FEED_POWER);
    }

    public static double getFeedPower() {
        return FEED_POWER;
    }

}
