package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Downward-moving pollen pusher.
 *
 * Two position servos move the pusher DOWN to PUSH_POSITION so the POLLEN drops straight
 * into the intake, then back UP to REST_POSITION, out of the way.
 * The robot does not turn or sweep for this.
 */
public class PollenPusher {

    private final Servo pollenPusherServo1;
    private final Servo pollenPusherServo2;

    // Servo positions (0.0 to 1.0). Tune these on the robot so the
    // servo doesn't bind at either end of its travel.
    private static final double PUSH_POSITION = 0.58;   // DOWN: POLLEN falls into the intake
    private static final double REST_POSITION = 0;   // UP: out of the way (starting position)

    private boolean isPushing = false;
    private boolean previousButtonPressed = false;

    public PollenPusher(HardwareMap hardwareMap) {
        pollenPusherServo1 = hardwareMap.get(Servo.class, "pollenPusherServo1");
        pollenPusherServo2 = hardwareMap.get(Servo.class, "pollenPusherServo2");
        pollenPusherServo1.setPosition(REST_POSITION);
        pollenPusherServo2.setPosition(REST_POSITION);
    }

    public void pollenPusher(Gamepad gamepad) {

        // Click L2 once to move the pusher down (push) and click again to raise it (rest).
        boolean buttonPressed = gamepad.left_trigger_pressed;
        if (buttonPressed && !previousButtonPressed) {
            isPushing = !isPushing;
        }
        previousButtonPressed = buttonPressed;

        if (isPushing) {
            pollenPusherServo1.setPosition(PUSH_POSITION);
            pollenPusherServo2.setPosition(PUSH_POSITION);
        } else {
            pollenPusherServo1.setPosition(REST_POSITION);
            pollenPusherServo2.setPosition(REST_POSITION);
        }
    }

    /** Moves the pusher down so the POLLEN drops into the intake (autonomous use). */
    public void push() {
        isPushing = true;
        pollenPusherServo1.setPosition(PUSH_POSITION);
        pollenPusherServo2.setPosition(PUSH_POSITION);
    }

    /** Raises the pusher back up to rest (autonomous use). */
    public void retract() {
        isPushing = false;
        pollenPusherServo1.setPosition(REST_POSITION);
        pollenPusherServo2.setPosition(REST_POSITION);
    }

    public boolean isPushing() {
        return isPushing;
    }

    public void stop() {
        isPushing = false;
        previousButtonPressed = false;
        pollenPusherServo1.setPosition(REST_POSITION);
        pollenPusherServo2.setPosition(REST_POSITION);
    }
}
