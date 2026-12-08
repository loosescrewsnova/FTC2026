package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

<<<<<<<< HEAD:TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Subsystems/OverrideFunction.java
public class OverrideFunction {

    private OverrideFunction() {
========
public class Shutdown {

    private Shutdown() {
>>>>>>>> 86245eee61e5baa8dc41201559302d14105b3ee6:TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Subsystems/Shutdown.java
        // Utility class.
    }

    /**
     * Stops every configured motor and continuous-rotation servo when D-pad up
     * is pressed. Fixed-position servos are left where they are because moving
     * them to position 0 can drive a mechanism into a hard stop.
     *
     * @return true when the stop button is being held
     */
    public static boolean stopIfPressed(Gamepad gamepad, HardwareMap hardwareMap) {
        if (!gamepad.dpad_up) {
            return false;
        }

        for (DcMotor motor : hardwareMap.getAll(DcMotor.class)) {
            motor.setPower(0);
        }

        for (CRServo servo : hardwareMap.getAll(CRServo.class)) {
            servo.setPower(0);
        }

        return true;
    }
}
