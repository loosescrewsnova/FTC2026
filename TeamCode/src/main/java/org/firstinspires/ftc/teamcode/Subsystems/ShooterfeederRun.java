package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Runs the shooter first, then starts the feeder after a short spin-up delay. */
public class ShooterfeederRun {

    private static final long FEEDER_DELAY_NANOS = 2_500_000_000L;

    private final Shooter shooter;
    private final Feeder feeder;

    private boolean sequenceRunning = false;
    private boolean previousDpadLeft = false;
    private long sequenceStartNanos = 0;

    public ShooterfeederRun(HardwareMap hardwareMap) {
        shooter = new Shooter(hardwareMap);
        feeder = new Feeder(hardwareMap);
    }

    /** Call once per OpMode loop. D-pad left toggles the complete sequence. */
    public void update(Gamepad gamepad) {
        boolean dpadLeftPressed = gamepad.dpad_left;

        // Only react to the press, not every loop while the button is held.
        if (dpadLeftPressed && !previousDpadLeft) {
            if (sequenceRunning) {
                stop();
            } else {
                sequenceRunning = true;
                sequenceStartNanos = System.nanoTime();
                feeder.stop();
                shooter.run();
            }
        }
        previousDpadLeft = dpadLeftPressed;

        // Keep the OpMode loop free to handle driving while the shooter spins up.
        if (sequenceRunning
                && System.nanoTime() - sequenceStartNanos >= FEEDER_DELAY_NANOS) {
            feeder.run();
        }
    }

    /** Stops both mechanisms, such as when the OpMode ends. */
    public void stop() {
        sequenceRunning = false;
        shooter.stop();
        feeder.stop();
    }

    public double getTargetVelocityTicksPerSecond() {
        return shooter.getTargetVelocityTicksPerSecond();
    }

    public double getMeasuredVelocityTicksPerSecond() {
        return shooter.getMeasuredVelocityTicksPerSecond();
    }

    public double getFeederPower() {
        return Feeder.getFeedPower();
    }
}
