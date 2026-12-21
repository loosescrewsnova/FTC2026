package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.Gamepad;

/** R2 on the mechanism gamepad takes priority over the shooter toggle. */
public class shooterOveride {

    private static final double R2_THRESHOLD = 0.5;
    private final TeleOpShooter shooter;

    public shooterOveride(TeleOpShooter shooter) {
        this.shooter = shooter;
    }

    /** Runs the normal shooter control unless the second gamepad holds R2. */
    public void update(Gamepad overrideGamepad, Gamepad shooterGamepad) {
        if (!stopIfPressed(overrideGamepad, shooterGamepad)) {
            shooter.update(shooterGamepad);
        }
    }

    /** @return true when R2 has stopped the shooter. */
    public boolean stopIfPressed(Gamepad overrideGamepad, Gamepad shooterGamepad) {
        if (overrideGamepad.right_trigger <= R2_THRESHOLD) {
            return false;
        }

        shooter.stop(shooterGamepad);
        return true;
    }
}
