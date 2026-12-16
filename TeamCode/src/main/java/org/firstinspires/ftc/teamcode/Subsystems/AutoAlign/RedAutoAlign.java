package org.firstinspires.ftc.teamcode.Subsystems.AutoAlign;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Hive Auto Align", group = "Reds")
public class RedAutoAlign extends HiveAutoAlignBase {

    @Override
    protected int[] getAllianceTagIds() {
        return new int[]{31, 32};
    }

    @Override
    protected String getAllianceName() {
        return "Red";
    }
}
