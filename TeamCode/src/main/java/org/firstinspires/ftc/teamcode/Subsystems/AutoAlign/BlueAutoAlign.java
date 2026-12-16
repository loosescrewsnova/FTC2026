package org.firstinspires.ftc.teamcode.Subsystems.AutoAlign;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue Hive Auto Align", group = "Blues")
public class BlueAutoAlign extends HiveAutoAlignBase {

    @Override
    protected int[] getAllianceTagIds() {
        return new int[]{39, 40};
    }

    @Override
    protected String getAllianceName() {
        return "Blue";
    }
}
