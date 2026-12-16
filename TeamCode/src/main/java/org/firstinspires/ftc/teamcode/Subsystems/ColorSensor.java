package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Subsystems.TestBenchColorSensor;

public class ColorSensor extends OpMode {
    TestBenchColorSensor bench = new TestBenchColorSensor();
    TestBenchColorSensor.DetectedColor detectedColor;

    @java.lang.Override
    public void init() {
        bench.init(hardwareMap);
    }

    @java.lang.Override
    public void loop() {

        detectedColor = bench.getDetectedColor(telemetry);
        telemetry.addData("Color Detected", detectedColor);
    }
}