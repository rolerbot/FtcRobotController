package org.firstinspires.ftc.teamcode.exempleNati;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.ColorSensor;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "UsingColorSensor", group = "Linear Opmode")
public class UsingColorSensor extends LinearOpMode {
    private ColorSensor colorSensor;

    private void Initialize() {
        colorSensor = hardwareMap.get(ColorSensor.class, "colorSensor");
    }

    private void DisplayColorSensorData() {
        // Display telemetry data for color sensor readings
        telemetry.addData("Red", colorSensor.red());
        telemetry.addData("Green", colorSensor.green());
        telemetry.addData("Blue", colorSensor.blue());
        telemetry.addData("Alpha", colorSensor.alpha());
        telemetry.addData("ARGB", colorSensor.argb());
    }

    public void runOpMode() {
        Initialize();
        waitForStart();

        while (opModeIsActive()) {
            DisplayColorSensorData();
            telemetry.update();
        }
        telemetry.update();
    }
}

