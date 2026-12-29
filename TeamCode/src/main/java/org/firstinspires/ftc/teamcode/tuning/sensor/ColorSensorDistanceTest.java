package org.firstinspires.ftc.teamcode.tuning.sensor;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Arata distanta citita de REV Color Sensor V3 (REV-31-1557).
 * Tine cate o bila in fata senzorului si noteaza minimul si maximul. A = reseteaza minimul si maximul.
 */
@TeleOp(name = "Color Sensor Distance", group = "Tuning")
public class ColorSensorDistanceTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        RevColorSensorV3 sensor = hardwareMap.get(RevColorSensorV3.class, "colorSensor");

        double min = Double.MAX_VALUE;
        double max = 0;

        telemetry.addLine("A = reseteaza minimul si maximul");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double distance = sensor.getDistance(DistanceUnit.CM);

            if (gamepad1.aWasPressed()) {
                min = Double.MAX_VALUE;
                max = 0;
            }
            min = Math.min(min, distance);
            max = Math.max(max, distance);

            telemetry.addData("Distanta", "%.2f cm", distance);
            telemetry.addData("Minim", "%.2f cm", min);
            telemetry.addData("Maxim", "%.2f cm", max);
            telemetry.update();
        }
    }
}
