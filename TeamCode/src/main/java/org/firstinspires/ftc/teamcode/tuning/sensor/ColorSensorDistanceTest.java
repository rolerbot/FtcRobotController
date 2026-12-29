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
        int rawMin = Integer.MAX_VALUE;
        int rawMax = 0;

        telemetry.addLine("A = reseteaza minimul si maximul");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double distance = sensor.getDistance(DistanceUnit.CM);
            int raw = sensor.rawOptical(); // 0..2047, mai mare = mai aproape

            if (gamepad1.aWasPressed()) {
                min = Double.MAX_VALUE;
                max = 0;
                rawMin = Integer.MAX_VALUE;
                rawMax = 0;
            }
            min = Math.min(min, distance);
            max = Math.max(max, distance);
            rawMin = Math.min(rawMin, raw);
            rawMax = Math.max(rawMax, raw);

            telemetry.addData("Distanta", "%.2f cm", distance);
            telemetry.addData("Minim", "%.2f cm", min);
            telemetry.addData("Maxim", "%.2f cm", max);
            telemetry.addData("Brut", raw);
            telemetry.addData("Brut minim / maxim", "%d / %d", rawMin, rawMax);
            telemetry.update();
        }
    }
}
