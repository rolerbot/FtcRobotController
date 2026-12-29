package org.firstinspires.ftc.teamcode.tuning.sensor;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Arata distanta citita de REV 2m Distance Sensor (REV-31-1505).
 * A = reseteaza minimul si maximul.
 */
@TeleOp(name = "Distance Sensor 2m", group = "Tuning")
public class DistanceSensorTest extends LinearOpMode {
    private static final double MAX_RANGE_CM = 200; // peste atat, citirea nu e valida

    @Override
    public void runOpMode() {
        DistanceSensor sensor = hardwareMap.get(DistanceSensor.class, "distanceSensor");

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

            if (distance > MAX_RANGE_CM) {
                telemetry.addData("Distanta", "nimic in raza (%.0f cm)", distance);
            } else {
                min = Math.min(min, distance);
                max = Math.max(max, distance);
                telemetry.addData("Distanta", "%.1f cm", distance);
            }

            if (max > 0) {
                telemetry.addData("Minim", "%.1f cm", min);
                telemetry.addData("Maxim", "%.1f cm", max);
            }
            telemetry.update();
        }
    }
}
