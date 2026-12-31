package org.firstinspires.ftc.teamcode.tuning.servo;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

/**
 * Citeste pozitia reala a servo-urilor Axon de pe firul Analog Output.
 * NU misca nimic: turela se roteste incet cu mana.
 */
@TeleOp(name = "Servo Analog Test", group = "Tuning")
public class ServoAnalogTest extends LinearOpMode {
    // numele din configuratie, tip "Analog Input"
    private static final String[] NAMES = {"analogRight", "analogLeft"};

    // tensiunea la o rotatie completa; se compara cu "max" din telemetrie
    private static final double FULL_VOLTS = 3.3;

    @Override
    public void runOpMode() {
        int n = NAMES.length;
        AnalogInput[] inputs = new AnalogInput[n];
        // min / max = capetele citite pana acum, zero = voltii la "drept inainte"
        double[] min = new double[n];
        double[] max = new double[n];
        double[] zero = new double[n];

        for (int i = 0; i < n; i++) {
            // tryGet intoarce null daca lipseste, ca testul sa mearga si cu un singur fir
            inputs[i] = hardwareMap.tryGet(AnalogInput.class, NAMES[i]);
            min[i] = Double.MAX_VALUE;
            max[i] = 0;
        }

        telemetry.addLine("Nu misca nimic. Roteste turela incet cu mana.");
        telemetry.addLine("A: pozitia de acum devine 0 grade | B: reseteaza min/max");
        for (int i = 0; i < n; i++) {
            telemetry.addData(NAMES[i], inputs[i] == null ? "LIPSESTE din configuratie" : "ok");
        }
        telemetry.update();
        waitForStart();

        boolean lastA = false, lastB = false;
        while (opModeIsActive()) {
            // comparam cu bucla trecuta, ca o apasare sa conteze o singura data
            boolean a = gamepad1.a, b = gamepad1.b;

            for (int i = 0; i < n; i++) {
                if (inputs[i] == null) {
                    telemetry.addData(NAMES[i], "LIPSESTE din configuratie");
                    continue;
                }
                double volts = inputs[i].getVoltage();

                if (b && !lastB) {
                    min[i] = volts;
                    max[i] = volts;
                }
                min[i] = Math.min(min[i], volts);
                max[i] = Math.max(max[i], volts);
                if (a && !lastA) zero[i] = volts;

                // volti -> grade fata de zero, intre -180 si 180
                double degrees = normalize((volts - zero[i]) / FULL_VOLTS * 360.0);

                telemetry.addLine("--- " + NAMES[i]);
                telemetry.addData("Volti", "%.3f  (min %.3f / max %.3f)", volts, min[i], max[i]);
                telemetry.addData("Grade fata de zero", "%.1f", degrees);
                telemetry.addData("Volti la zero", "%.3f", zero[i]);
            }
            telemetry.addLine("A: zero aici | B: reseteaza min/max");
            telemetry.update();

            lastA = a;
            lastB = b;
            idle();
        }
    }

    // [-180, 180)
    private static double normalize(double degrees) {
        while (degrees >= 180) degrees -= 360;
        while (degrees < -180) degrees += 360;
        return degrees;
    }
}
