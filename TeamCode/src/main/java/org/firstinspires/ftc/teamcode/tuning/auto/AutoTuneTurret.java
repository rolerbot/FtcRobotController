package org.firstinspires.ftc.teamcode.tuning.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;

/**
 * Calibreaza turela (doua servo-uri Axon) folosind firul Analog Output.
 * Tu arati limitele si centrul, el masoara: grade pe pozitie, joc, intarziere, viteza.
 * Are nevoie de cel putin unul dintre analogRight / analogLeft in configuratie.
 *
 * Cum se foloseste:
 *   1. ATENTIE: la Start turela merge direct la pozitia scrisa pe ecran (0.69)
 *   2. joystick drept / DPAD: du turela la limita din stanga, apoi A;
 *      la fel pentru limita din dreapta si pentru drept inainte
 *   3. masoara singur toata cursa, dus si intors
 *   4. masori cu raportorul, pui gradele cu DPAD / LB / RB, apoi X = stanga sau Y = dreapta
 *   B opreste oricand si taie semnalul la servo-uri.
 *
 * Valorile de pe ecran au aceleasi nume ca in TurretAlignment.java.
 * 1.0 / numar negativ e corect: inseamna ca pozitia creste spre dreapta.
 */
@TeleOp(name = "Auto Tune Turret", group = "Auto Tune")
public class AutoTuneTurret extends LinearOpMode {
    // numele din configuratie, tip "Analog Input"; ajunge si unul singur
    private static final String[] ANALOG = {"analogRight", "analogLeft"};
    private static final double FULL_VOLTS = 3.3;       // volti la 360 de grade
    private static final double START_DEFAULT = 0.69;   // centrul din TurretServoTune
    private static final double JOG_SPEED = 0.05;       // pozitie pe secunda, cu mana
    private static final double SLEW_SPEED = 0.12;      // pozitie pe secunda, automat
    private static final double MARGIN = 0.01;          // cat ramane pana la limite
    private static final int POINTS = 13;
    private static final double STEP_DEGREES = 20;

    private ServoImplEx right, left;
    private final AnalogInput[] inputs = new AnalogInput[2];
    // ultima citire bruta, ca sa vedem saltul 360 -> 0
    private final double[] lastRaw = new double[2];
    private final double[] angle = new double[2];       // grade servo, fara salt la 360
    // position = ultima valoare trimisa la ambele servo-uri
    private double position, basePosition;
    private final double[] baseAngle = new double[2];
    // protectia porneste dupa ce turela a ajuns la pozitia de start
    private boolean guard;
    private TuneLog log;
    private final ElapsedTime clock = new ElapsedTime();

    private static class Abort extends RuntimeException {
        Abort(String message) { super(message); }
    }

    @Override
    public void runOpMode() {
        right = hardwareMap.get(ServoImplEx.class, "servoRight");
        left = hardwareMap.get(ServoImplEx.class, "servoLeft");
        for (int i = 0; i < 2; i++) inputs[i] = hardwareMap.tryGet(AnalogInput.class, ANALOG[i]);

        // X schimba semnalul; aceeasi pozitie inseamna alt unghi la 600-2400 si 500-2500
        boolean fullRange = false;
        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) fullRange = !fullRange;
            // acelasi unghi de start in ambele cazuri
            position = fullRange ? 0.5 + (START_DEFAULT - 0.5) * 0.9 : START_DEFAULT;
            telemetry.addLine("AUTO TUNE TURELA");
            for (int i = 0; i < 2; i++) {
                telemetry.addData(ANALOG[i], inputs[i] == null ? "LIPSESTE" : "ok");
            }
            telemetry.addData("X: semnal", fullRange ? "500-2500 us" : "600-2400 us (ca in TurretAlignment)");
            telemetry.addData("La Start merge la", "%.3f", position);
            telemetry.addLine("Mainile departe! B = opreste oricand");
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;

        log = new TuneLog("turret", "faza,timp,pozitie,unghi1,unghi2");
        List<String> summary = new ArrayList<>();
        try {
            if (inputs[0] == null && inputs[1] == null) {
                throw new Abort("fara firul analog nu pot masura. Leaga-l si adauga-l in configuratie.");
            }
            PwmControl.PwmRange range = fullRange ? new PwmControl.PwmRange(500, 2500)
                    : new PwmControl.PwmRange(600, 2400);
            right.setPwmRange(range);
            left.setPwmRange(range);
            calibrate(summary, fullRange);
        } catch (Abort e) {
            summary.add("OPRIT: " + e.getMessage());
            // fara semnal, servo-urile nu mai trag
            right.setPwmDisable();
            left.setPwmDisable();
        }
        String file = log.save();
        while (opModeIsActive()) {
            for (String s : summary) telemetry.addLine(s);
            telemetry.addData("Fisier", file);
            telemetry.update();
            idle();
        }
    }

    private void calibrate(List<String> summary, boolean fullRange) {
        // prima miscare: servo-ul merge singur la pozitia de start
        send(position);
        settle("pornire", 2.0);
        startGuard();

        // omul arata limitele, ca testul sa nu poata trece de ele
        double low = teach("limita din STANGA"), high = teach("limita din DREAPTA");
        // nu conteaza care limita are pozitia mai mare
        if (low > high) {
            double swap = low;
            low = high;
            high = swap;
        }
        double center = teach("DREPT INAINTE");
        // ne oprim putin inainte de limitele aratate
        low += MARGIN;
        high -= MARGIN;
        if (high - low < 0.08) throw new Abort("limitele sunt prea apropiate.");
        if (center < low || center > high) throw new Abort("centrul nu e intre limite.");

        // prin toata cursa, dus si intors
        double[] x = new double[POINTS];
        double[][] up = new double[2][POINTS], down = new double[2][POINTS];
        for (int k = 0; k < POINTS; k++) {
            x[k] = low + (high - low) * k / (POINTS - 1);
            double[] a = measureAt(x[k], "dus");
            up[0][k] = a[0];
            up[1][k] = a[1];
        }
        for (int k = POINTS - 1; k >= 0; k--) {
            double[] a = measureAt(x[k], "intors");
            down[0][k] = a[0];
            down[1][k] = a[1];
        }

        // play = jocul (diferenta dus / intors), bend = cat se abate de la o linie dreapta
        double[] slope = new double[2];
        double play = 0, bend = 0, total = 0;
        int used = 0;
        for (int i = 0; i < 2; i++) {
            if (inputs[i] == null) continue;
            double[] mean = new double[POINTS];
            double gap = 0;
            for (int k = 0; k < POINTS; k++) {
                mean[k] = (up[i][k] + down[i][k]) / 2;
                gap += Math.abs(up[i][k] - down[i][k]) / POINTS;
            }
            // panta dreptei = grade pentru o cursa intreaga 0..1
            double[] fit = TuneLog.line(x, mean, POINTS);
            slope[i] = fit[1];
            for (int k = 0; k < POINTS; k++) {
                bend = Math.max(bend, Math.abs(mean[k] - fit[0] - fit[1] * x[k]));
            }
            play = Math.max(play, gap);
            total += Math.abs(fit[1]);
            used++;
            log.result("degPerUnit_" + ANALOG[i], fit[1]);
        }
        // media celor doua servo-uri
        double perUnit = total / used;
        if (perUnit < 60) throw new Abort("unghiul citit aproape nu se schimba. Verifica firul analog.");

        // treapta scurta in jurul centrului
        double half = Math.min(STEP_DEGREES / perUnit, Math.min(center - low, high - center));
        double[] step = half * perUnit < 5 ? null : stepResponse(center - half, center + half);

        // scara reala, cu raportorul: 3.3 V = 360 de grade e o presupunere
        slewTo(center);
        // mergem in partea unde e mai mult loc, cel mult 45 de grade
        boolean toHigh = high - center > center - low;
        double span = Math.min(45 / perUnit, toHigh ? high - center : center - low);
        double predicted = span * perUnit;
        slewTo(toHigh ? center + span : center - span);
        double measured = Math.round(predicted);
        while (true) {
            sample("raportor");
            if (gamepad1.dpadUpWasPressed()) measured += 1;
            if (gamepad1.dpadDownWasPressed()) measured -= 1;
            if (gamepad1.rightBumperWasPressed()) measured += 0.1;
            if (gamepad1.leftBumperWasPressed()) measured -= 0.1;
            measured = Math.max(1, measured);
            telemetry.addLine("Masoara cu raportorul cat s-a rotit TURELA fata de drept inainte.");
            telemetry.addData("Grade, DPAD 1 / LB RB 0.1", "%.1f", measured);
            telemetry.addLine("X = s-a rotit spre STANGA (privit de sus)  |  Y = spre DREAPTA");
            telemetry.update();
            boolean toLeft = gamepad1.xWasPressed();
            if (toLeft || gamepad1.yWasPressed()) {
                // scale = unghiul real / unghiul citit de pe fir
                double scale = measured / predicted;
                // unghi pozitiv = spre stanga, ca in Pedro
                double sign = toLeft == toHigh ? 1 : -1;
                finish(summary, fullRange, center, low, high, perUnit * scale * sign,
                        scale, play * scale, bend * scale, slope, step);
                slewTo(center);
                return;
            }
        }
    }

    /** Pregateste textul final, cu numele exact ca in TurretAlignment. */
    private void finish(List<String> out, boolean fullRange, double center, double low, double high,
                        double degrees, double scale, double play, double bend,
                        double[] slope, double[] step) {
        // limitele in grade, fata de drept inainte
        double a = (low - center) * degrees, b = (high - center) * degrees;
        log.result("center", center);
        log.result("min", low);
        log.result("max", high);
        log.result("perDegree", 1 / degrees);
        log.result("scale", scale);
        log.result("play", play);
        log.result("fullRange", fullRange ? 1 : 0);
        out.add("Pentru TurretAlignment:");
        out.add(String.format("RightCenter = LeftCenter = %.4f", center));
        out.add(String.format("RightPerDegree = LeftPerDegree = 1.0 / %.2f", degrees));
        out.add(String.format("MinServoPosition = %.4f   MaxServoPosition = %.4f", low, high));
        out.add(String.format("MinTuretAngle = %.1f   MaxTuretAngle = %.1f",
                Math.min(a, b), Math.max(a, b)));
        out.add(String.format("Joc %.1f grade, abatere maxima %.1f grade", play, bend));
        if (step != null) {
            log.result("delay", step[0]);
            log.result("speed", step[1] * scale);
            out.add(String.format("Intarziere %.0f ms, viteza %.0f grade/s, asezare %.2f s",
                    step[0] * 1000, step[1] * scale, step[2]));
        }
        if (fullRange) out.add("Valorile cer setPwmRange(500, 2500) si in TurretAlignment!");
        if (Math.abs(scale - 1) > 0.05) {
            out.add(String.format("Raportorul difera de fir cu %.0f%%: am folosit raportorul.",
                    (scale - 1) * 100));
        }
        if (inputs[0] != null && inputs[1] != null
                && Math.abs(Math.abs(slope[0]) - Math.abs(slope[1])) > 0.03 * Math.abs(slope[0])) {
            out.add("ATENTIE: servo-urile au curse diferite. Pune acelasi L si R la ambele.");
        }
    }

    /** Omul misca turela si confirma cu A. */
    private double teach(String what) {
        ElapsedTime dt = new ElapsedTime();
        while (true) {
            // timpul dintre doua bucle, ca viteza sa nu depinda de cat de rapid e codul
            double seconds = Math.min(0.1, dt.seconds());
            dt.reset();
            double stick = gamepad1.right_stick_x;
            if (Math.abs(stick) > 0.15) position += stick * JOG_SPEED * seconds;
            if (gamepad1.dpadRightWasPressed()) position += 0.002;
            if (gamepad1.dpadLeftWasPressed()) position -= 0.002;
            position = Range.clip(position, 0, 1);
            send(position);
            sample("invatare");
            telemetry.addLine("Du turela la: " + what);
            telemetry.addLine("joystick drept = misca, DPAD stanga/dreapta = fin, A = confirma, B = stop");
            telemetry.addData("Pozitie", "%.4f", position);
            telemetry.update();
            if (gamepad1.aWasPressed()) return position;
        }
    }

    /** Merge la pozitie, asteapta 0.7 s si face media a 40 de citiri: {unghi1, unghi2}. */
    private double[] measureAt(double goal, String phase) {
        slewTo(goal);
        settle(phase, 0.7);
        double[] sum = new double[2];
        int n = 40;
        for (int k = 0; k < n; k++) {
            sample(phase);
            sum[0] += angle[0] / n;
            sum[1] += angle[1] / n;
        }
        return sum;
    }

    /** {intarziere s, viteza grade/s, asezare s} */
    private double[] stepResponse(double from, double to) {
        // ajunge un singur fir pentru masurarea timpului
        int i = inputs[0] != null ? 0 : 1;
        double start = measureAt(from, "inainte_treapta")[i];
        List<double[]> curve = new ArrayList<>();
        ElapsedTime t = new ElapsedTime();
        // aici trimitem direct, nu incet: vrem viteza reala a servo-ului
        send(to);
        while (t.seconds() < 1.5) {
            sample("treapta");
            curve.add(new double[]{t.seconds(), angle[i]});
        }
        double end = 0;
        int n = 0;
        for (double[] c : curve) if (c[0] > 1.2) { end += c[1]; n++; }
        end /= Math.max(1, n);
        // momentele in care a facut 5%, 10% si 90% din drum
        double move = Math.abs(end - start);
        double t5 = 0, t10 = 0, t90 = 0, settled = 0;
        for (double[] c : curve) {
            double done = Math.abs(c[1] - start) / move;
            if (t5 == 0 && done > 0.05) t5 = c[0];
            if (t10 == 0 && done > 0.1) t10 = c[0];
            if (t90 == 0 && done > 0.9) t90 = c[0];
            if (Math.abs(c[1] - end) > 1.0) settled = c[0];
        }
        return new double[]{t5, 0.8 * move / Math.max(0.01, t90 - t10), settled};
    }

    /** Merge incet pana la pozitie, ca turela sa nu smuceasca. */
    private void slewTo(double goal) {
        ElapsedTime dt = new ElapsedTime();
        while (Math.abs(goal - position) > 1e-6) {
            double most = SLEW_SPEED * Math.min(0.1, dt.seconds());
            dt.reset();
            send(position + Range.clip(goal - position, -most, most));
            sample("mers");
        }
    }

    /** Asteapta, dar continua sa citeasca si sa verifice. */
    private void settle(String phase, double seconds) {
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < seconds) sample(phase);
    }

    /** Aceeasi pozitie la ambele, pentru ca misca aceeasi turela. */
    private void send(double value) {
        position = Range.clip(value, 0, 1);
        right.setPosition(position);
        left.setPosition(position);
    }

    private void startGuard() {
        basePosition = position;
        baseAngle[0] = angle[0];
        baseAngle[1] = angle[1];
        guard = true;
    }

    /** O citire a unghiurilor + protectiile. */
    private void sample(String phase) {
        if (!opModeIsActive()) throw new Abort("oprit din Driver Hub");
        if (gamepad1.b) throw new Abort("butonul B");
        for (int i = 0; i < 2; i++) {
            if (inputs[i] == null) continue;
            double raw = inputs[i].getVoltage() / FULL_VOLTS * 360;
            double change = raw - lastRaw[i];
            // o schimbare de peste 180 intre doua citiri inseamna ca a trecut peste 0 / 360
            while (change >= 180) change -= 360;
            while (change < -180) change += 360;
            angle[i] += change;
            lastRaw[i] = raw;
        }
        log.row(phase, clock.seconds(), position, angle[0], angle[1]);
        if (guard) checkGuard();
        if (phase.equals("dus") || phase.equals("intors") || phase.equals("treapta")) {
            telemetry.addData("Masor", phase);
            telemetry.addData("Pozitie / unghi", "%.3f / %.1f / %.1f", position, angle[0], angle[1]);
            telemetry.addLine("B = stop");
            telemetry.update();
        }
        sleep(4);
    }

    /** Opreste daca un servo se da peste cap sau trag diferit. */
    private void checkGuard() {
        double[] moved = {Math.abs(angle[0] - baseAngle[0]), Math.abs(angle[1] - baseAngle[1])};
        // cat ar fi putut sa se miste cel mult, plus 60 de grade rezerva
        double most = 360 * Math.abs(position - basePosition) + 60;
        for (int i = 0; i < 2; i++) {
            if (inputs[i] != null && moved[i] > most) {
                throw new Abort(ANALOG[i] + ": servo-ul a pornit in partea gresita.");
            }
        }
        if (inputs[0] != null && inputs[1] != null && Math.abs(moved[0] - moved[1]) > 25) {
            throw new Abort("cele doua servo-uri nu mai merg la fel.");
        }
    }
}
