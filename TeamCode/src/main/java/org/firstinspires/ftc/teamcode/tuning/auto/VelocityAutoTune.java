package org.firstinspires.ftc.teamcode.tuning.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.util.VoltageHelp;

import java.util.ArrayList;
import java.util.List;

/**
 * Gaseste singur F si P pentru doua motoare cu viteza controlata.
 *   1. verifica encoderele si sensul, la putere mica
 *   2. rampa lenta
 *   3. viteze constante -> volti = kS + kV * viteza
 *   4. treapta -> cat de repede raspunde
 *   5. incearca mai multi P si il pastreaza pe cel care isi revine cel mai bine
 *   6. verifica acelasi P la mai multe viteze, cu F calculat pentru fiecare
 *
 * P e acelasi la orice viteza. F depinde putin de viteza, din cauza frecarii:
 *   F(viteza) = 32767 * (kS + kV * viteza) / (12.5 * viteza)
 * Deci pentru aruncari de la mai multe distante se folosesc kS si kV, nu un F fix.
 * Nu modifica niciun fisier; valorile se copiaza de mana. B opreste oricand.
 */
public abstract class VelocityAutoTune extends LinearOpMode {
    // --- setari ---
    // tensiunea la care se raporteaza F
    private static final double V_REF = 12.5;           // la fel ca in VoltageHelp
    // putere mica pentru verificarea sensului
    private static final double CHECK_POWER = 0.2;
    // rampa urca de la 0 la RAMP_MAX in RAMP_SECONDS
    private static final double RAMP_MAX = 0.85;
    private static final double RAMP_SECONDS = 12;
    // puterile la care masuram viteza constanta
    private static final double[] LEVELS = {0.25, 0.40, 0.55, 0.70, 0.85};
    // ce P incercam, ca parte din P-ul calculat; de la mic la mare
    private static final double[] P_FACTORS = {0.15, 0.3, 0.5, 0.75, 1.0, 1.3};
    // peste atat nu incercam, ca sa nu fie prea agresiv
    private static final double MAX_P = 60;
    // vitezele la care verificam rezultatul, fata de viteza aleasa in INIT
    private static final double[] CHECK_SPEEDS = {0.6, 0.8, 1.0, 1.2};
    // cu bateria slaba, masuratorile ies gresite
    private static final double MIN_BATTERY = 11.8;

    protected DcMotorEx[] motors;
    protected TuneLog log;
    // ultimele citiri, actualizate de sample()
    protected final double[] velocity = new double[2];
    protected double battery;
    // viteza la care vrem sa mearga in meci, ticks/s
    protected double target;
    protected String status = "";
    private final ElapsedTime clock = new ElapsedTime();
    // true = sensurile au fost inversate de om cu Y
    private boolean flipped;

    // --- ce trebuie sa spuna fiecare test (AutoTuneShooter, AutoTuneFeeder) ---
    protected abstract String label();
    protected abstract DcMotorEx[] findMotors();
    protected abstract double defaultTarget();
    protected abstract double maxSafeVelocity();
    /** Pas optional, dupa PIDF. */
    protected void extraPhase() { }

    /** Opreste testul din orice punct; motoarele se opresc in finally. */
    protected static class Abort extends RuntimeException {
        Abort(String message) { super(message); }
    }

    @Override
    public void runOpMode() {
        motors = findMotors();
        target = defaultTarget();
        for (DcMotorEx m : motors) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        applyDirections();
        openLoop(0);

        // INIT: alegi viteza; motoarele stau
        while (opModeInInit()) {
            if (gamepad1.rightBumperWasPressed()) target += 50;
            if (gamepad1.leftBumperWasPressed()) target -= 50;
            target = Range.clip(target, 200, maxSafeVelocity() * 0.85);
            telemetry.addLine("AUTO TUNE " + label() + "  (cam 2 minute)");
            telemetry.addLine("Robotul FIXAT, FARA bile, mainile departe!");
            telemetry.addData("Viteza dorita, LB/RB", "%.0f ticks/s", target);
            telemetry.addData("Baterie", "%.1f V", readBattery());
            telemetry.addLine("B = opreste oricand");
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;

        log = new TuneLog(label(), "faza,timp,baterie,comanda,viteza1,viteza2");
        // textul afisat la final
        List<String> summary = new ArrayList<>();
        clock.reset();
        try {
            if (readBattery() < MIN_BATTERY) {
                throw new Abort("Baterie sub " + MIN_BATTERY + " V. Pune una incarcata.");
            }
            // pasul 1, apoi pasii 2-5, apoi pasul optional
            checkMotors();
            tune(summary);
            openLoop(0);
            extraPhase();
        } catch (Abort e) {
            summary.add("OPRIT: " + e.getMessage());
        } finally {
            openLoop(0);
        }
        // salvam si daca a fost oprit la mijloc, ca sa vedem ce s-a intamplat
        String file = log.save();
        while (opModeIsActive()) {
            for (String s : summary) telemetry.addLine(s);
            if (!status.isEmpty()) telemetry.addLine(status);
            telemetry.addData("Fisier", file);
            telemetry.update();
            idle();
        }
    }

    // ---------------------------------------------------------------- pasul 1
    private void checkMotors() {
        boolean coupled = false;
        // pornim cate un singur motor si ne uitam la amandoua
        for (int i = 0; i < 2; i++) {
            waitForStop();
            motors[i].setPower(CHECK_POWER);
            hold("verificare" + (i + 1), CHECK_POWER, 1.5, false);
            // own = motorul pornit, other = cel oprit
            double own = velocity[i], other = velocity[1 - i];
            motors[i].setPower(0);
            if (Math.abs(own) < 40) {
                throw new Abort("motorul " + (i + 1) + " nu se misca sau nu are encoder.");
            }
            if (own < 0) {
                throw new Abort("encoderul motorului " + (i + 1)
                        + " numara invers. Verifica firele motorului.");
            }
            // daca se misca si cel oprit, sunt legate prin ax sau curea
            if (Math.abs(other) > 0.3 * Math.abs(own)) {
                coupled = true;
                if (other < 0) {
                    throw new Abort("motoarele sunt legate mecanic si trag unul impotriva celuilalt."
                            + " Schimba sensul unuia.");
                }
            }
        }
        log.result("coupled", coupled ? 1 : 0);

        // sensul bun fata de bila il poate vedea doar omul
        while (true) {
            waitForStop();
            openLoop(CHECK_POWER);
            while (true) {
                sample("sens", CHECK_POWER, false);
                telemetry.addLine("Se invart AMANDOUA in sensul bun?");
                telemetry.addLine("A = da, continua   |   Y = nu, inverseaza-le   |   B = stop");
                telemetry.update();
                if (gamepad1.aWasPressed()) {
                    openLoop(0);
                    log.result("reverse1", isReversed(0) ? 1 : 0);
                    return;
                }
                // Y iese din bucla de afisare, inverseaza sensurile si porneste din nou
                if (gamepad1.yWasPressed()) break;
            }
            waitForStop();
            flipped = !flipped;
            applyDirections();
        }
    }

    // ------------------------------------------------------------- pasii 2..5
    private void tune(List<String> summary) {
        // rampa
        // pasul 2: rampa. Nu intra in calcul, ramane in CSV pentru verificare
        waitForStop();
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < RAMP_SECONDS) {
            double power = RAMP_MAX * t.seconds() / RAMP_SECONDS;
            openLoop(power);
            sample("rampa", power, true);
            if (slowest() > maxSafeVelocity() * 0.9) break;
        }

        // viteze constante, de sus in jos, ca sa nu asteptam oprirea
        // pasul 3
        int n = 0;
        double[] volts = new double[LEVELS.length];
        double[][] speeds = new double[2][LEVELS.length];
        for (int k = LEVELS.length - 1; k >= 0; k--) {
            openLoop(LEVELS[k]);
            // 3 s sa se aseze viteza, apoi media pe 1 s
            hold("asezare", LEVELS[k], 3.0, true);
            double[] mean = hold("constant", LEVELS[k], 1.0, true);
            if (Math.min(mean[0], mean[1]) < 40) continue;
            // volti pe motor = putere * tensiunea bateriei
            volts[n] = LEVELS[k] * mean[2];
            speeds[0][n] = mean[0];
            speeds[1][n] = mean[1];
            n++;
        }
        if (n < 3) throw new Abort("prea putine viteze masurate.");

        // fiecare motor separat, ca sa vedem daca difera
        double[] f = new double[2];
        double worstFit = 1;
        double needed = 0;
        // media celor doua motoare
        double kS = 0, kV = 0;
        for (int i = 0; i < 2; i++) {
            // fit[0] = kS (voltii pierduti in frecare), fit[1] = kV (volti pe tick/s)
            double[] fit = TuneLog.line(speeds[i], volts, n);
            double voltsAtTarget = fit[0] + fit[1] * target;
            needed = Math.max(needed, voltsAtTarget);
            // hub-ul lucreaza cu putere intre -32767 si 32767, de aici 32767
            // F = puterea necesara la viteza dorita, impartita la viteza
            f[i] = 32767.0 * voltsAtTarget / V_REF / target;
            worstFit = Math.min(worstFit, fit[2]);
            kS += fit[0] / 2;
            kV += fit[1] / 2;
            log.result("kS" + (i + 1), fit[0]);
            log.result("kV" + (i + 1), fit[1]);
            log.result("F" + (i + 1), f[i]);
        }
        // acelasi F pentru ambele motoare, deci folosim media
        double feed = feedFor(kS, kV, target);
        log.result("kS", kS);
        log.result("kV", kV);
        // fara rezerva de tensiune, motorul nu mai are cu ce sa-si revina dupa o bila
        if (needed > 0.9 * V_REF) {
            throw new Abort("viteza dorita cere aproape toata bateria. Alege una mai mica.");
        }

        // treapta: timpul de raspuns, din momentele de 28% si 63%
        // pasul 4
        waitForStop();
        double stepPower = Range.clip(needed / readBattery(), 0.2, 0.85);
        openLoop(stepPower);
        List<double[]> curve = new ArrayList<>();
        t.reset();
        while (t.seconds() < 5) {
            sample("treapta", stepPower, true);
            curve.add(new double[]{t.seconds(), average()});
        }
        // viteza la care s-a oprit din crescut (ultima jumatate de secunda)
        double end = 0;
        int last = 0;
        for (double[] c : curve) if (c[0] > 4.5) { end += c[1]; last++; }
        end /= Math.max(1, last);
        double t28 = crossing(curve, 0.283 * end), t63 = crossing(curve, 0.632 * end);
        // tau = cat de lent e motorul, delay = dupa cat timp incepe sa raspunda
        double tau = Math.max(0.05, 1.5 * (t63 - t28));
        double delay = Range.clip(t63 - tau, 0.04, 0.3);
        log.result("tau", tau);
        log.result("delay", delay);

        // P de pornire din model, apoi verificat pe motorul real
        // pasul 5
        // regula SIMC: motor lent -> P mai mare, intarziere mare -> P mai mic
        double base = feed * tau / (2 * delay);
        VoltageHelp help = new VoltageHelp(hardwareMap);
        double bestCost = Double.MAX_VALUE;
        List<double[]> tried = new ArrayList<>();       // {P, cost}
        List<double[]> quality = new ArrayList<>();
        for (double factor : P_FACTORS) {
            double p = Math.min(MAX_P, base * factor);
            double[] q = tryP(p, feed, help);
            // cost mic = isi revine repede, fara depasire peste 3% si fara oscilatie peste 1%
            double cost = q[0] + 2 * Math.max(0, q[1] - 0.03) + 5 * Math.max(0, q[2] - 0.01);
            log.row("P", p, q[0], q[1], q[2], cost);
            tried.add(new double[]{p, cost});
            quality.add(q);
            bestCost = Math.min(bestCost, cost);
            if (q[1] > 0.15 || q[2] > 0.04 || p >= MAX_P) break;   // a inceput sa oscileze
        }
        // cel mai mic P aproape la fel de bun: mai linistit pe robotul real
        int pick = 0;
        while (tried.get(pick)[1] > bestCost * 1.2) pick++;
        double bestP = tried.get(pick)[0];
        double[] best = quality.get(pick);
        log.result("P", bestP);
        log.result("F", feed);
        log.result("target", target);

        summary.add(String.format("P = %.2f   kS = %.4f   kV = %.6f   (I = 0, D = 0)", bestP, kS, kV));
        summary.add(String.format("F = %.2f doar la %.0f ticks/s", feed, target));

        // pasul 6: acelasi P, alt F la fiecare viteza
        for (double part : CHECK_SPEEDS) {
            double speed = target * part;
            // sarim peste vitezele la care motorul nu mai are rezerva de tensiune
            if (kS + kV * speed > 0.9 * V_REF || speed > maxSafeVelocity() * 0.9) continue;
            double f2 = feedFor(kS, kV, speed);
            closedLoop("verificare_viteza", bestP, f2, help, speed, 2.5, null);
            List<double[]> now = new ArrayList<>();
            closedLoop("verificare_viteza", bestP, f2, help, speed, 1.0, now);
            double sum = 0;
            for (double[] s : now) sum += s[1];
            double off = sum / now.size() / speed - 1;
            log.row("viteza", speed, f2, off);
            summary.add(String.format("  %.0f ticks/s: F %.2f, eroare %.1f%%", speed, f2, off * 100));
        }
        summary.add(String.format("Eroare %.1f%%, oscilatie %.1f%%, depasire %.1f%%",
                best[3] * 100, best[2] * 100, best[1] * 100));
        summary.add(String.format("Revenire de la 85%%: %.2f s", best[4]));
        summary.add(String.format("Motor 1 = %s, motor 2 = %s",
                isReversed(0) ? "REVERSE" : "FORWARD", isReversed(1) ? "REVERSE" : "FORWARD"));
        if (worstFit < 0.98) summary.add("ATENTIE: masuratori imprastiate, repeta testul.");
        // diferenta mare intre motoare = frecare, curea prea stransa sau motor slabit
        double difference = Math.abs(f[0] - f[1]) / feed;
        if (difference > 0.05) {
            summary.add(String.format("ATENTIE: motoarele difera cu %.0f%% (F %.2f / %.2f)."
                    + " Verifica frecarea.", difference * 100, f[0], f[1]));
        }
    }

    /** F pentru o viteza anume; aceeasi formula se poate pune in Shooter.java. */
    static double feedFor(double kS, double kV, double speed) {
        return 32767.0 * (kS + kV * speed) / (V_REF * speed);
    }

    /** {eroare adunata la revenire, depasire, oscilatie, eroare medie, timp de revenire} */
    private double[] tryP(double p, double feed, VoltageHelp help) {
        // RUN_USING_ENCODER = PIDF-ul din hub, acelasi ca in Shooter.java
        for (DcMotorEx m : motors) m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        closedLoop("p_pornire", p, feed, help, target, 3.5, null);
        List<double[]> steady = new ArrayList<>();
        // cat de stabila e viteza
        closedLoop("p_constant", p, feed, help, target, 1.5, steady);

        // cadere de viteza, ca atunci cand trece o bila
        ElapsedTime t = new ElapsedTime();
        while (average() > 0.86 * target && t.seconds() < 2) {
            closedLoop("p_cadere", p, feed, help, 0.8 * target, 0.03, null);
        }
        // cat de repede revine la viteza dorita
        List<double[]> back = new ArrayList<>();
        closedLoop("p_revenire", p, feed, help, target, 2.0, back);

        double sum = 0, squares = 0;
        for (double[] s : steady) sum += s[1];
        double mean = sum / steady.size();
        for (double[] s : steady) squares += (s[1] - mean) * (s[1] - mean);

        // error = aria dintre viteza dorita si cea reala; recovered = ultimul moment in afara de 3%
        double error = 0, peak = 0, recovered = 0, before = 0;
        for (double[] s : back) {
            error += Math.abs(target - s[1]) / target * (s[0] - before);
            before = s[0];
            peak = Math.max(peak, s[1]);
            if (Math.abs(target - s[1]) > 0.03 * target) recovered = s[0];
        }
        return new double[]{error, Math.max(0, peak / target - 1),
                Math.sqrt(squares / steady.size()) / target, mean / target - 1, recovered};
    }

    /** Tine motoarele la viteza "speed" cu PIDF, un numar de secunde; out = citirile (sau null). */
    private void closedLoop(String phase, double p, double feed, VoltageHelp help,
                            double speed, double seconds, List<double[]> out) {
        // F corectat dupa baterie, la fel ca in Shooter.java
        PIDFCoefficients pidf = new PIDFCoefficients(p, 0, 0, help.getCompensatedF(feed));
        for (DcMotorEx m : motors) {
            m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            m.setVelocity(speed);
        }
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < seconds) {
            sample(phase, speed, true);
            if (out != null) out.add(new double[]{t.seconds(), average()});
        }
    }

    // ------------------------------------------------------------------ comune
    /** Putere directa, fara PIDF. openLoop(0) = opreste. */
    protected void openLoop(double power) {
        for (DcMotorEx m : motors) {
            if (m.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            m.setPower(power);
        }
    }

    /** Mediile pe durata data: {viteza1, viteza2, baterie}. */
    protected double[] hold(String phase, double command, double seconds, boolean moving) {
        double[] sum = new double[3];
        int n = 0;
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < seconds || n == 0) {
            sample(phase, command, moving);
            sum[0] += velocity[0];
            sum[1] += velocity[1];
            sum[2] += battery;
            n++;
        }
        for (int i = 0; i < 3; i++) sum[i] /= n;
        return sum;
    }

    /** O citire + protectiile. */
    protected void sample(String phase, double command, boolean moving) {
        // orice problema arunca Abort: runOpMode opreste motoarele si salveaza datele
        if (!opModeIsActive()) throw new Abort("oprit din Driver Hub");
        if (gamepad1.b) throw new Abort("butonul B");
        for (int i = 0; i < 2; i++) velocity[i] = motors[i].getVelocity();
        battery = readBattery();
        log.row(phase, clock.seconds(), battery, command, velocity[0], velocity[1]);
        if (Math.max(Math.abs(velocity[0]), Math.abs(velocity[1])) > maxSafeVelocity()) {
            throw new Abort("viteza peste limita de siguranta.");
        }
        if (moving && Math.min(velocity[0], velocity[1]) < -200) {
            throw new Abort("un motor se invarte invers.");
        }
        telemetry.addData("Faza", phase);
        telemetry.addData("Viteze", "%.0f / %.0f", velocity[0], velocity[1]);
        telemetry.addLine("B = stop");
        if (!phase.equals("sens")) telemetry.update();
        // mic, ca sa avem multe citiri
        sleep(5);
    }

    /** Opreste motoarele si asteapta sa se opreasca singure, cel mult 12 s. */
    protected void waitForStop() {
        openLoop(0);
        ElapsedTime t = new ElapsedTime();
        do {
            sample("oprire", 0, false);
        } while (t.seconds() < 0.3 || (t.seconds() < 12
                && Math.max(Math.abs(velocity[0]), Math.abs(velocity[1])) > 20));
    }

    private double average() { return (velocity[0] + velocity[1]) / 2; }

    private double slowest() { return Math.min(velocity[0], velocity[1]); }

    /** Momentul in care curba trece de "level", calculat intre doua citiri. */
    private static double crossing(List<double[]> curve, double level) {
        double[] before = {0, 0};
        for (double[] c : curve) {
            if (c[1] >= level) {
                double span = c[1] - before[1];
                return span <= 0 ? c[0] : before[0] + (c[0] - before[0]) * (level - before[1]) / span;
            }
            before = c;
        }
        return before[0];
    }

    private double readBattery() {
        // cea mai mica citire dintre hub-uri, ca in VoltageHelp
        double min = Double.MAX_VALUE;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double v = s.getVoltage();
            if (v > 1) min = Math.min(min, v);
        }
        return min == Double.MAX_VALUE ? V_REF : min;
    }

    // motoarele sunt montate fata in fata, deci au mereu sensuri opuse
    private boolean isReversed(int i) { return (i == 0) != flipped; }

    private void applyDirections() {
        for (int i = 0; i < 2; i++) {
            motors[i].setDirection(isReversed(i)
                    ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        }
    }
}
