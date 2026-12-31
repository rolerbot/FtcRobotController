package org.firstinspires.ftc.teamcode.tuning.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.util.VoltageHelp;

import java.util.ArrayList;
import java.util.List;

/**
 * Tabel distanta -> viteza + hood, din aruncari reale.
 * El propune viteza, tu tragi si spui SCURT / LUNG / BUN, iar el injumatateste intervalul.
 * Ruleaza intai Auto Tune Shooter: P, kS, kV si sensul motoarelor se iau de acolo.
 *
 * Cum se foloseste:
 *   1. pune robotul la o distanta masurata cu ruleta si alege-o cu DPAD stanga / dreapta
 *   2. LT aduna bile, RT trage (doar cand scrie GATA)
 *   3. DPAD jos = a cazut SCURT, DPAD sus = a trecut LUNG, A = BUN
 *   4. dupa 3 bune la rand se salveaza; muta robotul si schimba distanta
 *   5. BACK = gata, opreste motoarele si salveaza tabelul
 * LB / RB schimba hood-ul, daca nu ajunge din viteza.
 * La Start shooterul PORNESTE singur!
 */
@TeleOp(name = "Auto Tune Shot Table", group = "Auto Tune")
public class AutoTuneShotTable extends LinearOpMode {
    // intervalul in care cautam viteza, ticks/s
    private static final double MIN_SPEED = 700, MAX_SPEED = 2300;
    private static final double TRAP_CLOSED = 0.0, TRAP_OPEN = 0.5, TRAP_SECONDS = 0.2; // ca in Shooter
    private static final double FEED_POWER = 0.3;                                       // ca in Intake
    // cate aruncari bune la rand ca sa salvam distanta
    private static final int HITS_NEEDED = 3;

    @Override
    public void runOpMode() {
        DcMotorEx[] shooter = {hardwareMap.get(DcMotorEx.class, "shooter1"),
                hardwareMap.get(DcMotorEx.class, "shooter2")};
        boolean feeder = hardwareMap.tryGet(DcMotorEx.class, "feeder") != null;
        DcMotorEx[] feed = {hardwareMap.get(DcMotorEx.class, feeder ? "feeder" : "MotorIntake"),
                hardwareMap.get(DcMotorEx.class, feeder ? "feeder2" : "MotorIntake2")};
        Servo hoodLeft = hardwareMap.get(Servo.class, "hoodLeft");
        Servo hoodRight = hardwareMap.get(Servo.class, "hoodRight");
        Servo trap = hardwareMap.get(Servo.class, "trapa");

        // valorile gasite de Auto Tune Shooter; -1 = nu a fost rulat
        double p = TuneLog.read("shooter.P", -1), kV = TuneLog.read("shooter.kV", -1);
        double kS = TuneLog.read("shooter.kS", 0);
        boolean tuned = p > 0 && kV > 0;
        setDirections(shooter, TuneLog.read("shooter.reverse1", 1) > 0.5);
        setDirections(feed, TuneLog.read("feeder.reverse1", 1) > 0.5);
        for (DcMotorEx m : shooter) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        for (DcMotorEx m : feed) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine(tuned ? String.format("P %.2f, kS %.3f, kV %.5f din Auto Tune Shooter", p, kS, kV)
                : "RULEAZA INTAI Auto Tune Shooter!");
        telemetry.addLine("La Start hood-ul merge la 0.5 si shooterul porneste.");
        telemetry.update();
        waitForStart();
        if (!tuned || isStopRequested()) return;

        VoltageHelp help = new VoltageHelp(hardwareMap);
        TuneLog log = new TuneLog("shots", "faza,distanta,viteza,hood,viteza_reala");
        List<double[]> table = new ArrayList<>();
        ElapsedTime trapTimer = new ElapsedTime(), pidfTimer = new ElapsedTime();
        double distance = 1.0, hood = 0.5;
        // low = sigur prea incet, high = sigur prea repede; incercam mijlocul
        double low = MIN_SPEED, high = MAX_SPEED, speed = (low + high) / 2;
        int hits = 0;
        boolean open = false;
        setPidf(shooter, p, VelocityAutoTune.feedFor(kS, kV, speed), help);
        trap.setPosition(TRAP_CLOSED);

        while (opModeIsActive() && !gamepad1.back) {
            // distanta sau hood nou -> cautarea incepe de la capat
            boolean restart = false;
            if (gamepad1.dpadRightWasPressed()) { distance += 0.1; restart = true; }
            if (gamepad1.dpadLeftWasPressed()) { distance = Math.max(0.1, distance - 0.1); restart = true; }
            if (gamepad1.rightBumperWasPressed()) { hood += 0.01; restart = true; }
            if (gamepad1.leftBumperWasPressed()) { hood -= 0.01; restart = true; }
            hood = Range.clip(hood, 0, 1);
            if (restart) {
                low = MIN_SPEED;
                high = MAX_SPEED;
                hits = 0;
            }

            // viteza masurata
            double real = (shooter[0].getVelocity() + shooter[1].getVelocity()) / 2;
            boolean small = gamepad1.dpadDownWasPressed(), big = gamepad1.dpadUpWasPressed();
            if (small || big) {
                log.row(small ? "scurt" : "lung", distance, speed, hood, real);
                // dupa cateva aruncari bune, corectia e mica, nu de la capat
                if (hits > 0) {
                    low = Math.max(MIN_SPEED, speed - 60);
                    high = Math.min(MAX_SPEED, speed + 60);
                }
                // scurt -> trebuie mai repede, lung -> trebuie mai incet
                if (small) low = speed; else high = speed;
                hits = 0;
                restart = true;
            }
            if (restart) speed = (low + high) / 2;
            if (gamepad1.aWasPressed()) {
                log.row("bun", distance, speed, hood, real);
                if (++hits == HITS_NEEDED) {
                    final double d = distance;
                    // daca distanta exista deja, o inlocuim
                    table.removeIf(r -> Math.abs(r[0] - d) < 0.05);
                    table.add(new double[]{distance, speed, hood});
                }
            }

            // tragem doar cand viteza e la cel mult 3% de cea dorita
            boolean ready = Math.abs(real - speed) < 0.03 * speed;
            boolean shoot = gamepad1.right_trigger > 0.1;
            if (shoot && !open && ready) {
                open = true;
                trap.setPosition(TRAP_OPEN);
                trapTimer.reset();
            } else if (!shoot && open) {
                open = false;
                trap.setPosition(TRAP_CLOSED);
            }
            // bilele pornesc abia dupa ce s-a deschis trapa; LT aduna bile cand nu tragem
            double power = open && trapTimer.seconds() > TRAP_SECONDS ? FEED_POWER
                    : !shoot && gamepad1.left_trigger > 0.1 ? FEED_POWER : 0;
            for (DcMotorEx m : feed) m.setPower(power);
            hoodLeft.setPosition(hood);
            hoodRight.setPosition(hood);
            if (pidfTimer.seconds() > 0.1) {
                // F se schimba odata cu viteza incercata
                setPidf(shooter, p, VelocityAutoTune.feedFor(kS, kV, speed), help);
                pidfTimer.reset();
            }
            for (DcMotorEx m : shooter) m.setVelocity(speed);

            telemetry.addData("Distanta, DPAD st/dr", "%.1f m", distance);
            telemetry.addData("Hood, LB/RB", "%.2f", hood);
            telemetry.addData("Viteza", "%.0f (real %.0f) %s", speed, real, ready ? "GATA" : "...");
            telemetry.addData("Bune la rand", "%d din %d%s", hits, HITS_NEEDED,
                    hits >= HITS_NEEDED ? "  SALVAT, schimba distanta" : "");
            if (high - low < 15) telemetry.addLine("Nu merge din viteza: schimba hood-ul.");
            telemetry.addLine("RT trage | LT intake | DPAD jos = SCURT, sus = LUNG | A = BUN | BACK = gata");
            for (double[] r : table) {
                telemetry.addLine(String.format("  %.1f m -> %.0f ticks/s, hood %.2f", r[0], r[1], r[2]));
            }
            telemetry.update();
        }

        for (DcMotorEx m : shooter) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0);
        }
        for (DcMotorEx m : feed) m.setPower(0);
        // la final salvam tabelul
        for (double[] r : table) {
            log.result(String.format(java.util.Locale.US, "speed_%.1f", r[0]), r[1]);
            log.result(String.format(java.util.Locale.US, "hood_%.1f", r[0]), r[2]);
        }
        String file = log.save();
        while (opModeIsActive()) {
            for (double[] r : table) {
                telemetry.addLine(String.format("%.1f m -> %.0f ticks/s, hood %.2f", r[0], r[1], r[2]));
            }
            telemetry.addData("Fisier", file);
            telemetry.update();
            idle();
        }
    }

    /** P si F, cu F corectat dupa baterie. */
    private static void setPidf(DcMotorEx[] motors, double p, double f, VoltageHelp help) {
        PIDFCoefficients c = new PIDFCoefficients(p, 0, 0, help.getCompensatedF(f));
        for (DcMotorEx m : motors) m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
    }

    /** Motoarele sunt fata in fata, deci au mereu sensuri opuse. */
    private static void setDirections(DcMotorEx[] motors, boolean firstReversed) {
        motors[0].setDirection(firstReversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motors[1].setDirection(firstReversed ? DcMotor.Direction.FORWARD : DcMotor.Direction.REVERSE);
    }
}
