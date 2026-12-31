package org.firstinspires.ftc.teamcode.tuning.auto;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Gaseste P si F pentru motoarele de feeder / intake si curentul la care e blocaj.
 * Merge si cu numele feeder/feeder2, si cu MotorIntake/MotorIntake2.
 *
 * Cum se foloseste:
 *   1. FARA bile; in INIT alegi viteza cu LB / RB
 *   2. Start -> A daca sensul e bun, Y daca nu -> asteapta
 *   3. cand scrie pe ecran, A si bagi cateva bile, una cate una
 * Motoarele trebuie sa aiba cablurile de encoder puse.
 *
 * Intake.java merge acum pe putere fixa (0.3), deci P si F nu se folosesc inca.
 * Curentul de blocaj se poate compara cu motor.getCurrent(CurrentUnit.AMPS).
 */
@TeleOp(name = "Auto Tune Feeder", group = "Auto Tune")
public class AutoTuneFeeder extends VelocityAutoTune {
    private static final double FEED_POWER = 0.3;      // ca in Intake.java
    // cat timp bagi bile in testul de curent
    private static final double BALL_TEST_SECONDS = 10;
    // blocaj = de 1.5 ori curentul maxim normal
    private static final double JAM_FACTOR = 1.5;

    @Override protected String label() { return "feeder"; }

    @Override protected DcMotorEx[] findMotors() {
        // folosim numele care exista in configuratie
        boolean feeder = hardwareMap.tryGet(DcMotorEx.class, "feeder") != null;
        return new DcMotorEx[]{hardwareMap.get(DcMotorEx.class, feeder ? "feeder" : "MotorIntake"),
                hardwareMap.get(DcMotorEx.class, feeder ? "feeder2" : "MotorIntake2")};
    }

    // viteza propusa in INIT; se schimba cu LB / RB
    @Override protected double defaultTarget() { return 1500; }

    // peste atat testul se opreste singur
    @Override protected double maxSafeVelocity() { return 3100; }

    /** Curentul maxim cat trec bile normal; peste el, cu rezerva, e blocaj. */
    @Override protected void extraPhase() {
        while (!gamepad1.aWasPressed()) {
            sample("sens", 0, false);
            telemetry.addLine("Curent la blocaj: pregateste cateva bile.");
            telemetry.addLine("A = porneste 10 s, apoi baga bilele una cate una | B = stop");
            telemetry.update();
        }
        openLoop(FEED_POWER);
        ElapsedTime t = new ElapsedTime();
        double peak = 0, smooth = 0;
        while (t.seconds() < BALL_TEST_SECONDS) {
            sample("bile", FEED_POWER, false);
            // motorul care trage mai mult curent
            double amps = Math.max(motors[0].getCurrent(CurrentUnit.AMPS),
                    motors[1].getCurrent(CurrentUnit.AMPS));
            // medie alunecatoare, ca un varf scurt sa nu para blocaj
            smooth += 0.2 * (amps - smooth);
            // prima jumatate de secunda e varful de pornire, nu bilele
            if (t.seconds() > 0.5) peak = Math.max(peak, smooth);
            log.row("curent", t.seconds(), amps, smooth);
        }
        openLoop(0);
        log.result("jamAmps", peak * JAM_FACTOR);
        status = String.format("Bile: maxim %.1f A -> blocaj peste %.1f A (medie, 0.3 s la rand)",
                peak, peak * JAM_FACTOR);
    }
}
