package org.firstinspires.ftc.teamcode.tuning.auto;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Gaseste P si F pentru shooter. Pasii sunt in VelocityAutoTune.
 *
 * Cum se foloseste:
 *   1. robotul fixat, FARA bile, bateria incarcata
 *   2. in INIT: LB / RB alege o viteza din mijlocul celor folosite in meci
 *   3. Start -> se invart incet -> A daca sensul e bun, Y daca trebuie inversate
 *   4. asteapta cam 2 minute, mainile departe; B opreste oricand
 *
 * Unde merg valorile, in Shooter.java:
 *   P              -> campul P, bun la orice viteza (I si D raman 0)
 *   kS, kV         -> F calculat pentru viteza ceruta (formula in VelocityAutoTune)
 *   F              -> doar daca trageti mereu cu aceeasi viteza
 *   Motor 1 / 2    -> setDirection pentru shooter1 / shooter2
 * Viteza pentru fiecare distanta vine din Auto Tune Shot Table.
 * Daca schimbati rotile, curelele sau motoarele, rulati din nou.
 */
@TeleOp(name = "Auto Tune Shooter", group = "Auto Tune")
public class AutoTuneShooter extends VelocityAutoTune {
    @Override protected String label() { return "shooter"; }

    @Override protected DcMotorEx[] findMotors() {
        return new DcMotorEx[]{hardwareMap.get(DcMotorEx.class, "shooter1"),
                hardwareMap.get(DcMotorEx.class, "shooter2")};
    }

    @Override protected double defaultTarget() { return 1500; }   // ca in Shooter.java

    // motor de 6000 RPM cu 28 ticks/rotatie = 2800 ticks/s in gol
    @Override protected double maxSafeVelocity() { return 3100; }
}
