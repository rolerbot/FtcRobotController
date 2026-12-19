package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/*
 * Pedro Pathing 3.0.2 – Constants
 * Model: https://pedropathing.com/docs/pathing/tuning/constants
 *
 * Valorile vin din vechiul Constants (Pedro 2.0.4) unde exista un echivalent.
 * "TODO: tune" = valoare noua in 3.x, fara echivalent vechi -> ruleaza tuner-ul din capitolul indicat.
 */
public class Constants {

    // ===================== DRIVETRAIN =====================
    // Docs: Tuning > Drivetrain > Mecanum (Mecanum Tuner)
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                // Vechi: leftFrontMotorName / leftRearMotorName / rightFrontMotorName / rightRearMotorName
                c.frontLeftName.set("MotorFS");
                c.backLeftName.set("MotorSS");
                c.frontRightName.set("MotorFD");
                c.backRightName.set("MotorSD");

                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

                // Optional dupa docs (Mecanum > Applying the Results): brake mode manual pentru TeleOp
                // c.manualBrakeMode.set(true);

                // Vechi .maxPower(1) -> nu mai exista in MecanumConfig (puterea maxima e 1 implicit).
            }
    );

    // ===================== LOCALIZER =====================
    // Docs: Tuning > Localization > Pinpoint (Pinpoint Tuner)
    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint");

                // Pedro 2.0.4 apela odo.setOffsets(forwardPodY, strafePodX), iar 3.x apeleaza
                // odo.setOffsets(xPodOffset, yPodOffset) -> deci xPodOffset = forwardPodY, yPodOffset = strafePodX
                c.xPodOffset.set(-3.31); // vechi forwardPodY
                c.yPodOffset.set(2.11);  // vechi strafePodX (comentariul vechi: 3.31)
                c.offsetUnits.set(DistanceUnit.INCH);

                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

                // x pod = forward pod, y pod = strafe pod
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD); // vechi forwardEncoderDirection
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD); // vechi strafeEncoderDirection
            }
    );

    // ===================== FORESIGHT (algoritmul) =====================
    // Docs: Tuning > Foresight (Foresight Tuner)
    // Atentie: Foresight inlocuieste complet PIDF-urile din 2.x (translational/heading/drive + secondary).
    // Valorile vechi sunt puse doar ca punct de plecare, Foresight Tuner le recalculeaza.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                // --- Translational ---
                // Vechi: translationalPIDFCoefficients(0.195, 0, 0.017, 0.013) -> P, I, D (F 0.013 nu are echivalent direct)
                // TODO: tune – Foresight > Forward Translational Tuner / Strafe Translational Tuner
                //       (tuner-ul da primary + secondary kP; se pun cu Controller.piecewise, vezi docs Constants)
                c.forwardTranslational.set(Controller.pid(0.195, 0, 0.017));
                c.strafeTranslational.set(Controller.pid(0.195, 0, 0.017));
                // PID-urile secundare vechi (comentate in 2.x, raman comentate):
                // secondaryTranslational (0.1, 0, 0.01, 0) -> in 3.x ar fi Controller.piecewise(secondary).put(2.5, primary)

                // --- Coast / Brake kV ---
                // TODO: tune – Foresight > Forward Translational Tuner (determina coast si brake kV)
                c.coast.set(Controller.proportionalFeedforward(0));
                c.brake.set(Controller.proportionalFeedforward(0));

                // --- Heading ---
                // Vechi: headingPIDFCoefficients(1.3, 0, 0.03, 0.02) -> P, I, D (F 0.02 nu are echivalent direct)
                // TODO: tune – Foresight > Heading Tuner (heading kP)
                c.headingFeedback.set(Controller.pid(1.3, 0, 0.03));

                // TODO: tune – Foresight > Heading Braking Identification
                // NU pe 0: coeficientii de franare se folosesc intr-o ecuatie de gradul 2 (0 -> NaN la urmarirea path-ului).
                // Valori provizorii = exemplul din docs (Tuning > Constants), nu sunt ale robotului vostru.
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642143125655298, 0.0063829525363003695));

                // --- Braking (forward, strafe) ---
                // TODO: tune – Foresight > Forward Braking Identification / Strafe Braking Identification
                // NU pe 0 (acelasi motiv ca mai sus). Valori provizorii = exemplul din docs (Tuning > Constants).
                c.linearBrakeCoefficients.set(Matrix.diag(0.10605894992901523, 0.08719146175596092));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014663966976606565, 0.0013837064502458813));

                // --- Viteze / deceleratii ---
                // NU pot fi 0 (biblioteca cere valori pozitive). Puse din valorile vechi:
                // TODO: tune – Foresight > Forward Velocity Identification / Strafe Velocity Identification
                c.maxAchievableForwardVelocity.set(75.11946358267717);  // vechi xVelocity
                c.maxAchievableStrafeVelocity.set(59.349647822342526);  // vechi yVelocity
                // TODO: tune – Foresight > Forward Deceleration Identification / Strafe Deceleration Identification
                c.naturalForwardDeceleration.set(26.2923519451);  // vechi forwardZeroPowerAcceleration (-26.29), in 3.x pozitiv
                c.naturalStrafeDeceleration.set(62.4571011112);   // vechi lateralZeroPowerAcceleration (-62.46), in 3.x pozitiv

                // --- End Constraints (docs: Reference > End Constraints) ---
                // Vechi: new PathConstraints(0.99, 100, 1.5, 1.7) = (tValue, timeout, brakingStrength, brakingStart)
                c.parametricTConstraint.set(0.01);  // vechi tValue 0.99 -> in 3.x se scrie distanta pana la 1 (1 - 0.99)
                c.timeoutConstraint.set(100.0);     // vechi timeout 100 ms
                // brakingStrength 1.5 si brakingStart 1.7 nu au echivalent direct in Foresight.
                // Cel mai apropiat: c.brakeAggression (default 1). Lasat pe default.

                // Fara echivalent in 3.x: mass(12), centripetalScaling(0.0005),
                // drivePIDFCoefficients(0.3, 0, 0.00004, 0.6, 0.01) – Foresight nu mai are drive PIDF.
            }
    );

    // Docs: Tuning > Constants
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
