package org.firstinspires.ftc.teamcode.robotSubsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.localization.RobotPinpoint;
import org.firstinspires.ftc.teamcode.util.Color;

import java.util.List;

/**
 * Limelight: vede tag-urile de pe hive-ul aliantei si corecteaza putin HEADING-ul din Pinpoint.
 * Aceeasi idee ca anul trecut (LimeLight + HeadingCameraCorrector), intr-un singur fisier.
 *
 * Din Pinpoint stim unde e camera, deci in ce directie AR TREBUI sa fie tag-ul.
 * Camera spune in ce directie il vede DE FAPT. Diferenta = cat a derivat heading-ul.
 * X si Y raman cele din Pinpoint.
 *
 * Corecteaza doar cand robotul, turela si hive-ul stau, iar citirile sunt stabile.
 * In TeleOp: pinpoint.Run(), apoi turret.run(), apoi limelight.Run().
 */
@Configurable
public class LimeLight implements Subsystem {
    // false = doar arata in telemetrie cat ar corecta. Se pune true dupa ce masuratorile sunt bune.
    public static boolean CORECTIE_ACTIVA = false;

    // ===== Hive (inch, coordonate Pedro 0..144) =====
    // Cat de departe de centrul terenului e fiecare tag, pe X (din harta .fmap): 30..45
    private static final double[] TAG_X = {
            -6.24, -9.98, -15.49, -19.23,   // 30-33 rosu, partea opusa publicului
            -19.23, -15.49, -9.98, -6.24,   // 34-37 rosu, partea publicului
            6.24, 9.98, 15.49, 19.23,       // 38-41 albastru, partea publicului
            19.23, 15.49, 9.98, 6.24 };     // 42-45 albastru, partea opusa publicului
    // DE MASURAT, cu celula ridicata: cat de departe de centrul terenului sunt tag-urile, pe Y
    public static double TAG_Y_IN = 11.1;
    // DE MASURAT, cu celula ridicata: inaltimea tag-urilor de la podea
    public static double TAG_HEIGHT_IN = 48.2;
    public static double HEIGHT_TOLERANCE_IN = 4.0; // in afara ei: tag-ul nu e pe celula ridicat
    // ===== Camera (din CAD), fata de axul turelei =====
    public static double CAM_FWD_IN = 3.69;
    public static double CAM_LEFT_IN = 0.05;
    public static double CAM_HEIGHT_IN = 10.5;
    public static double CAM_PITCH_DEG = 45.0;

    // ===== Conditii pentru corectie =====
    public static double MAX_SPEED_IN_S = 0.8;
    public static double MAX_TURN_DEG_S = 2.0;
    public static double MAX_TURRET_DEG_S = 2.0;
    public static double STILL_TIME_S = 0.3;
    public static double MAX_STALENESS_MS = 100;
    public static int SAMPLES = 12;
    public static double MAX_STD_DEG = 0.4;
    public static double MIN_CORR_DEG = 0.75;
    public static double MAX_CORR_DEG = 10.0;
    public static double COOLDOWN_S = 2.0;

    private final RobotPinpoint pinpoint;
    private final TurretAlignment turret; // null = camera sta fixa, drept in fata
    private final Color color;
    private Limelight3A limelight;

    private int tagsSeen = 0;
    private String ids = "-";
    private String status = "-";
    private String lastResult = "-";

    private double sum = 0, sumSq = 0;
    private int count = 0;
    private double lastTimestamp = -1;
    private double lastTurretAngle = 0;
    private double difference = 0, tagHeight = 0;
    private int corrections = 0;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime stillTimer = new ElapsedTime();
    private final ElapsedTime cooldown = new ElapsedTime();

    public LimeLight(RobotPinpoint pinpoint, TurretAlignment turret, Color color) {
        this.pinpoint = pinpoint;
        this.turret = turret;
        this.color = color;
    }

    public void LinkComponents(HardwareMap hwMap) {
        limelight = hwMap.get(Limelight3A.class, "limelight");
    }

    public void Initialize(HardwareMap hwMap) {
        LinkComponents(hwMap);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(color == Color.BLUE ? 0 : 1); // 0 = albastru, 1 = rosu
        limelight.start();
    }

    public void Run() {
        boolean still = IsStill();

        tagsSeen = 0;
        ids = "-";
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) {
            Clear("nu vad tag-uri");
            return;
        }

        // media pe tag-urile aliantei, doar de pe celula ridicata (cealalta celula e mai jos)
        double diffSum = 0, heightSum = 0;
        int used = 0;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            if (!IsMyTag(id)) continue;
            double[] m = Measure(id, tag.getTargetXDegrees(), tag.getTargetYDegrees());
            ids = tagsSeen == 0 ? "" + id : ids + ", " + id;
            tagsSeen++;
            tagHeight = m[1];
            if (Math.abs(m[1] - TAG_HEIGHT_IN) > HEIGHT_TOLERANCE_IN) continue;
            diffSum += m[0];
            heightSum += m[1];
            used++;
        }
        if (tagsSeen == 0) { Clear("nu vad tag-urile aliantei"); return; }
        if (used == 0) { Clear("nu vad celula ridicata"); return; }
        double diff = diffSum / used;
        tagHeight = heightSum / used;

        if (!still) { Clear("robotul sau turela se misca"); return; }
        if (stillTimer.seconds() < STILL_TIME_S) { Clear("astept sa se linisteasca"); return; }

        // acelasi cadru nu se numara de doua ori
        if (result.getTimestamp() == lastTimestamp) return;
        lastTimestamp = result.getTimestamp();

        sum += diff;
        sumSq += diff * diff;
        count++;
        if (count < SAMPLES) { status = "colectez " + count + "/" + SAMPLES; return; }

        double mean = sum / count;
        double std = Math.sqrt(Math.max(0, sumSq / count - mean * mean));
        Clear("citiri complete");
        difference = mean;

        if (std > MAX_STD_DEG) lastResult = "citiri instabile";
        else if (Math.abs(mean) > MAX_CORR_DEG) lastResult = "diferenta prea mare, ignor";
        else if (Math.abs(mean) < MIN_CORR_DEG) lastResult = "heading bun";
        else if (!CORECTIE_ACTIVA) lastResult = "ar corecta, dar CORECTIE_ACTIVA = false";
        else if (cooldown.seconds() < COOLDOWN_S && corrections > 0) lastResult = "pauza intre corectii";
        else CorrectHeading(mean);
    }

    /** Doar heading-ul se schimba; X si Y raman din Pinpoint. */
    private void CorrectHeading(double degrees) {
        pinpoint.getPinpoint1().setPosition(new Pose2D(
                DistanceUnit.INCH, pinpoint.getX(), pinpoint.getY(),
                AngleUnit.DEGREES, Normalize(pinpoint.getHeading() + degrees)));
        corrections++;
        cooldown.reset();
        stillTimer.reset();
        lastResult = String.format("CORECTAT %+.2f grade", degrees);
    }

    /** Pentru un tag: {cu cat difera heading-ul (grade, + = stanga), inaltimea la care pare tag-ul}. */
    private double[] Measure(int id, double txDeg, double tyDeg) {
        boolean audience = id >= 34 && id <= 41;
        double tagX = 72 + TAG_X[id - 30];
        double tagY = 72 + (audience ? -TAG_Y_IN : TAG_Y_IN);

        // directia in care camera vede tag-ul (camera e inclinata in sus)
        double p = Math.toRadians(CAM_PITCH_DEG);
        double tx = Math.tan(Math.toRadians(txDeg)), ty = Math.tan(Math.toRadians(tyDeg));
        double forward = Math.cos(p) - ty * Math.sin(p);
        double up = Math.sin(p) + ty * Math.cos(p);
        double seen = Math.toDegrees(Math.atan2(-tx, forward));

        // pozitia camerei depinde putin de heading, de aceea se repeta
        double heading = pinpoint.getHeading();
        double distance = 0;
        for (int i = 0; i < 3; i++) {
            double dir = Math.toRadians(heading + TurretAngle());
            double camX = pinpoint.getX() + CAM_FWD_IN * Math.cos(dir) - CAM_LEFT_IN * Math.sin(dir);
            double camY = pinpoint.getY() + CAM_FWD_IN * Math.sin(dir) + CAM_LEFT_IN * Math.cos(dir);
            distance = Math.hypot(tagX - camX, tagY - camY);
            heading = Math.toDegrees(Math.atan2(tagY - camY, tagX - camX)) - seen - TurretAngle();
        }
        double height = CAM_HEIGHT_IN + distance * up / Math.hypot(forward, tx);
        return new double[] { Normalize(heading - pinpoint.getHeading()), height };
    }

    private boolean IsStill() {
        double dt = Math.max(loopTimer.seconds(), 0.001);
        loopTimer.reset();
        double turretSpeed = Math.abs(TurretAngle() - lastTurretAngle) / dt;
        lastTurretAngle = TurretAngle();

        // viteza de rotatie luata direct din Pinpoint (getVelHeading() da acum unghiul, nu viteza)
        double turn = Math.toDegrees(
                pinpoint.getPinpoint1().getHeadingVelocity(AngleUnit.RADIANS.getUnnormalized()));
        boolean still = Math.hypot(pinpoint.getVelX(), pinpoint.getVelY()) < MAX_SPEED_IN_S
                && Math.abs(turn) < MAX_TURN_DEG_S
                && turretSpeed < MAX_TURRET_DEG_S
                && !TurretAtLimit();
        if (!still) stillTimer.reset();
        return still;
    }

    private double TurretAngle() {
        return turret == null ? 0 : turret.getTargetAngleDegrees();
    }

    /** La limita, turela nu mai ajunge la unghiul cerut, deci nu stim exact incotro se uita camera. */
    private boolean TurretAtLimit() {
        if (turret == null) return false;
        double servo = TurretAlignment.RightCenter + TurretAngle() * TurretAlignment.RightPerDegree;
        return servo < TurretAlignment.MinServoPosition || servo > TurretAlignment.MaxServoPosition
                || TurretAngle() <= TurretAlignment.MinTuretAngle
                || TurretAngle() >= TurretAlignment.MaxTuretAngle;
    }

    private boolean IsMyTag(int id) {
        return color == Color.BLUE ? id >= 38 && id <= 45 : id >= 30 && id <= 37;
    }

    private void Clear(String why) {
        sum = 0;
        sumSq = 0;
        count = 0;
        status = why;
    }

    private static double Normalize(double a) {
        while (a > 180) a -= 360;
        while (a < -180) a += 360;
        return a;
    }

    public boolean HasTag() { return tagsSeen > 0; }

    public int GetCorrections() { return corrections; }

    public void UpdateTelemetry(Telemetry telemetry) {
        telemetry.addLine("=== LIMELIGHT ===");
        telemetry.addData("  Tag-uri", ids);
        telemetry.addData("  Stare", status);
        telemetry.addData("  Ultimul rezultat", lastResult);
        telemetry.addData("  Camera - Pinpoint", "%+.2f grade", difference);
        telemetry.addData("  Inaltime tag", "%.1f in (asteptat %.1f)", tagHeight, TAG_HEIGHT_IN);
        telemetry.addData("  Corectii", corrections);
    }

    public void Stop() {
        limelight.stop();
    }
}
