package org.firstinspires.ftc.teamcode.robotSubsystems;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import org.firstinspires.ftc.teamcode.util.VoltageHelp;

// cand termina de tras sa vibreze controleru
public class Shooter {
    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private Servo trapa;
    private final GamepadEx ct1;
    private final Intake intake;
    private VoltageHelp voltageHelp;

    private static final double TARGET_VELOCITY = 1500;
    private static final double TRAP_CLOSE_POSITION = 0.0;
    private static final double TRAP_OPEN_POSITION = 0.5;
    private static final double TRAP_SETTLE_SECONDS = 0.20;

    double F = 13;
    double P = 10;
    double I= 0;
    double D= 0;

    //cronometru folosit pt trapa -> verifica in fiecare loop
    private final ElapsedTime shotTimer = new ElapsedTime();

    private boolean trapOpen = false;  // ne spune daca trapa e deschisa

    public Shooter(GamepadEx ct1, Intake intake) {
        this.ct1 = ct1;
        this.intake = intake;
    }

    //initializare
    public void init(HardwareMap hardwareMap) {
        voltageHelp = new VoltageHelp(hardwareMap);

        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        trapa = hardwareMap.get(Servo.class, "trapa");

        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter1.setDirection(DcMotor.Direction.FORWARD);
        shooter2.setDirection(DcMotor.Direction.REVERSE);

        applyVelocityPidf();

        trapa.setPosition(TRAP_CLOSE_POSITION);
    }

    public void run() {
        // Recalculate feed-forward as the battery voltage changes.
        applyVelocityPidf();
        shooter1.setVelocity(TARGET_VELOCITY);
        shooter2.setVelocity(TARGET_VELOCITY);

        boolean shooting = ct1.gamepad.right_trigger > 0.1;
        if (shooting && !trapOpen) {
            OpenTrapdoor();
        }
        if (!shooting && trapOpen) {
            CloseTrapdoor();
            ct1.gamepad.rumble(200);
        }
        intake.setShooting(shooting, shooting && shotTimer.seconds() >= TRAP_SETTLE_SECONDS);
    }

    private void OpenTrapdoor() {
        trapa.setPosition(TRAP_OPEN_POSITION);
        trapOpen = true;
        shotTimer.reset();
    }

    private void CloseTrapdoor() {
        trapa.setPosition(TRAP_CLOSE_POSITION);
        trapOpen = false;
    }

    private void applyVelocityPidf() {
        double compensatedF = voltageHelp.getCompensatedF(F);
        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(P, I, D, compensatedF);

        shooter1.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        shooter2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
    }

    public void stop() {
        shooter1.setVelocity(0);
        shooter2.setVelocity(0);
        intake.setShooting(false, false);

        trapa.setPosition(TRAP_CLOSE_POSITION);
        trapOpen = false;
    }

}
