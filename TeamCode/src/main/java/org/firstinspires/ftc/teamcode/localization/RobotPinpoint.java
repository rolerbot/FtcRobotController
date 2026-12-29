package org.firstinspires.ftc.teamcode.localization;

import com.arcrobotics.ftclib.gamepad.ButtonReader;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Color;

public class RobotPinpoint {
    private GoBildaPinpointDriver pinpoint;

    //pozitia curenta a robotului
    private double x;
    private double y;
    private double heading;

    //viteza curenta
    private double velX;
    private double velY;
    private double velHeading;

    //variabila de contorizare a resetarilor de pinpoint
    private int resetC = 0;

    //pozitie de resetare
    private double resetX = 0;
    private double resetY = 0;
    private double resetHeading = 0;

    // reset din buton (DPAD jos): robotul in coltul aliantei, cu spatele si lateralul lipite de pereti
    // distantele de la centrul robotului (mijlocul rotilor) la margini, din CAD, in inch
    private static final double FIELD_SIZE = 144;
    private static final double CENTER_TO_BACK = 6.96;  // 176.8 mm
    private static final double CENTER_TO_SIDE = 7.68;  // 195 mm, cu bratele de la intake
    private GamepadEx ct1;
    private ButtonReader resetButton;

    /*
    Conectarea la Pinpoint si se configureaza
     */
    public RobotPinpoint(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());

        configurePinpoint();
        pinpoint.update();
        readValues();
    }

    /** Cu reset din DPAD jos, in coltul aliantei. */
    public RobotPinpoint(HardwareMap hardwareMap, GamepadEx ct1, Color color) {
        this(hardwareMap);
        this.ct1 = ct1;
        resetButton = new ButtonReader(ct1, GamepadKeys.Button.DPAD_DOWN);

        if (color == Color.BLUE) {
            // coltul din dreapta, langa public
            SetResetPosition(FIELD_SIZE - CENTER_TO_SIDE, CENTER_TO_BACK, 90);
        } else {
            // coltul din stanga, departe de public
            SetResetPosition(CENTER_TO_SIDE, FIELD_SIZE - CENTER_TO_BACK, -90);
        }
    }

    //configuram pinpoint
    public void configurePinpoint() {
        pinpoint.setOffsets(
                Constants.localizerConfig.xPodOffset.get(),   // vechi forwardPodY
                Constants.localizerConfig.yPodOffset.get(),   // vechi strafePodX
                Constants.localizerConfig.offsetUnits.get()
        );

        pinpoint.setEncoderResolution(Constants.localizerConfig.podType.get());

        pinpoint.setEncoderDirections(
                Constants.localizerConfig.xPodDirection.get(),   // vechi forwardEncoderDirection
                Constants.localizerConfig.yPodDirection.get()    // vechi strafeEncoderDirection
        );
    }

    //apeleaza in fiecare loop
    // ia datele noi de la pinpoint si le actualizeaza in calsa

    public void Run()
    {
        pinpoint.update();
        readValues();

        if (resetButton != null) {
            resetButton.readValue();
            if (resetButton.wasJustPressed()) {
                ResetPosition();
                ct1.gamepad.rumble(300);
            }
        }
    }

    //citeste datele de la pinpointu asta asta pozitie heading si viteza
    public void readValues()
    {
        Pose2D position = pinpoint.getPosition();
        x = position.getX(DistanceUnit.INCH);
        y = position.getY(DistanceUnit.INCH);
        heading = position.getHeading(AngleUnit.DEGREES);

        velX = pinpoint.getVelX(DistanceUnit.INCH);
        velY = pinpoint.getVelY(DistanceUnit.INCH);

        velHeading = pinpoint.getHeading(AngleUnit.RADIANS.getUnnormalized());
    }

    // salvarea pozitilior care ar trb sa fie (se reseteaza pinpointu)

    public void SetResetPosition(  double x, double y, double headingDegrees)
    {

    resetX = x;
        resetY = y;
        resetHeading = headingDegrees;

    }

    /*
    reseteaza pozitia pinpointului
    robotu trb sa fie trb sa fie fizic la pozitia de resetare cand se utilizeaza urm functie
     */

    public void ResetPosition()
    {
        pinpoint.setPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        resetX,
                        resetY,
                        AngleUnit.DEGREES,
                        resetHeading
                )
        );

        pinpoint.recalibrateIMU();
        x = resetX;
        y = resetY;
        heading = resetHeading;

        resetC++;
    }

    public double getX() { return x; }  // returneaza x in inchi
    public double getY() { return y; }  // returneaza y in inchi
    public double getHeading() { return heading; }
    public double getVelX() { return velX; }
    public double getVelY() { return velY; }
    public double getVelHeading() { return velHeading; }
    public int getResetC() { return resetC; }

    public GoBildaPinpointDriver getPinpoint1() { return pinpoint; }

}
