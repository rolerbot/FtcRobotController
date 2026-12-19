package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class RobotPinpoint1 {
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

    /*
    Conectarea la Pinpoint si se configureaza
     */
    public RobotPinpoint1(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());

        configurePinpoint();
        pinpoint.update();
        readValues();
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
