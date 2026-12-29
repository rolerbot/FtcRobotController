package org.firstinspires.ftc.teamcode.Functiibot.turela;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Configurable
public class RobotPinpoint{
    private GoBildaPinpointDriver pinpoint;

    //Robot position and heading
    private double heading;
    private double x, y;
    public double dist = 0;
    private int targetX = 0;
    private int targetY = 0;
    private int resetCount = 0;

    RobotPinpoint(HardwareMap hardwareMap)
    {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.initialize();
        // Pedro 3: xPodOffset = vechiul forwardPodY, yPodOffset = vechiul strafePodX.
        // Ordinea (yPodOffset, xPodOffset) e pastrata exact ca in codul vechi (strafePodX, forwardPodY).
        // ATENTIE: Pedro si RobotPinpoint1 folosesc ordinea (xPodOffset, yPodOffset).
        pinpoint.setOffsets(Constants.localizerConfig.yPodOffset.get(), Constants.localizerConfig.xPodOffset.get(), DistanceUnit.INCH);
        pinpoint.setHeading(0, AngleUnit.DEGREES);
        pinpoint.update();
    }

    public void ResetPos()
    {
        //pinpoint.setPosition(0, 0, heading);
       // pinpoint.setHeading(0, AngleUnit.DEGREES);
        pinpoint.update();
        resetCount++;
    }

    public void UpdatePos()
    {
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();
        x = pose.getX(DistanceUnit.INCH);
        y = pose.getY(DistanceUnit.INCH);
        heading = pose.getHeading(AngleUnit.DEGREES);
        DistanceToTarget();
    }

    public Pose2D getPosition()
    {
        return pinpoint.getPosition();
    }

    public double GetX() { return x; }
    public double GetY() { return y; }
    public double GetHeading() { return heading; }
    public int GetResetCount() { return resetCount; }

    public double GetVelX() {
        return 0.0;
    }

    public double GetVelY() {
        return 0.0;
    }

    public double GetHeadingVelocityRad() {
        return 0.0;
    }

    private void DistanceToTarget()
    {
        dist = Math.sqrt(Math.pow(targetX - x, 2) + Math.pow(targetY - y, 2));
    }

    private void ResetFromButton()
    {
        ResetPos();
    }

}
