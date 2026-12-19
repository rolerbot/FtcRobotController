package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.TPair;
import com.bylazar.configurables.annotations.Configurable;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

enum MatchColor{Blue, Red};
@Configurable
public class RobotPinpoint{
    private MatchColor matchColor = MatchColor.Blue;
    private GoBildaPinpointDriver pinpoint;
    private GamepadEx gamepad;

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
        pinpoint.setOffsets(Constants.localizerConstants.strafePodX, Constants.localizerConstants.forwardPodY, DistanceUnit.INCH);
        pinpoint.setHeading(0, AngleUnit.DEGREES);
        pinpoint.update();
    }

    public void Initialize(MatchColor matchColor, GamepadEx gamepad)
    {
        this.matchColor = matchColor;
        this.gamepad = gamepad;
        if(matchColor == MatchColor.Blue)
        {
           // targetX = ;
           // targetY = ;
        }
        else
        {
           // targetX = ;
          //  targetY = ;
        }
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
