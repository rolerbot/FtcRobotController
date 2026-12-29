package org.firstinspires.ftc.teamcode.robotSubsystems;


import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.localization.RobotPinpoint;

public class TurretAlignment {

    private final RobotPinpoint pinpoint;

    private Servo servoRight;
    private Servo servoLeft;

    // pozitile goalului trb facut tabel real cand robotu e gata,

    public static double GoalX =  0;
    public static double GoalY = 0;

    // Centru mecanic verificat pe robot: ambele servo-uri la 0.5.
    public static double RightCenter = 0.5;
    public static double LeftCenter = 0.5;

    // variabile care arata cat se misac un servo pentru fiecare grad al turelei
    // ambele pozitii cresc pentru acelasi unghi al turelei

    public static double RightPerDegree = 1.0 / 180.0;
    public static double LeftPerDegree = 1.0 / 180.0;

    //limite sa nu bubuiasca
    //momentan sunt valori random
    public static double MinServoPosition = 0.5;
    public static double MaxServoPosition = 0.9;
    public static double MinTuretAngle = -90.0;
    public static double MaxTuretAngle = 90.0;

    private double targetAngleDegrees;

    public static double FLIGHT_TIME_SECONDS = 0.5;

    public TurretAlignment(HardwareMap hardwareMap, RobotPinpoint pinpoint)
    {
        this.pinpoint = pinpoint;
        servoRight = hardwareMap.get(Servo.class, "servoRight");
        servoLeft = hardwareMap.get(Servo.class, "servoLeft");
    }

    public void run()
    {
        // distantele de la pinpoint
        double currentX = pinpoint.getX();
        double currentY = pinpoint.getY();

        //viteza robotului calculata de pinpoint in inch per secunda
        double velocityX = pinpoint.getVelX();
        double velocityY = pinpoint.getVelY();

        // prezicerea pozitiei robotului ca mingea sa ajunga la goal
        double predictedX =
                currentX + velocityX * FLIGHT_TIME_SECONDS;

        double predictedY =
                currentY + velocityY * FLIGHT_TIME_SECONDS;

        //distantele de la robit la goal
      //  double dx = GoalX - pinpoint.getX();
      //  double dy = GoalY - pinpoint.getY();

        //distantele de la robit la goal cu preziceri
        double dx = GoalX - predictedX;
        double dy = GoalY -  predictedY;

        //atan2 calculeaza directia goal-ului
        double goalDirectionafOnField = Math.toDegrees(Math.atan2(dy, dx));

        targetAngleDegrees = normalizeDegrees(
                goalDirectionafOnField - pinpoint.getHeading());

        //limitation la turela
        targetAngleDegrees = Range.clip(targetAngleDegrees, MinTuretAngle, MaxTuretAngle);

        //transformarea unghiului in pozitie pt fiecare servo
        double rightPosition = RightCenter + targetAngleDegrees * RightPerDegree;
        double leftPosition = LeftCenter + targetAngleDegrees * LeftPerDegree;

        //pozitile servo [0,1] sa nu crape
        rightPosition = Range.clip(rightPosition, MinServoPosition, MaxServoPosition);
        leftPosition = Range.clip(leftPosition, MinServoPosition, MaxServoPosition);

        //pozitile finale trimise la servo
        servoRight.setPosition(rightPosition);
        servoLeft.setPosition(leftPosition);
    }
    public double getTargetAngleDegrees()
    {
        return targetAngleDegrees;
    }

    //unghi se converteste in [-180,180]
    private double normalizeDegrees(double angle)
    {
        while( angle >= 180 )
        {
            angle -= 360;
        }
        while( angle < -180 )
        {
            angle += 360;
        }
        return angle;
    }

}
