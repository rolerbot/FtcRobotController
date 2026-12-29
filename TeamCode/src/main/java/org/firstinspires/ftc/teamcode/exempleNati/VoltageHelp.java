package org.firstinspires.ftc.teamcode.exempleNati;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Functia compenseaza F-ul shooterului in functie de tensiunea bateriei
 * Baterie slaba -> creste F altfel F scade
 */
public class VoltageHelp {
    private static final double V_REF = 12.5;   //bateria la care am tunat F scale e 1.0 la valoarea asta
    private static final double GAIN = 1.1;     //corectia, mai puternica ca raportul simplu
    private static final double TAU = 0.15;   //timp in secunde, daca timp mai mare e mai lent dar mai smooth
    private static final double MIN_SCALE = 0.85; //interval pt baterie ~ 14.5V
    private static final double MAX_SCALE = 1.15; // interval pt baterie ~11.0V

    private final HardwareMap hw;
    private final ElapsedTime timer = new ElapsedTime();
    private double filtred = V_REF;

    public VoltageHelp(HardwareMap hw) {
        this.hw = hw;
        filtred = readVoltage();   // porneste de la valoarea reala nu la cea de referinta
    }

    public double getCompensatedF(double baseF)
    {
        double dt = timer.seconds();
        timer.reset();
        filtred += (dt / (TAU + dt)) * (readVoltage() - filtred);  //cat se acopera din diferenta in loop-ul asta

        double scale = Math.pow(V_REF / filtred, GAIN);   // daca baterie sub vref atunci f creste (raport mai mic ca 1)
        return baseF * Math.max(MIN_SCALE, Math.min(scale, MAX_SCALE)); // limitare a corectiei in procente

    }

    public double getFiltredVoltage()
    {
        return filtred;
    }
    private double readVoltage()
    {     //luam minimul, bateria reala e cea mai slaba citire, iar daca e sub 1V atunci senzor stricat
        double min = Double.POSITIVE_INFINITY;
                for(VoltageSensor s : hw.voltageSensor)
                {
                    double v = s.getVoltage();
                    if(v > 1.0) min = Math.min(min, v);

                }
                return min == Double.POSITIVE_INFINITY ? V_REF : min;
    }
}
