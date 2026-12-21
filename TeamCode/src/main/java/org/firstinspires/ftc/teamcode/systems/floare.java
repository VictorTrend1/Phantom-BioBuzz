package org.firstinspires.ftc.teamcode.systems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class floare {
    Servo mfloare;

    public static double ridicat = 0.64;
    public static double jos = 0.90;

    private boolean sus = false;

    public floare(HardwareMap hw){
        mfloare = hw.get(Servo.class, "floare");
    }

    public void sus(){ mfloare.setPosition(ridicat); sus = true; }
    public void jos(){ mfloare.setPosition(jos); sus = false; }
    public void toggle(){ if (sus) jos(); else sus(); }
    public boolean isSus(){ return sus; }
}