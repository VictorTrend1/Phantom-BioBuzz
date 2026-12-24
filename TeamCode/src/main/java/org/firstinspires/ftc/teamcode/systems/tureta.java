package org.firstinspires.ftc.teamcode.systems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class tureta {

    public Servo servo1;

    private static final double POS_MIN = 0.0;
    private static final double POS_MAX = 0.0;
    public static double poz_init = 0.5;



    public tureta(HardwareMap hw){
        servo1 = hw.get(Servo.class, "tureta1");
        servo1.setPosition(poz_init);
    }

    public void setPoz(double pos){
        servo1.setPosition(pos);
    }

    public static double clamp(double v) {
        if (v <= POS_MIN) return POS_MIN+0.01;
        if (v >= POS_MAX) return POS_MAX-0.01;
        return v;
    }







}
