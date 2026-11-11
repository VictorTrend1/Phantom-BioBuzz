package org.firstinspires.ftc.teamcode.systems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class tureta {

    public Servo servo1, servo2;
    public static double poz_init = 0.49;



    public tureta(HardwareMap hw){
        servo1 = hw.get(Servo.class, "tureta1");
        servo2 = hw.get(Servo.class,"tureta2");
        servo1.setPosition(poz_init);
        servo2.setPosition(poz_init);
    }

    public void setPoz(double pos){
        servo1.setPosition(pos);
        servo2.setPosition(pos);
    }






}
