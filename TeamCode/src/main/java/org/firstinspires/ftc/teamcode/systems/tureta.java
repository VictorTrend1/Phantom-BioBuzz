package org.firstinspires.ftc.teamcode.systems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class tureta {

    private final Servo servo1;

    private static final double poz_init = 0.5;

    public tureta(HardwareMap hw){
        servo1 = hw.get(Servo.class, "tureta1");
        servo1.setPosition(poz_init);
    }

    public void setPoz(double pos){
        servo1.setPosition(pos);
    }
}
