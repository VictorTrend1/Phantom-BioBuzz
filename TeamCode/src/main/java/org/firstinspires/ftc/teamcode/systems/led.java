package org.firstinspires.ftc.teamcode.systems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class led {
    Servo led1;


    public led (HardwareMap hw){
        led1 = hw.get(Servo.class,"led1");
        led1.setPosition(1);
    }
    public void ledoff(){led1.setPosition(0);}
}
