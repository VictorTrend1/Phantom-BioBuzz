package org.firstinspires.ftc.teamcode.systems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
public class senzor {
    RevColorSensorV3 senzor;
    RevColorSensorV3 senzor_jos;
    public static double threshold = 47; // mm
    public static double threshold2 = 30;

    public senzor(HardwareMap hw){
        
        senzor_jos = hw.get(RevColorSensorV3.class,"senzor_intake");
        senzor = hw.get(RevColorSensorV3.class, "senzor");
    }

    public double distanta(){ return senzor.getDistance(DistanceUnit.MM); }
    public double distant_jos(){return senzor_jos.getDistance(DistanceUnit.MM);}

    public boolean bila(){ return distanta() <= threshold; }
    public boolean bila_jos(){return distant_jos()<=threshold2;}
}