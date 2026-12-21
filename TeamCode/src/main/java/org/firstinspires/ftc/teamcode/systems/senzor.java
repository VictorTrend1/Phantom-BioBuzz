package org.firstinspires.ftc.teamcode.systems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
public class senzor {
    RevColorSensorV3 senzor;
    public static double threshold = 49; // mm

    public senzor(HardwareMap hw){
        senzor = hw.get(RevColorSensorV3.class, "senzor");
    }

    public double distanta(){ return senzor.getDistance(DistanceUnit.MM); }

    public boolean bila(){ return distanta() <= threshold; }
}