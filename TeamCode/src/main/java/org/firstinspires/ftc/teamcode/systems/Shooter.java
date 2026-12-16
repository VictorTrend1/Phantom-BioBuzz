package org.firstinspires.ftc.teamcode.systems;

import static java.lang.Thread.sleep;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
@Config
public class Shooter {
    DcMotorEx shooter1, shooter2;
    Servo blocator;
    public static double TARGET_VEL = 1310; // TODO DE LUAT
    public static double MIN_VEL =  1310; // TODO DE LUAT
    public double block = 1; // TODO DE LUAT
    public double unblock = 0.9; // TODO DE LUAT
    public static double P = 0.0028571525;
    public static double I = 0.0015;
    public static double D = 1.34;
    public static double F = 11.6;
    private static final PIDFCoefficients PIDF =
            new PIDFCoefficients(350, 0, 1.2, 11);

    public Shooter(HardwareMap hw) {
        blocator = hw.get(Servo.class,"blocator");

        shooter1 = hw.get(DcMotorEx.class, "shooter1");
        shooter2 = hw.get(DcMotorEx.class, "shooter2");

        shooter1.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, PIDF);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void blocat(){blocator.setPosition(block);}

    public void deblocat(){blocator.setPosition(unblock);}

    public boolean at_speedTo(double speed) {return shooter1.getVelocity() >= speed;}
    public boolean at_speed() {return shooter1.getVelocity() >= MIN_VEL;}
    public void spinUp(){shooter1.setVelocity(TARGET_VEL);}
    public double getRPM(){return shooter1.getVelocity();}

    public void spinTo(double vel) {shooter1.setVelocity(vel);}
    public void stop_shooter(){
        shooter1.setVelocity(0);
        shooter2.setVelocity(0);
    }


    public void stop_all(){
        stop_shooter();
        blocat();
    }


}







