package org.firstinspires.ftc.teamcode.systems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.math.VelocityHoldTask;

@Config
public class Shooter {
    //private final VelocityHoldTask fly;
    private final Servo blocator;
    private DcMotorEx fly;

    public static double TARGET_VEL = 1950;
    public static double TOL = 40;

    public static double kP = 0.00045, kI = 0.0, kD = 0.0;
    public static double kS = 0.01, kV = 0.000479, kA = 0.0;
    public static double ALPHA = 0.3 , SLEW = 10.0, MAX_I = 0.2, MAX_PWR = 1.0;

    public double block = 0.8, unblock = 1.0;
    private boolean running = false;
    public double P = 380;
    public double I = 0;
    public double F = 17;
    public double D = 4.3;

    public Shooter(HardwareMap hw) {
        blocator = hw.get(Servo.class, "blocator");
//        fly = new VelocityHoldTask(hw, "shooter1",
//                kP, kI, kD, kS, kV, kA,
//                ALPHA, SLEW, MAX_I, MAX_PWR,
//                0, null);

        fly = hw.get(DcMotorEx.class,"shooter1");
        fly.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fly.setVelocityPIDFCoefficients(P,I,D,F);

    }

//    public void update() {
//        fly.updateGains(kP, kI, kD, kS, kV, kA, ALPHA, SLEW, MAX_I, MAX_PWR);
//        if (running) fly.step();
//        else fly.stop();
//    }

//    public void spinUpTo(double tps) {
//        if (!running) fly.reset();
//        fly.setTargetTps(tps);
//        running = true;
//    }
//    public void spinUp() { spinUpTo(TARGET_VEL); }
//
//    public void stop_shooter() { running = false; fly.setTargetTps(0); fly.stop(); }
    public void stop_shooter(){fly.setVelocity(0);}
        public void stop_all() { stop_shooter(); blocat(); }
//
//    public boolean at_speed() {
//        return Math.abs(fly.getCurrentTps() - fly.getTargetTps()) <= TOL;
//    }
//    public double getRPM() { return fly.getCurrentTps(); }
    public void setVel(double vel){ fly.setVelocity(vel);}
    public void spinUp(){fly.setVelocity(TARGET_VEL);}
    public boolean atSpeed(){return fly.getVelocity() >= TARGET_VEL-TOL;}
    public void blocat()   { blocator.setPosition(block); }
    public double getRPM() {return fly.getVelocity();}
    public void deblocat() { blocator.setPosition(unblock); }
}