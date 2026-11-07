package org.firstinspires.ftc.teamcode.systems;

import static java.lang.Thread.sleep;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter {
    DcMotorEx shooter1, shooter2;
    DcMotorEx transfer;
    Servo blocator;
    public double TARGET_VEL = 0; // TODO DE LUAT
    public double MIN_VEL = 0; // TODO DE LUAT
    public double block = 0; // TODO DE LUAT
    public double unblock = 0; // TODO DE LUAT

    private static final PIDFCoefficients PIDF =
            new PIDFCoefficients(450, 0, 1, 11);

    public Shooter(HardwareMap hw) {
        blocator = hw.get(Servo.class,"blocator");

        transfer = hw.get(DcMotorEx.class, "transfer");

        shooter1 = hw.get(DcMotorEx.class, "shooter1");
        shooter2 = hw.get(DcMotorEx.class, "shooter2");

        shooter1.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter2.setDirection(DcMotorSimple.Direction.FORWARD);

        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, PIDF);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void blocat(){blocator.setPosition(block);}

    public void deblocat(){blocator.setPosition(unblock);}

    public boolean at_speedTo(double speed) {return shooter1.getVelocity() >= speed;}
    public boolean at_speed() {return shooter1.getVelocity() >= MIN_VEL;}
    public void spinUp(){shooter1.setVelocity(TARGET_VEL);}

    public void spinTo(double vel) {shooter1.setVelocity(vel);}
    public void stop_shooter(){
        shooter1.setVelocity(0);
        shooter2.setVelocity(0);
    }
    public void transfer_on() {transfer.setPower(1);}

    public void transfer_off() {transfer.setPower(0);}

    public void setpwr_transfer(double pwr){transfer.setPower(pwr);}

    public void stop_all(){
        transfer_off();
        stop_shooter();
        blocat();
    }


}







