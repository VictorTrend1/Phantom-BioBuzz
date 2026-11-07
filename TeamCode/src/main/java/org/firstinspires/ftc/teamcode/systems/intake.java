package org.firstinspires.ftc.teamcode.systems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class intake {

    public DcMotorEx motor_intake;


    public intake(HardwareMap hw){
        motor_intake = hw.get(DcMotorEx.class,"intake");
        motor_intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor_intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void intake_on(){
        motor_intake.setPower(1);
    }
    public void set_power(double pwr){
        motor_intake.setPower(pwr);
    }
    public void intake_off(){
        motor_intake.setPower(0);
    }

    public void intake_reverse(){
        motor_intake.setPower(-1);
    }


}
