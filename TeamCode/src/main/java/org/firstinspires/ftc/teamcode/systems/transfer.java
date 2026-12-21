package org.firstinspires.ftc.teamcode.systems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class transfer {
    DcMotorEx mtransfer;

    public transfer(HardwareMap hw){
        mtransfer = hw.get(DcMotorEx.class, "transfer");
        mtransfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        mtransfer.setDirection(DcMotorSimple.Direction.REVERSE);
        mtransfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void on(){ mtransfer.setPower(-0.9); }
    public void set_power(double pwr){ mtransfer.setPower(pwr); }
    public void off(){ mtransfer.setPower(0); }
}