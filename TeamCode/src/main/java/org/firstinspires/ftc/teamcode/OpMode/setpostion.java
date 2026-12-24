package org.firstinspires.ftc.teamcode.OpMode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.systems.tureta;

@Config
@TeleOp(name="setpositon" , group = "utils")
public class setpostion extends LinearOpMode {
    public Servo servo;
    public DcMotorEx motor;
    public static double pozitie = 0.5;
    public static double pwr = 0;

    // TODO 0.35 limita minima si 0.65 limita maxima
    public static boolean turetas = false;
    public static double poz_tureta = 0;
    public static boolean shooter = false;
    public static boolean intake = false;
    public static double pwr2 = 0.0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        motor = hardwareMap.get(DcMotorEx.class,"motor");
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        tureta tureta = new tureta(hardwareMap);

        servo = hardwareMap.get(Servo.class,"tureta1");
        servo.setPosition(0.5);
        waitForStart();
        while(opModeIsActive()){
            if (turetas){
                tureta.setPoz(poz_tureta);
            }
            if(shooter){
                DcMotorEx shooter;
                shooter = hardwareMap.get(DcMotorEx.class,"shooter1");
                shooter.setDirection(DcMotorSimple.Direction.REVERSE);
                shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                shooter.setPower(pwr);
                telemetry.addData("RPM:", shooter.getVelocity());

            }
            if(intake){
                DcMotorEx intakes;
                intakes = hardwareMap.get(DcMotorEx.class,"intake");
                intakes.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                intakes.setPower(pwr2);
            }
            servo.setPosition(pozitie);
            motor.setPower(pwr);
            telemetry.addData("Putere motor: ", pwr);
            telemetry.addData("Pozitie servo:" , servo.getPosition());
            telemetry.update();
        }
    }
}
