package org.firstinspires.ftc.teamcode.math;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.systems.Shooter;
import org.firstinspires.ftc.teamcode.systems.intake;
import org.firstinspires.ftc.teamcode.systems.transfer;

@Config
@TeleOp(name = "Shooter PIDF Tuner", group = "Tuning")
public class ShooterPIDFTuner extends LinearOpMode {

    // Editabile live din FTC Dashboard
    public static double kP = 350.0;
    public static double kI = 0.0;
    public static double kD = 1.0;
    public static double kF = 13.0;
    public static double TARGET_VELOCITY = 1660.0;

    private static final double DEFAULT_P = 350.0;
    private static final double DEFAULT_I = 0.0;
    private static final double DEFAULT_D = 1.0;
    private static final double DEFAULT_F = 13.0;
    private static final double DEFAULT_TARGET = 1660.0;

    private transfer transfer;
    private intake intake;
    private Shooter shooter;

    private DcMotorEx flywheel;

    private boolean flywheelRunning = false;

    private double lastP = Double.NaN, lastI = Double.NaN, lastD = Double.NaN, lastF = Double.NaN;

    private boolean prevA = false;
    private boolean prevB = false;
    private boolean prevX = false;


    @Override
    public void runOpMode() throws InterruptedException {
        transfer = new transfer(hardwareMap);
        intake = new intake(hardwareMap);
        shooter = new Shooter(hardwareMap);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flywheel = hardwareMap.get(DcMotorEx.class, "shooter1");
        flywheel.setDirection(DcMotorEx.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        pushPIDF();
        flywheel.setVelocity(0);

        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            boolean currA = gamepad1.a;
            if (currA && !prevA) {
                flywheelRunning = !flywheelRunning;
            }
            prevA = currA;

            boolean currB = gamepad1.b;
            if (currB && !prevB) {
                kP = DEFAULT_P;
                kI = DEFAULT_I;
                kD = DEFAULT_D;
                kF = DEFAULT_F;
                TARGET_VELOCITY = DEFAULT_TARGET;
            }
            prevB = currB;

            if (pidfChanged()) {
                pushPIDF();
            }

            double target = flywheelRunning ? TARGET_VELOCITY : 0.0;
            flywheel.setVelocity(target);

            double currentVelocity = flywheel.getVelocity();
            double error = target - currentVelocity;

            boolean currX = gamepad1.x;
            prevX = currX;

            telemetry.addData("Target Velocity", target);
            telemetry.addData("Current Velocity", currentVelocity);
            telemetry.addData("Error", error);
            telemetry.addData("kP", kP);
            telemetry.addData("kI", kI);
            telemetry.addData("kD", kD);
            telemetry.addData("kF", kF);
            telemetry.addData("Flywheel", flywheelRunning ? "RUNNING" : "STOPPED");
            telemetry.update();
        }

        // Echivalentul lui stop(): LinearOpMode nu permite override la stop()
        flywheel.setVelocity(0);
    }

    private boolean pidfChanged() {
        return kP != lastP || kI != lastI || kD != lastD || kF != lastF;
    }

    private void pushPIDF() {
        flywheel.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(kP, kI, kD, kF)
        );
        lastP = kP;
        lastI = kI;
        lastD = kD;
        lastF = kF;
    }
}