package org.firstinspires.ftc.teamcode.OpMode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.systems.Shooter;
import org.firstinspires.ftc.teamcode.systems.floare;
import org.firstinspires.ftc.teamcode.systems.intake;
import org.firstinspires.ftc.teamcode.systems.senzor;
import org.firstinspires.ftc.teamcode.systems.transfer;
import org.firstinspires.ftc.teamcode.systems.tureta;

@Config
@TeleOp(name = "Teleop", group = "teleop")
public class teleop extends LinearOpMode {
    public enum State {INTAKE, SCORARE}


    public static double TURETA_STEP   = 0.02;
    public static double TURETA_CENTRU = 0.5;

    private intake intake;
    private transfer transfer;
    private Shooter shooter;
    private tureta tureta;
    private floare floare;
    private senzor senzor;

    private State currentState = State.INTAKE;
    private boolean feeding = false;
    private double turetaPoz = TURETA_CENTRU;

    @Override
    public void runOpMode() throws InterruptedException {
        // ---------- INIT
        intake   = new intake(hardwareMap);
        transfer = new transfer(hardwareMap);
        shooter  = new Shooter(hardwareMap);
        tureta   = new tureta(hardwareMap);
        floare   = new floare(hardwareMap);
        senzor   = new senzor(hardwareMap);

        drivetrainThread thread2Class = new drivetrainThread();
        Thread thread2 = new Thread(thread2Class);

        shooter.stop_all();
        tureta.setPoz(TURETA_CENTRU);
        floare.sus();


        Edge spinEdge   = new Edge();
        Edge shootEdge  = new Edge();
        Edge floareEdge = new Edge();
        Edge turLeft    = new Edge();
        Edge turRight   = new Edge();
        Edge turCenter  = new Edge();
        Edge deblocEdge = new Edge();
        boolean bilaPrev = false;
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        waitForStart();
        thread2.start();

        try {
            while (opModeIsActive()) {

                // shooter.update();

                boolean bila = senzor.bila();

                // ---------- tureta manual
                if (turLeft.rising(gamepad1.dpad_left))   turetaPoz += TURETA_STEP;
                if (turRight.rising(gamepad1.dpad_right)) turetaPoz -= TURETA_STEP;
                if (turCenter.rising(gamepad1.dpad_up))   turetaPoz = TURETA_CENTRU;
                turetaPoz = Range.clip(turetaPoz, 0.0, 1.0);
                tureta.setPoz(turetaPoz);

                // ---------- floare toggle
                if (floareEdge.rising(gamepad1.triangle)) floare.toggle();

                // ---------- intake / transfer pe triggere
                double trig = gamepad1.left_trigger - gamepad1.right_trigger;
                intake.set_power(trig);

                if (currentState == State.INTAKE && bila) {
                    transfer.set_power(0);
                } else {
                    transfer.set_power(trig * 0.9);
                }

                switch (currentState) {
                    case INTAKE: {
                        shooter.stop_all();


                        if (spinEdge.rising(gamepad1.left_bumper )) {
                            shooter.spinUp();
                            shootEdge.reset(gamepad1.cross);
                            deblocEdge.reset(gamepad1.circle);
                            feeding = false;
                            currentState = State.SCORARE;

                        }
                        break;
                    }

                    case SCORARE:
                        shooter.spinUp();

                        if (deblocEdge.rising(gamepad1.circle)) {
                            shooter.deblocat();
                        }

                        if (gamepad1.right_bumper && shooter.atSpeed()) {
                            shooters();
                            shooter.stop_all();
                            currentState = State.INTAKE;
                            break;
                        }
                        if (spinEdge.rising(gamepad1.left_bumper)) {
                            shooter.stop_all();
                            currentState = State.INTAKE;
                            break;
                        }
                        break;
                }
                double rpm = shooter.getRPM();
                telemetry.addData("State", currentState);
//                telemetry.addData("RPM", shooter.getRPM());
//                telemetry.addData("At speed", shooter.at_speed());
                telemetry.addData("Feeding", feeding);
                telemetry.addData("Bila", bila);
                telemetry.addData("Bila_geos", senzor.bila_jos());
                telemetry.addData("distanta_geos", senzor.distant_jos());
                telemetry.addData("Dist (mm)", "%.1f", senzor.distanta());
                telemetry.addData("Floare", floare.isSus() ? "SUS" : "JOS");
                telemetry.addData("Tureta", "%.3f", turetaPoz);
                telemetry.addData("X", "%.2f", thread2Class.pozitie_x());
                telemetry.addData("Y", "%.2f", thread2Class.pozitie_y());
                telemetry.addData("Heading", "%.2f", thread2Class.pozitie_heading());
                telemetry.addData("RPM: ", rpm);
                telemetry.update();
            }
        } finally {
            thread2.interrupt();
            try {
                thread2.join(200);
            } catch (InterruptedException ignored) {
            }
            thread2Class.drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
            intake.intake_off();
            transfer.off();
            shooter.stop_all();
        }
    }

    public void shooters(){
        shooter.deblocat();
        sleep(100);
        transfer.on();
        intake.intake_on();
        sleep(750);
        transfer.off();
        intake.intake_off();
        sleep(250);
        shooter.blocat();
        sleep(150);

    }

    public static final class Edge {
        private boolean prev = false;

        public boolean rising(boolean now) {
            boolean r = now && !prev;
            prev = now;
            return r;
        }

        void reset(boolean value) {
            prev = value;
        }
    }

    public class drivetrainThread implements Runnable {
        final PinpointDrive drive =
                new PinpointDrive(hardwareMap, new Pose2d(new Vector2d(0.0, 0.0), 0), true);

        public double pozitie_x(){ return drive.pose.position.x;}
        public double pozitie_y(){ return drive.pose.position.y;}
        public double pozitie_heading(){ return Math.toDegrees(drive.pose.heading.toDouble());}

        @Override
        public void run() {
            while (opModeIsActive() && !Thread.currentThread().isInterrupted()) {
                drive.updatePoseEstimate();
                drive.setDrivePowers(new PoseVelocity2d(
                        new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                        -gamepad1.right_stick_x));
                try {
                    Thread.sleep(5);
                } catch (InterruptedException e) {
                    break;
                }
            }
        }
    }
}