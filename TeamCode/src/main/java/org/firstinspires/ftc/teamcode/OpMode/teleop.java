package org.firstinspires.ftc.teamcode.OpMode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.math.TuretaAutoAim;
import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.systems.Shooter;
import org.firstinspires.ftc.teamcode.systems.intake;
import org.firstinspires.ftc.teamcode.systems.tureta;

@Config
@TeleOp(name = "Teleop", group = "teleop")
public class teleop extends LinearOpMode {
    public enum State {INTAKE, SCORARE}

    // TODO: real goal position, inches, in the SAME frame as the robot pose.
    public static double TARGET_X = 0.0;
    public static double TARGET_Y = 0.0;



    public static double RESET_X = 0.0;
    public static double RESET_Y = 0.0;
    public static double RESET_H_DEG = 0.0;

    public static double TRIM_STEP_DEG = 1.0;

    private intake intake;
    private Shooter shooter;
    private TuretaAutoAim autoAim;
    private tureta tureta;

    private volatile State currentState = State.INTAKE;

    @Override
    public void runOpMode() throws InterruptedException {
        // ---------- INIT
        intake  = new intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        tureta = new tureta(hardwareMap);

        drivetrainThread thread2Class = new drivetrainThread();
        Thread thread2 = new Thread(thread2Class);

        autoAim = new TuretaAutoAim(hardwareMap, thread2Class.drive);
        autoAim.setTarget(TARGET_X, TARGET_Y);

        shooter.stop_all();
        tureta.setPoz(0.5);

        Edge shootEdge = new Edge();
        Edge transfer = new Edge();
        Edge aimToggle = new Edge();
        Edge scorare = new Edge();
        Edge resetEdge = new Edge();
        Edge trimLeft = new Edge();
        Edge trimRight = new Edge();
        boolean shotRequested = false;

        waitForStart();
        thread2.start();

        try {
            while (opModeIsActive()) {

//                autoAim.setTarget(TARGET_X, TARGET_Y);
//
//                if (resetEdge.rising(gamepad1.dpad_right)) {
//                    thread2Class.resetPos();
//                    autoAim.resetTrim();
//                }
//
//                if (aimToggle.rising(gamepad1.triangle)) {
//                    autoAim.toggle();
//                }


                if (trimLeft.rising(gamepad1.left_bumper))   autoAim.addTrim(+TRIM_STEP_DEG);
                if (trimRight.rising(gamepad1.right_bumper)) autoAim.addTrim(-TRIM_STEP_DEG);
                intakes(gamepad1.right_trigger - gamepad1.left_trigger);

                switch (currentState) {
                    case INTAKE:
                        shooter.stop_all();
                        // TODO transfer

                        if (transfer.rising(gamepad1.square)) {
                            intakes(0);
                            shooter.spinUp();
                            shootEdge.reset(gamepad1.cross);
                            shotRequested = false;
                            currentState = State.SCORARE;
                        }
                        if(scorare.rising(gamepad1.square)){
                            shooter.spinUp();
                            currentState = State.SCORARE;
                            shotRequested = false;
                        }
                        break;

                    case SCORARE:
                        // TODO tureta 2 servo-uri
                        if (shootEdge.rising(gamepad1.cross)) {
                            shotRequested = true;
                        }
                        shooter.spinUp();
//                        boolean aimOk = !autoAim.isEnabled() || autoAim.isAimed();
                        if (shotRequested && shooter.at_speed() /*&& aimOk*/) {
                            shoot();
                            sleep(100);
                            shooter.stop_all();
                            shotRequested = false;
                            transfer.reset(gamepad1.square);
                            currentState = State.INTAKE;
                        }
                        if(shooter.at_speed()){
                            sleep(150);
                            shooter.deblocat();
                        }
                        if(scorare.rising(gamepad1.square)){
                            shooter.stop_all();
                            shotRequested = false;
                            currentState = State.INTAKE;
                        }
                        break;
                }

                telemetry.addData("State", currentState);
                telemetry.addData("RPM: ", shooter.getRPM());
                telemetry.addData("AutoAim", autoAim.isEnabled() ? "ON" : "OFF (centru)");
                telemetry.addData("Aimed", autoAim.isAimed());
                telemetry.addData("Reachable", autoAim.isReachable());
                telemetry.addData("Shot requested", shotRequested);
                telemetry.addData("At speed", shooter.at_speed());
                telemetry.addData("Turret req/cmd/est", "%.1f / %.1f / %.1f", autoAim.getRequiredAngle(), autoAim.getCommandedAngle(), autoAim.getEstimatedAngle());
                telemetry.addData("Trim", "%.1f", autoAim.getTrim());
                telemetry.addData("Distance", "%.1f", autoAim.getDistance());
                telemetry.addData("X", "%.2f", thread2Class.pozitie_x());
                telemetry.addData("Y", "%.2f", thread2Class.pozitie_y());
                telemetry.addData("Heading", "%.2f", thread2Class.pozitie_heading());
                telemetry.update();
            }
        } finally {
            thread2.interrupt();
            try {
                thread2.join(200);
            } catch (InterruptedException ignored) {
            }
            thread2Class.drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
            intakes(0);
            shooter.stop_all();
        }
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

    public void intakes(double pwr) {
        intake.set_power(pwr);
    }

    public void shoot() {
        shooter.deblocat();
        sleep(50);
        intake.intake_on();
        sleep(1000);
        intake.intake_off();
    }

    public class drivetrainThread implements Runnable {
        final PinpointDrive drive =
                new PinpointDrive(hardwareMap, new Pose2d(new Vector2d(0.0, 0.0), 0), false);

        volatile boolean isRunning = true;
        private volatile boolean resetRequested = false;

        public void resetPos() {
            resetRequested = true;
        }
        public double pozitie_x(){ return drive.pose.position.x;}
        public double pozitie_y(){ return drive.pose.position.y;}
        public double pozitie_heading(){ return Math.toDegrees(drive.pose.heading.toDouble());}

        @Override
        public void run() {
            while (opModeIsActive() && !Thread.currentThread().isInterrupted()) {
                if (resetRequested) {
                    drive.pose = new Pose2d(new Vector2d(RESET_X, RESET_Y), Math.toRadians(RESET_H_DEG));
                    resetRequested = false;
                }

                drive.updatePoseEstimate();

                if (isRunning) {
                    drive.setDrivePowers(new PoseVelocity2d(
                            new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                            -gamepad1.right_stick_x));
                }

                try {
                    Thread.sleep(5);
                } catch (InterruptedException e) {
                    break;
                }
            }
        }
    }
}