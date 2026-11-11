package org.firstinspires.ftc.teamcode.OpMode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.math.TuretaAutoAim;
import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.systems.Shooter;
import org.firstinspires.ftc.teamcode.systems.intake;

@TeleOp(name = "Teleop", group = "teleop")
public class    teleop extends LinearOpMode {
    public enum State {INTAKE, SCORARE}

    public static double TARGET_X = 0.0;
    public static double TARGET_Y = 0.0;

    private intake intake;
    private Shooter shooter;
    private TuretaAutoAim autoAim;

    private volatile State currentState = State.INTAKE;

    @Override
    public void runOpMode() throws InterruptedException {
        // ---------- INIT
        intake  = new intake(hardwareMap);
        shooter = new Shooter(hardwareMap);

        drivetrainThread thread2Class = new drivetrainThread();
        Thread thread2 = new Thread(thread2Class);

        autoAim = new TuretaAutoAim(hardwareMap, thread2Class.drive);
        autoAim.setTarget(TARGET_X, TARGET_Y);

        shooter.stop_all();

        Edge shootEdge = new Edge();
        Edge transfer = new Edge();
        Edge aimToggle = new Edge();
        Edge resetEdge = new Edge();
        boolean shotRequested = false;

        waitForStart();
        thread2.start();

        try {
            while (opModeIsActive()) {

                if (resetEdge.rising(gamepad1.dpad_right)) {
                    thread2Class.resetPos();
                }

                if (aimToggle.rising(gamepad1.triangle)) {
                    autoAim.toggle();
                }

                switch (currentState) {
                    case INTAKE:
                        // TODO transfer
                        intakes(gamepad1.right_trigger - gamepad1.left_trigger);

                        if (transfer.rising(gamepad1.square)) {
                            intakes(0);
                            shooter.spinUp();
                            shootEdge.reset(gamepad1.cross);
                            shotRequested = false;
                            currentState = State.SCORARE;
                        }
                        break;

                    case SCORARE:
                        // TODO tureta 2 servo-uri
                        if (shootEdge.rising(gamepad1.cross)) {
                            shotRequested = true;
                        }
                        shooter.spinUp();
                        boolean aimOk = !autoAim.isEnabled() || autoAim.isAimed();
                        if (shotRequested && shooter.at_speed() && aimOk) {
                            shoot();
                            sleep(100);
                            shooter.stop_all();
                            shotRequested = false;
                            transfer.reset(gamepad1.square);
                            currentState = State.INTAKE;
                        }
                        break;
                }

                telemetry.addData("State", currentState);
                telemetry.addData("AutoAim", autoAim.isEnabled() ? "ON" : "OFF (centru)");
                telemetry.addData("Aimed", autoAim.isAimed());
                telemetry.addData("Shot requested", shotRequested);
                telemetry.addData("At speed", shooter.at_speed());
                telemetry.addData("Turret req/cmd", "%.1f / %.1f",
                        autoAim.getRequiredAngle(), autoAim.getCommandedAngle());
                telemetry.addData("Distance", "%.1f", autoAim.getDistance());
                telemetry.update();
            }
        } finally {
            thread2.interrupt();
            thread2.join(200);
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
                    drive.pinpoint.setPosition(new Pose2d(new Vector2d(0, 0), drive.pose.heading));
                    resetRequested = false;
                }

                drive.updatePoseEstimate();
                autoAim.update();

                if (isRunning) {
                    drive.setDrivePowers(new PoseVelocity2d(
                            new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                            -gamepad1.right_stick_x));
                }
                telemetry.addData("X: ",drive.pose.position.x);
                telemetry.addData("Y: ",drive.pose.position.y);
                telemetry.addData("Heading: ",Math.toDegrees(drive.pose.heading.toDouble()));
                telemetry.update();
                try {
                    Thread.sleep(20);
                } catch (InterruptedException e) {
                    break;
                }
            }
        }
    }
}