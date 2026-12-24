package org.firstinspires.ftc.teamcode.OpMode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.math.TuretaAutoAim;
import org.firstinspires.ftc.teamcode.systems.Shooter;
import org.firstinspires.ftc.teamcode.systems.floare;
import org.firstinspires.ftc.teamcode.systems.intake;
import org.firstinspires.ftc.teamcode.systems.senzor;
import org.firstinspires.ftc.teamcode.systems.transfer;

@Config
@TeleOp(name = "Teleop", group = "teleop")
public class teleop extends LinearOpMode {
    public enum State {INTAKE, SCORARE}

    public static double TURETA_STEP   = 0.02;
    public static double TURETA_CENTRU = 0.5;

    public static double TARGET_X = 45;
    public static double TARGET_Y = -1.5;

    private intake intake;
    private transfer transfer;
    private Shooter shooter;
    private floare floare;
    private senzor senzor;

    private volatile State currentState = State.INTAKE;
    private boolean feeding = false;
    // pozitia manuala, scrisa in thread-ul 2, citita in telemetrie
    private volatile double turetaPoz = TURETA_CENTRU;

    @Override
    public void runOpMode() throws InterruptedException {
        // ---------- INIT
        intake   = new intake(hardwareMap);
        transfer = new transfer(hardwareMap);
        shooter  = new Shooter(hardwareMap);
        floare   = new floare(hardwareMap);
        senzor   = new senzor(hardwareMap);

        drivetrainThread thread2Class = new drivetrainThread();
        Thread thread2 = new Thread(thread2Class);

        shooter.stop_all();
        turetaPoz = TURETA_CENTRU;
        thread2Class.autoAim.getTureta().setPoz(TURETA_CENTRU);
        floare.sus();

        Edge spinEdge   = new Edge();
        Edge shootEdge  = new Edge();
        Edge floareEdge = new Edge();
        Edge deblocEdge = new Edge();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        waitForStart();
        thread2.start();

        try {
            while (opModeIsActive()) {


                boolean bila = senzor.bila();
                boolean bila_jos = senzor.bila_jos();

                // ---------- floare toggle
                if (floareEdge.rising(gamepad1.triangle)) floare.toggle();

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

                        if (spinEdge.rising(gamepad1.left_bumper) || (bila_jos && bila)) {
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
                telemetry.addData("RPM", shooter.getRPM());
                telemetry.addData("Feeding", feeding);
                telemetry.addData("distanta_geos", senzor.distant_jos());
                telemetry.addData("Dist (mm)", "%.1f", senzor.distanta());
                telemetry.addData("Floare", floare.isSus() ? "SUS" : "JOS");
                telemetry.addData("Tureta ", thread2Class.autoAim.isEnabled() ? "AUTO" : "MANUAL");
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
            intake.intake_off();
            transfer.off();
            shooter.stop_all();
        }
    }

    public void shooters() {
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
        final TuretaAutoAim autoAim = new TuretaAutoAim(hardwareMap, drive);

        volatile boolean inRaza = false;

        private final Edge autoEdge  = new Edge();
        private final Edge resetEdge = new Edge();

        public double pozitie_x() { return drive.pose.position.x; }
        public double pozitie_y() { return drive.pose.position.y; }
        public double pozitie_heading() { return Math.toDegrees(drive.pose.heading.toDouble()); }

        @Override
        public void run() {
            while (opModeIsActive() && !Thread.currentThread().isInterrupted()) {
                drive.setDrivePowers(new PoseVelocity2d(
                        new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                        -gamepad1.right_stick_x));

                PoseVelocity2d velocity = drive.updatePoseEstimate();

                updateTureta(velocity);
                if (resetEdge.rising(gamepad1.dpad_up)) {
                    drive.pose = new Pose2d(new Vector2d(0.0, 0.0), 0);
                }

                try {
                    Thread.sleep(5);
                } catch (InterruptedException e) {
                    break;
                }
            }
        }

        private void updateTureta(PoseVelocity2d velocity) {
            autoAim.setTarget(TARGET_X, TARGET_Y);
            autoAim.setVelocity(velocity);
            inRaza = autoAim.calculate();
            if (autoEdge.rising(gamepad1.square)) {
                autoAim.toggle();
                turetaPoz = TURETA_CENTRU;
            }
            if (currentState != State.SCORARE) {
                return;
            }

            if (autoAim.isEnabled()) {
                autoAim.move();
            } else {
                double poz = turetaPoz;
                turetaPoz = Range.clip(poz, 0.0, 1.0);
                autoAim.getTureta().setPoz(turetaPoz);
            }
        }
    }
}