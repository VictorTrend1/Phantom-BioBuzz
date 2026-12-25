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

    public static double TURETA_CENTRU = 0.5;

    public static double TARGET_X = 45;
    public static double TARGET_Y = -1.5;

    // true = tureta urmareste tinta si in INTAKE, ca sa fie deja aliniata la SCORARE
    public static boolean URMARIRE_INTAKE = false;
    public static boolean VERIFICA_TINTA = true;
    public static double REARMARE_MS = 250;
    public static double IGNORA_ANULARE_MS = 300;

    private intake intake;
    private transfer transfer;
    private Shooter shooter;
    private floare floare;
    private senzor senzor;

    private volatile State currentState = State.INTAKE;

    @Override
    public void runOpMode() throws InterruptedException {
        intake   = new intake(hardwareMap);
        transfer = new transfer(hardwareMap);
        shooter  = new Shooter(hardwareMap);
        floare   = new floare(hardwareMap);
        senzor   = new senzor(hardwareMap);

        drivetrainThread thread2Class = new drivetrainThread();
        Thread thread2 = new Thread(thread2Class);

        shooter.stop_all();
        thread2Class.autoAim.setPoz(TURETA_CENTRU);
        floare.sus();

        Edge spinEdge   = new Edge();
        Edge floareEdge = new Edge();
        Edge deblocEdge = new Edge();

        ElapsedTime golTimer  = new ElapsedTime();
        ElapsedTime autoTimer = new ElapsedTime();
        boolean armat = true;

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        waitForStart();
        thread2.start();

        try {
            while (opModeIsActive()) {

                double distSus = senzor.distanta();
                double distJos = senzor.distant_jos();
                boolean bila = distSus <= senzor.threshold;
                boolean bila_jos = distJos <= senzor.threshold2;
                boolean plin = false;
                if (bila && bila_jos) {
                    plin = armat;
                    armat = false;
                    golTimer.reset();
                } else if (golTimer.milliseconds() >= REARMARE_MS) {
                    armat = true;
                }

                if (floareEdge.rising(gamepad1.triangle)) floare.toggle();

                double trig = gamepad1.left_trigger - gamepad1.right_trigger;
                intake.set_power(trig);

                if (currentState == State.INTAKE && bila) {
                    transfer.set_power(0);
                } else {
                    transfer.set_power(trig * 0.9);
                }

                switch (currentState) {
                    case INTAKE:
                        shooter.stop_all();

                        if (spinEdge.rising(gamepad1.left_bumper) || plin) {
                            if (plin) autoTimer.reset();
                            shooter.spinUp();
                            deblocEdge.reset(gamepad1.circle);
                            currentState = State.SCORARE;
                        }
                        break;

                    case SCORARE:
                        shooter.spinUp();

                        if (deblocEdge.rising(gamepad1.circle)) {
                            shooter.deblocat();
                        }
                        if (gamepad1.right_bumper && shooter.atSpeed()
                                && (thread2Class.poateTrage() || gamepad1.cross)) {
                            shooters();
                            shooter.stop_all();
                            armat = true;
                            currentState = State.INTAKE;
                            break;
                        }
                        if (spinEdge.rising(gamepad1.left_bumper)
                                && autoTimer.milliseconds() >= IGNORA_ANULARE_MS) {
                            shooter.stop_all();
                            currentState = State.INTAKE;
                            break;
                        }
                        break;
                }

                telemetry.addData("State", currentState);
                telemetry.addData("RPM", shooter.getRPM());
                telemetry.addData("distanta_geos", distJos);
                telemetry.addData("Dist (mm)", "%.1f", distSus);
                telemetry.addData("Floare", floare.isSus() ? "SUS" : "JOS");
                telemetry.addData("Tureta ", thread2Class.autoAim.isEnabled() ? "AUTO" : "MANUAL");
                telemetry.addData("Poate trage", thread2Class.poateTrage());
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

        private volatile boolean inRaza = false;

        private final Edge autoEdge  = new Edge();
        private final Edge resetEdge = new Edge();

        public boolean poateTrage() { return !VERIFICA_TINTA || !autoAim.isEnabled() || inRaza; }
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
            }
            boolean urmareste = URMARIRE_INTAKE && autoAim.isEnabled();
            if (currentState != State.SCORARE && !urmareste) {
                return;
            }

            if (autoAim.isEnabled()) {
                autoAim.move();
            } else {
                autoAim.setPoz(TURETA_CENTRU);
            }
        }
    }
}