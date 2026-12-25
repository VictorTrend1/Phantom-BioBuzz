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

    // true = keeps the position from the auto, false = starts from 0, 0, 0
    public static boolean KEEP_AUTO_POSITION = false;

    public static double REARM_MS = 250;
    public static double CANCEL_IGNORE_MS = 300;
    public static double BUTTON_COOLDOWN_MS = 200;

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
        thread2Class.autoAim.center();
        floare.sus();

        Edge spinEdge   = new Edge();
        Edge floareEdge = new Edge();
        Edge deblocEdge = new Edge();

        ElapsedTime notFullTimer  = new ElapsedTime();
        ElapsedTime autoTimer = new ElapsedTime();
        boolean armed = true;

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        waitForStart();
        thread2.start();

        try {
            while (opModeIsActive()) {

                double distTop = senzor.distanta();
                double distBottom = senzor.distant_jos();
                boolean bila = distTop <= senzor.threshold;
                boolean bila_jos = distBottom <= senzor.threshold2;
                boolean full = false;
                if (bila && bila_jos) {
                    full = armed;
                    armed = false;
                    notFullTimer.reset();
                } else if (notFullTimer.milliseconds() >= REARM_MS) {
                    armed = true;
                }

                if (floareEdge.rising(gamepad1.triangle)) floare.toggle();

                double trig = gamepad1.left_trigger - gamepad1.right_trigger;
                intake.set_power(trig);

                if (currentState == State.INTAKE && bila) {
                    transfer.set_power(0);
                } else {
                    transfer.set_power(trig);
                }

                switch (currentState) {
                    case INTAKE:
                        shooter.stop_all();

                        if (spinEdge.rising(gamepad1.left_bumper) || full) {
                            if (full) autoTimer.reset();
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
                                && (thread2Class.autoAim.canShoot() || gamepad1.cross)) {
                            shooters();
                            shooter.stop_all();
                            armed = true;
                            currentState = State.INTAKE;
                            break;
                        }
                        if (spinEdge.rising(gamepad1.left_bumper)
                                && autoTimer.milliseconds() >= CANCEL_IGNORE_MS) {
                            shooter.stop_all();
                            currentState = State.INTAKE;
                            break;
                        }
                        break;
                }

                telemetry.addData("State", currentState);
                telemetry.addData("RPM", shooter.getRPM());
                telemetry.addData("distanta_geos", distBottom);
                telemetry.addData("Dist (mm)", "%.1f", distTop);
                telemetry.addData("Floare", floare.isSus() ? "SUS" : "JOS");
                telemetry.addData("Tureta ", thread2Class.autoAim.isEnabled() ? "AUTO" : "MANUAL");
                telemetry.addData("Can shoot", thread2Class.autoAim.canShoot());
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
        private final ElapsedTime timer = new ElapsedTime();
        private boolean prev = false;

        public boolean rising(boolean now) {
            boolean r = now && !prev && timer.milliseconds() >= BUTTON_COOLDOWN_MS;
            prev = now;
            if (r) timer.reset();
            return r;
        }

        void reset(boolean value) {
            prev = value;
        }
    }

    public class drivetrainThread implements Runnable {
        final PinpointDrive drive =
                new PinpointDrive(hardwareMap, new Pose2d(new Vector2d(0.0, 0.0), 0), !KEEP_AUTO_POSITION);
        final TuretaAutoAim autoAim = new TuretaAutoAim(hardwareMap, drive,
                45, -1.5,       // tinta x, y
                35, 97,         // nono square x min, max
                -28, 22,        // zona aia buna y min, max
                false, true);   // urmarire in INTAKE, verifica tinta

        private final Edge autoEdge  = new Edge();
        private final Edge resetEdge = new Edge();
        private final Edge targetEdge = new Edge();

        public double pozitie_x() { return drive.pose.position.x; }
        public double pozitie_y() { return drive.pose.position.y; }
        public double pozitie_heading() { return Math.toDegrees(drive.pose.heading.toDouble()); }

        @Override
        public void run() {
            while (opModeIsActive() && !Thread.currentThread().isInterrupted()) {
                drive.setDrivePowers(new PoseVelocity2d(
                        new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                        -gamepad1.right_stick_x));

                drive.updatePoseEstimate();
                PoseVelocity2d velocity = drive.pinpoint.getVelocityRR();

                updateTureta(velocity);
                updateFieldPoints();

                try {
                    Thread.sleep(5);
                } catch (InterruptedException e) {
                    break;
                }
            }
        }

        private void updateFieldPoints() {
            if (resetEdge.rising(gamepad1.dpad_up)) {
                drive.pose = new Pose2d(new Vector2d(0.0, 0.0), 0);
                autoAim.resetTarget();
            }
            if (targetEdge.rising(gamepad1.dpad_right)) {
                autoAim.setTarget(pozitie_x(), pozitie_y());
            }
        }

        private void updateTureta(PoseVelocity2d velocity) {
            if (autoEdge.rising(gamepad1.square)) {
                autoAim.toggle();
            }
            autoAim.update(velocity, currentState == State.SCORARE);
        }
    }
}