package org.firstinspires.ftc.teamcode.OpMode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.math.TuretaAutoAim;


@Config
@TeleOp(name = "Tureta Debug", group = "debug")
public class TuretaDebug extends LinearOpMode {

    public enum Mode {SERVO, UNGHI, AUTOAIM}

    public static double TARGET_X = 48.0;
    public static double TARGET_Y = 0.0;
    public static double FRONT_DIST = 48.0;

    @Override
    public void runOpMode() throws InterruptedException {
        PinpointDrive drive = new PinpointDrive(hardwareMap, new Pose2d(new Vector2d(0, 0), 0), true);
        TuretaAutoAim autoAim = new TuretaAutoAim(hardwareMap, drive);

        double oldDeadband = TuretaAutoAim.SERVO_DEADBAND;
        TuretaAutoAim.SERVO_DEADBAND = 0.0;

        Mode mode = Mode.SERVO;
        double servoPos = TuretaAutoAim.SERVO_CENTER;
        double angleDeg = 0.0;

        Edge eMode = new Edge(), eL = new Edge(), eR = new Edge(), eU = new Edge(), eD = new Edge();
        Edge eCross = new Edge(), eSquare = new Edge(), eCircle = new Edge();
        Edge eLb = new Edge(), eRb = new Edge();

        telemetry.addLine("Gata. TRIANGLE = schimba modul");
        telemetry.update();

        waitForStart();

        long last = System.nanoTime();

        try {
            while (opModeIsActive()) {
                long now = System.nanoTime();
                double loopMs = (now - last) / 1e6;
                last = now;

                drive.updatePoseEstimate();
                drive.setDrivePowers(new PoseVelocity2d(
                        new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                        -gamepad1.right_stick_x));

                Pose2d p = drive.pose;
                double h = p.heading.toDouble();

                if (eMode.rising(gamepad1.triangle)) {
                    mode = Mode.values()[(mode.ordinal() + 1) % Mode.values().length];
                }

                boolean left = eL.rising(gamepad1.dpad_left);
                boolean right = eR.rising(gamepad1.dpad_right);
                boolean up = eU.rising(gamepad1.dpad_up);
                boolean down = eD.rising(gamepad1.dpad_down);
                boolean cross = eCross.rising(gamepad1.cross);
                boolean square = eSquare.rising(gamepad1.square);
                boolean circle = eCircle.rising(gamepad1.circle);
                boolean lb = eLb.rising(gamepad1.left_bumper);
                boolean rb = eRb.rising(gamepad1.right_bumper);

                telemetry.addData("MOD", mode + "   (TRIANGLE = urmatorul)");
                telemetry.addData("Loop", "%.1f ms", loopMs);
                telemetry.addData("Robot", "x=%.2f  y=%.2f  h=%.1f deg",
                        p.position.x, p.position.y, Math.toDegrees(h));
                telemetry.addLine();

                switch (mode) {
                    case SERVO:
                        if (left) servoPos -= 0.01;
                        if (right) servoPos += 0.01;
                        if (down) servoPos -= 0.001;
                        if (up) servoPos += 0.001;
                        if (cross) servoPos = 0.5;
                        servoPos = Math.max(0.0, Math.min(1.0, servoPos));
                        autoAim.getTureta().setPoz(servoPos);

                        telemetry.addData("Servo pos", "%.3f", servoPos);
                        telemetry.addLine("dpad L/R = 0.01, dpad U/D = 0.001, CROSS = 0.5");
                        break;

                    case UNGHI:
                        if (left) angleDeg += 5;
                        if (right) angleDeg -= 5;
                        if (up) angleDeg += 1;
                        if (down) angleDeg -= 1;
                        if (cross) angleDeg = 0;
                        if (square) angleDeg = 90;
                        if (circle) angleDeg = -90;
                        double pos = TuretaAutoAim.angleToServo(angleDeg);
                        autoAim.getTureta().setPoz(pos);

                        telemetry.addData("Unghi cerut", "%.1f deg  (+ = stanga)", angleDeg);
                        telemetry.addData("Servo pos", "%.3f", pos);
                        telemetry.addData("CENTER / RANGE / DIR", "%.3f / %.1f / %.0f",
                                TuretaAutoAim.SERVO_CENTER,
                                TuretaAutoAim.TURRET_DEG_PER_SERVO_RANGE,
                                TuretaAutoAim.SERVO_DIRECTION);
                        telemetry.addLine("SQUARE = +90, CIRCLE = -90, CROSS = 0");
                        telemetry.addLine("La +90 merge spre dreapta? -> SERVO_DIRECTION = -1");
                        telemetry.addLine("La +90 face mai mult/mai putin de 90? -> schimba RANGE");
                        break;

                    case AUTOAIM:
                        if (cross) {
                            TARGET_X = p.position.x + FRONT_DIST * Math.cos(h);
                            TARGET_Y = p.position.y + FRONT_DIST * Math.sin(h);
                        }
                        if (square) {
                            drive.pose = new Pose2d(new Vector2d(0, 0), 0);
                        }
                        if (lb) autoAim.addTrim(+1);
                        if (rb) autoAim.addTrim(-1);

                        autoAim.setEnabled(true);
                        autoAim.setTarget(TARGET_X, TARGET_Y);
                        autoAim.update();

                        double dist = autoAim.getDistance();
                        telemetry.addData("Tinta", "x=%.1f  y=%.1f", TARGET_X, TARGET_Y);
                        telemetry.addData("Distanta", "%.1f in", dist);
                        telemetry.addData("Unghi cerut", "%.1f deg", autoAim.getRequiredAngle());
                        telemetry.addData("Unghi comandat", "%.1f deg", autoAim.getCommandedAngle());
                        telemetry.addData("Unghi estimat", "%.1f deg", autoAim.getEstimatedAngle());
                        telemetry.addData("Servo pos", "%.3f",
                                TuretaAutoAim.angleToServo(autoAim.getCommandedAngle()));
                        telemetry.addData("Trim", "%.1f deg", autoAim.getTrim());
                        telemetry.addData("Reachable", autoAim.isReachable());
                        telemetry.addData("Aimed", autoAim.isAimed());

                }

                telemetry.update();
            }
        } finally {
            TuretaAutoAim.SERVO_DEADBAND = oldDeadband;
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        }
    }

    private static final class Edge {
        private boolean prev = false;

        boolean rising(boolean now) {
            boolean r = now && !prev;
            prev = now;
            return r;
        }
    }
}