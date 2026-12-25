package org.firstinspires.ftc.teamcode.OpMode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.math.TuretaAutoAim;

@Config
@TeleOp(name = "Tureta Test", group = "Test")
public class TuretaTest extends LinearOpMode {

    public static double TARGET_X = 45;
    public static double TARGET_Y = -1.5;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        PinpointDrive drive = new PinpointDrive(hardwareMap, new Pose2d(0, 0, 0), true);
        TuretaAutoAim autoAim = new TuretaAutoAim(hardwareMap, drive,
                TARGET_X, TARGET_Y,
                35, 97,
                -28, 22,
                false, true);

        boolean aiming = false;
        boolean lastA = false, lastLeft = false, lastRight = false, lastX = false;
        double manualPos = 0.5;

        waitForStart();

        while (opModeIsActive()) {
            drive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                    -gamepad1.right_stick_x));

            drive.updatePoseEstimate();
            PoseVelocity2d velocity = drive.pinpoint.getVelocityRR();

            if (gamepad1.y) {
                drive.pose = new Pose2d(0, 0, 0);
            }

            autoAim.setTarget(TARGET_X, TARGET_Y);

            if (gamepad1.a && !lastA) {
                aiming = !aiming;
            }

            boolean inRaza = false;
            if (aiming) {
                autoAim.update(velocity, true);
                inRaza = autoAim.isInRange();
            } else {
                // calibrare: dpad stanga/dreapta muta servo-ul, X il centreaza
                boolean changed = false;
                if (gamepad1.dpad_left && !lastLeft) { manualPos += 0.01; changed = true; }
                if (gamepad1.dpad_right && !lastRight) { manualPos -= 0.01; changed = true; }
                if (gamepad1.x && !lastX) { manualPos = 0.5; changed = true; }
                manualPos = Math.max(0.15, Math.min(0.85, manualPos));
                if (changed) {
                    autoAim.setPoz(manualPos);
                }
            }

            lastA = gamepad1.a;
            lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right;
            lastX = gamepad1.x;

            telemetry.addData("auto-aim", aiming ? "ON" : "OFF");
            telemetry.addData("in raza", inRaza);
            telemetry.addData("servo manual", manualPos);
            telemetry.addData("unghi manual", (manualPos - 0.5) * TuretaAutoAim.SERVO_FULL_RANGE_DEG);
            telemetry.addData("x", drive.pose.position.x);
            telemetry.addData("y", drive.pose.position.y);
            telemetry.addData("heading", Math.toDegrees(drive.pose.heading.toDouble()));
            telemetry.addData("viteza liniara (inch/s)",
                    Math.hypot(velocity.linearVel.x, velocity.linearVel.y));
            telemetry.addData("viteza rotire (grade/s)", Math.toDegrees(velocity.angVel));
            telemetry.addData("unghi tinta", autoAim.getHeadingError());
            telemetry.addData("distanta", autoAim.getDistance());
            telemetry.update();
        }
    }
}