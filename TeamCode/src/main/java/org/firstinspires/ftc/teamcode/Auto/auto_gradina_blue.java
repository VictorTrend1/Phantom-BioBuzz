package org.firstinspires.ftc.teamcode.Auto;

import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.systems.Shooter;
import org.firstinspires.ftc.teamcode.systems.floare;
import org.firstinspires.ftc.teamcode.systems.intake;
import org.firstinspires.ftc.teamcode.systems.transfer;

import java.util.Arrays;

@Autonomous(name = "auto_gradina_blue")
public class auto_gradina_blue extends LinearOpMode {
    public intake intake;
    public transfer transfer;
    public Shooter Shooter;
    public floare floare;

    /** Trage 4 bile. */
    private void shoot4() {
        while(!Shooter.atSpeed() && opModeIsActive())
            sleep(700);           // să se stabilizeze după overshoot
        Shooter.deblocat();
        transfer.on();
        intake.intake_on();
        sleep(2000);
        Shooter.blocat();
        transfer.off();
        intake.intake_off();
    }

    @Override
    public void runOpMode() {
        floare = new floare(hardwareMap);
        floare.sus();
        transfer = new transfer(hardwareMap);
        intake = new intake(hardwareMap);
        Shooter = new Shooter(hardwareMap);
        Pose2d start = new Pose2d(0, 0, 0);
        PinpointDrive drive = new PinpointDrive(hardwareMap, start, true);
        AccelConstraint slow_acc = new ProfileAccelConstraint(-4, 10);
        VelConstraint slow_vel = new MinVelConstraint(Arrays.asList(
                new TranslationalVelConstraint(10),
                new AngularVelConstraint(Math.PI)
        ));

        Shooter.blocat();

        waitForStart();
        if (isStopRequested()) return;

        // thread care ține controller-ul shooter-ului activ tot autonomul
//            new Thread(() -> {
//                while (opModeIsActive()) {
//                    sleep(10);
//                }
//                Shooter.stop_all();
//            }).start();

        // ===== drum la shooting + spin up =====
        Shooter.spinUp();
        Actions.runBlocking(drive.actionBuilder(start)
                .strafeToLinearHeading(new Vector2d(11.5, -3.37), Math.toRadians(-30.0))
                .build());

        /// SHOOT 4 BILE
        shoot4();
//        // ===== intake =====
//        Shooter.stop_shooter();
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(drive.pose.position.x, drive.pose.position.y, drive.pose.heading.toDouble()))
//                        .strafeToLinearHeading(new Vector2d(-1.9, 15.49), Math.toRadians(90))
//                        .afterTime(0, () -> {
//                            intake.intake_on();
//                            transfer.on();
//                        })
//                        .strafeToLinearHeading(new Vector2d(-1.9,29.9), Math.toRadians(90), slow_vel, slow_acc)
//                        .build());
//        intake.intake_off();
//        transfer.off();
//        // ===== întoarcere + spin up =====
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(drive.pose.position.x, drive.pose.position.y, drive.pose.heading.toDouble()))
//                        .afterTime(0.3, () -> {
//                            intake.intake_off();
//                            transfer.off();
//                            Shooter.spinUp();
//                        })
//                        .strafeToLinearHeading(new Vector2d(10.8, -2.5), Math.toRadians(-31.0))
//                        .build());
//
//        /// SHOOT 4 BILE
//        shoot4();

        Shooter.stop_all();
        Shooter.spinUp();
        Actions.runBlocking(drive.actionBuilder(start)
                .strafeToLinearHeading(new Vector2d(91.36, 36.8), Math.toRadians(10.5))
                .build());
        sleep(3000);
    }




}