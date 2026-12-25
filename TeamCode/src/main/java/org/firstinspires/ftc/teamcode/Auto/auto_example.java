package org.firstinspires.ftc.teamcode.Auto;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.math.TuretaAutoAim;

@Autonomous(name = "auto_example")
public class auto_example extends auto_base {
    @Override
    public void runOpMode() {
        initRobot(new Pose2d(0, 0, 0));
        tureta = new TuretaAutoAim(hardwareMap, drive,
                30.6, -14.4,    // target x, y
                35, 97,         // nono square x min, max
                -28, 22,        // good zone y min, max
                false, true);   // track in INTAKE, check aim

        waitForStart();
        if (isStopRequested()) return;

        // ===== drive to shooting + spin up =====
        run(
                together(
                        goTo(11.5, -3.37, -30),
                        intakeHold(),
                        shooterOn()
                ),
                shoot(3000, 2000)
        );

        // ===== intake =====
        run(
                goTo(-1.9, 15.49, 90),
                intakeOn(),
                goSlow(-1.9, 29.9, 90, 0.25),
                intakeHold()
        );

        // ===== drive back + spin up =====
        run(
                together(
                        goTo(10.8, -2.5, -31),
                        shooterOn()
                ),
                shoot(3000, 2000)
        );

        // ===== final position =====
        run(
                goTo(91.36, 36.8, 10.5),
                waitFor(3000)
        );
    }
}
