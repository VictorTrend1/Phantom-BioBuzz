package org.firstinspires.ftc.teamcode.Auto;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.math.TuretaAutoAim;
import org.firstinspires.ftc.teamcode.systems.senzor;

// Shoots while rolling. Before using it:
// 1. auto_example must work first
// 2. measure the real target x, y
// 3. tune FLIGHT_TIME_S in TuretaAutoAim
@Autonomous(name = "auto_example_moving")
public class auto_example_moving extends auto_base {
    @Override
    public void runOpMode() {
        initRobot(new Pose2d(0, 0, 0));
        senzor senzor = new senzor(hardwareMap);
        tureta = new TuretaAutoAim(hardwareMap, drive,
                30.6, -14.4,    // target x, y (estimate, measure it)
                35, 97,         // nono square x min, max
                -28, 22,        // good zone y min, max
                false, true);   // track in INTAKE, check aim

        waitForStart();
        if (isStopRequested()) return;

        // roll slowly, shoot when at speed and locked, leave when the shot is done
        // intakeHold keeps the balls inside at quarter power until the shot starts
        run(
                shooterOn(),
                intakeHold(),
                doUntil(
                        goSlow(11.5, -3.37, -30, 0.5),          // half speed
                        shoot(5000, 2000)                       // max wait, feed time
                )
        );

        // drive to the balls
        run(
                goTo(-1.9, 15.49, 90)
        );

        // intake slowly, both sensors on = 3 balls, so wait 500 ms more for the 4th
        // ends when the robot is full or when the drive ends, whichever is first
        run(
                intakeOn(),
                firstOf(
                        goSlow(-1.9, 29.9, 90, 0.25),
                        waitUntil(heldFor(500, () -> senzor.bila() && senzor.bila_jos()), 4000)
                )
        );

        // drive back holding the balls, shoot as soon as it can hit
        run(
                shooterOn(),
                intakeHold(),
                doUntil(
                        goSlow(10.8, -2.5, -31, 0.5),
                        shoot(6000, 2000)
                )
        );

        // starts right after the last shot
        run(
                goTo(91.36, 36.8, 10.5)
        );
    }
}
