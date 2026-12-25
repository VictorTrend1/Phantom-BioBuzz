package org.firstinspires.ftc.teamcode.Auto;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.math.TuretaAutoAim;
import org.firstinspires.ftc.teamcode.systems.Shooter;
import org.firstinspires.ftc.teamcode.systems.floare;
import org.firstinspires.ftc.teamcode.systems.intake;
import org.firstinspires.ftc.teamcode.systems.transfer;

import java.util.Arrays;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public abstract class auto_base extends LinearOpMode {
    protected intake intake;
    protected transfer transfer;
    protected Shooter shooter;
    protected floare floare;
    protected PinpointDrive drive;
    protected TuretaAutoAim tureta;

    // waitUntil and shoot never wait for a condition longer than this, whatever number you give them
    protected double waitLimitMs = 8000;

    private boolean shooterRunning = false;

    // creates the systems and the drive, closes the blocker, sets the start position; the turret is created in your auto
    protected void initRobot(Pose2d startPose) {
        floare = new floare(hardwareMap);
        floare.sus();
        transfer = new transfer(hardwareMap);
        intake = new intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shooter.blocat();
        drive = new PinpointDrive(hardwareMap, startPose, true);
    }

    // runs the actions one after another; the turret aims all the time if the shooter is on
    protected void run(Action... actions) {
        Action all = new SequentialAction(actions);
        Actions.runBlocking(packet -> {
            Pose2d before = drive.pose;
            boolean running = all.run(packet);
            if (drive.pose == before) drive.updatePoseEstimate();
            if (tureta != null) tureta.update(drive.pinpoint.getVelocityRR(), shooterRunning);
            return running;
        });
    }

    // runs all at the same time, ends when ALL are done
    protected Action together(Action... actions) {
        return new ParallelAction(actions);
    }

    // waits ms, then runs the actions one after another
    protected Action after(double ms, Action... actions) {
        return new SequentialAction(waitFor(ms), new SequentialAction(actions));
    }

    // waits ms; use this inside run(), not sleep()
    protected Action waitFor(double ms) {
        return new SleepAction(ms / 1000.0);
    }

    // waits until the condition is true, or until maxWaitMs passes
    protected Action waitUntil(BooleanSupplier condition, double maxWaitMs) {
        return new Action() {
            private ElapsedTime timer;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (timer == null) timer = new ElapsedTime();
                return !condition.getAsBoolean() && timer.milliseconds() < Math.min(maxWaitMs, waitLimitMs);
            }
        };
    }

    // condition for waitUntil: true only after it stayed true for ms without a break
    protected BooleanSupplier heldFor(double ms, BooleanSupplier condition) {
        return new BooleanSupplier() {
            private ElapsedTime timer;

            @Override
            public boolean getAsBoolean() {
                if (!condition.getAsBoolean()) {
                    timer = null;
                    return false;
                }
                if (timer == null) timer = new ElapsedTime();
                return timer.milliseconds() >= ms;
            }
        };
    }

    // runs all at the same time, ends when ANY of them is done and stops the wheels
    protected Action firstOf(Action... actions) {
        return packet -> {
            boolean running = true;
            for (Action action : actions) {
                if (!action.run(packet)) running = false;
            }
            if (!running) stopDrive();
            return running;
        };
    }

    // runs both, ends when "until" is done; the first action is cut if it is still running
    protected Action doUntil(Action action, Action until) {
        return new Action() {
            private boolean running = true;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (running) running = action.run(packet);
                if (until.run(packet)) return true;
                if (running) stopDrive();
                return false;
            }
        };
    }

    // stops the wheels
    private void stopDrive() {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
    }

    // drives in a straight line to x, y and turns to degrees, at normal speed
    protected Action goTo(double x, double y, double degrees) {
        return fromHere(() -> drive.actionBuilder(drive.pose)
                .strafeToLinearHeading(new Vector2d(x, y), Math.toRadians(degrees))
                .build());
    }

    // same as goTo with the speed multiplied by this number all the way: 0.5 = half speed, takes twice as long
    protected Action goSlow(double x, double y, double degrees, double multiplier) {
        double m = Range.clip(multiplier, 0.1, 1);
        return fromHere(() -> drive.actionBuilder(drive.pose)
                .strafeToLinearHeading(new Vector2d(x, y), Math.toRadians(degrees), slowVel(m), slowAccel(m))
                .build());
    }

    // drives fast to slowX, slowY, then slowly to x, y WITHOUT stopping between them
    // the fast part is a curve that arrives already lined up with the slow part, so leave some room around it
    protected Action goToThenSlow(double slowX, double slowY, double slowDegrees,
                                  double x, double y, double degrees, double multiplier) {
        double m = Range.clip(multiplier, 0.1, 1);
        return fromHere(() -> {
            Pose2d start = drive.pose;
            double fastDirection = Math.atan2(slowY - start.position.y, slowX - start.position.x);
            double slowDirection = Math.atan2(y - slowY, x - slowX);
            VelConstraint vel = new MinVelConstraint(Arrays.asList(
                    slowVel(m),
                    new TranslationalVelConstraint(slowTopSpeed(Math.hypot(x - slowX, y - slowY), m))
            ));

            TrajectoryActionBuilder path = drive.actionBuilder(start)
                    .setTangent(fastDirection)
                    .splineToSplineHeading(new Pose2d(slowX, slowY, Math.toRadians(slowDegrees)), slowDirection);

            if (slowDegrees == degrees) {
                return path.splineToConstantHeading(new Vector2d(x, y), slowDirection, vel, slowAccel(m)).build();
            }
            return path.splineToSplineHeading(new Pose2d(x, y, Math.toRadians(degrees)), slowDirection, vel, slowAccel(m)).build();
        });
    }

    // normal speed limits multiplied by m
    private VelConstraint slowVel(double m) {
        return new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(MecanumDrive.PARAMS.maxWheelVel * m),
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel * m)
        ));
    }

    // m * m so that everything takes exactly 1 / m longer
    private AccelConstraint slowAccel(double m) {
        return new ProfileAccelConstraint(MecanumDrive.PARAMS.minProfileAccel * m * m, MecanumDrive.PARAMS.maxProfileAccel * m * m);
    }

    // the highest speed goSlow would reach on a drive of this length
    private double slowTopSpeed(double inches, double m) {
        double accel = MecanumDrive.PARAMS.maxProfileAccel;
        double decel = -MecanumDrive.PARAMS.minProfileAccel;
        return m * Math.sqrt(2 * inches * accel * decel / (accel + decel));
    }

    // builds the path only when its turn comes, so it starts from where the robot really is
    // if Pinpoint gives an impossible position it retries for 500 ms, then skips this drive
    protected Action fromHere(Supplier<Action> path) {
        return new Action() {
            private ElapsedTime timer;
            private Action action;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (timer == null) timer = new ElapsedTime();
                if (action == null) {
                    if (!positionOk()) return timer.milliseconds() < 500;
                    action = path.get();
                }
                return action.run(packet);
            }
        };
    }

    // false if the position is not a number or is far outside the field (inches)
    private boolean positionOk() {
        Pose2d pose = drive.pose;
        return Math.abs(pose.position.x) < 200
                && Math.abs(pose.position.y) < 200
                && !Double.isNaN(pose.heading.toDouble());
    }

    // starts the flywheel and the turret aiming
    protected Action shooterOn() {
        return new InstantAction(() -> {
            shooter.spinUp();
            shooterRunning = true;
        });
    }

    // stops the flywheel and the turret aiming, closes the blocker
    protected Action shooterOff() {
        return new InstantAction(this::stopShooter);
    }

    private void stopShooter() {
        shooter.stop_all();
        shooterRunning = false;
    }

    // intake and transfer at full power, until you turn them off
    protected Action intakeOn() {
        return new InstantAction(() -> {
            intake.intake_on();
            transfer.on();
        });
    }

    // intake at quarter power, transfer stopped; keeps the balls inside while driving
    protected Action intakeHold() {
        return new InstantAction(() -> {
            intake.set_power(-0.25);
            transfer.off();
        });
    }

    // stops the intake and the transfer
    protected Action intakeOff() {
        return new InstantAction(() -> {
            intake.intake_off();
            transfer.off();
        });
    }

    // shoots NOW, no checks: opens the blocker, feeds for ms, closes it; flywheel stays on
    protected Action feed(double ms) {
        return new SequentialAction(
                new InstantAction(() -> shooter.deblocat()),
                intakeOn(),
                waitFor(ms),
                intakeOff(),
                new InstantAction(() -> shooter.blocat())
        );
    }

    // waits until at speed and locked, feeds for feedMs, then stops the flywheel
    // skips the shot if it is not ready in maxWaitMs; needs shooterOn() before it
    protected Action shoot(double maxWaitMs, double feedMs) {
        return new Action() {
            private final Action feed = feed(feedMs);
            private ElapsedTime timer;
            private boolean feeding = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (timer == null) timer = new ElapsedTime();
                if (feeding || readyToShoot()) {
                    feeding = true;
                    if (feed.run(packet)) return true;
                } else if (timer.milliseconds() < Math.min(maxWaitMs, waitLimitMs)) {
                    return true;
                }
                stopShooter();
                return false;
            }
        };
    }

    // true when the flywheel is at speed and the turret is locked on the target
    protected boolean readyToShoot() {
        return shooter.atSpeed() && (tureta == null || tureta.canShoot());
    }
}
