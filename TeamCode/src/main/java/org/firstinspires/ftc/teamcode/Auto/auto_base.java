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
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.TurnConstraints;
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
import org.firstinspires.ftc.teamcode.systems.senzor;
import org.firstinspires.ftc.teamcode.systems.transfer;

import java.util.Arrays;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public abstract class auto_base extends LinearOpMode {
    protected intake intake;
    protected transfer transfer;
    protected Shooter shooter;
    protected floare floare;
    protected senzor senzor;
    protected PinpointDrive drive;
    protected TuretaAutoAim tureta;

    // waitUntil and shoot never wait for a condition longer than this, whatever number you give them
    protected double waitLimitMs = 8000;

    // same delays as shooters() in teleop
    private static final double BLOCKER_OPEN_MS = 100;
    private static final double BLOCKER_CLOSE_MS = 250;

    // when the time runs out, the turret can still lose the target for this long before the shot is given up
    private static final double MIN_PAUSE_MS = 300;

    private static final double MIN_DRIVE_INCHES = 0.25;
    private static final double SHORT_DRIVE_INCHES = 4;

    private boolean shooterRunning = false;
    private boolean intaking = false;

    // an action that has to clean up if it is stopped before its end
    private interface Cuttable extends Action {
        void cut();
    }

    // creates the systems and the drive, closes the blocker, sets the start position; the turret is created in your auto
    protected void initRobot(Pose2d startPose) {
        floare = new floare(hardwareMap);
        floare.sus();
        transfer = new transfer(hardwareMap);
        intake = new intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shooter.blocat();
        senzor = new senzor(hardwareMap);
        drive = new PinpointDrive(hardwareMap, startPose, true);
    }

    // runs the actions one after another; the turret aims all the time if the shooter is on
    protected void run(Action... actions) {
        Action all = new SequentialAction(actions);
        Actions.runBlocking(packet -> {
            Pose2d before = drive.pose;
            boolean running = all.run(packet);
            if (drive.pose == before) drive.updatePoseEstimate();
            if (intaking) updateTransfer();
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

    // runs all at the same time, ends when ANY of them is done; the others are cut and the wheels stop
    protected Action firstOf(Action... actions) {
        return new Cuttable() {
            @Override
            public boolean run(TelemetryPacket packet) {
                boolean running = true;
                for (Action action : actions) {
                    if (!action.run(packet)) running = false;
                }
                if (!running) {
                    cut();
                    stopDrive();
                }
                return running;
            }

            @Override
            public void cut() {
                for (Action action : actions) cutAction(action);
            }
        };
    }

    // runs both, ends when "until" is done; the first action is cut if it is still running
    protected Action doUntil(Action action, Action until) {
        return new Cuttable() {
            private boolean running = true;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (running) running = action.run(packet);
                if (until.run(packet)) return true;
                if (running) {
                    cutAction(action);
                    stopDrive();
                }
                return false;
            }

            @Override
            public void cut() {
                cutAction(action);
                cutAction(until);
            }
        };
    }

    // cleans up a stopped action, also when it is inside a group of actions
    private void cutAction(Action action) {
        if (action instanceof Cuttable) {
            ((Cuttable) action).cut();
        } else if (action instanceof SequentialAction) {
            for (Action a : ((SequentialAction) action).getInitialActions()) cutAction(a);
        } else if (action instanceof ParallelAction) {
            for (Action a : ((ParallelAction) action).getInitialActions()) cutAction(a);
        }
    }

    // stops the wheels
    private void stopDrive() {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
    }

    // drives in a straight line to x, y and turns to degrees, at normal speed
    // if the robot is already there it only turns
    protected Action goTo(double x, double y, double degrees) {
        return fromHere(() -> straight(x, y, degrees, 1));
    }

    // same as goTo with the speed multiplied by this number all the way: 0.5 = half speed, takes twice as long
    protected Action goSlow(double x, double y, double degrees, double multiplier) {
        double m = Range.clip(multiplier, 0.1, 1);
        return fromHere(() -> straight(x, y, degrees, m));
    }

    // Road Runner can't build a path without length, so under a quarter of an inch the robot only turns
    private Action straight(double x, double y, double degrees, double m) {
        Pose2d start = drive.pose;
        double heading = Math.toRadians(degrees);
        double inches = distance(start, x, y);
        double turn = Math.abs(Rotation2d.exp(heading).minus(start.heading));
        if (inches >= MIN_DRIVE_INCHES) {
            // on a short drive the turn decides the acceleration, so it starts and stops smoothly
            AccelConstraint accel = slowAccel(m);
            if (inches < SHORT_DRIVE_INCHES && turn > 0) {
                double limit = MecanumDrive.PARAMS.maxAngAccel * m * m * inches / turn;
                accel = new ProfileAccelConstraint(
                        Math.max(MecanumDrive.PARAMS.minProfileAccel * m * m, -limit),
                        Math.min(MecanumDrive.PARAMS.maxProfileAccel * m * m, limit));
            }
            return drive.actionBuilder(start)
                    .strafeToLinearHeading(new Vector2d(x, y), heading, slowVel(m), accel)
                    .build();
        }
        if (turn < Math.toRadians(0.5)) {
            return packet -> false;
        }
        return drive.actionBuilder(start)
                .turnTo(heading, new TurnConstraints(MecanumDrive.PARAMS.maxAngVel * m,
                        -MecanumDrive.PARAMS.maxAngAccel * m * m, MecanumDrive.PARAMS.maxAngAccel * m * m))
                .build();
    }

    private static double distance(Pose2d from, double x, double y) {
        return Math.hypot(x - from.position.x, y - from.position.y);
    }

    // drives fast to slowX, slowY, then slowly to x, y WITHOUT stopping between them
    // the fast part is a curve that arrives already lined up with the slow part, so leave some room around it
    protected Action goToThenSlow(double slowX, double slowY, double slowDegrees,
                                  double x, double y, double degrees, double multiplier) {
        double m = Range.clip(multiplier, 0.1, 1);
        return fromHere(() -> {
            Pose2d start = drive.pose;
            if (distance(start, slowX, slowY) < MIN_DRIVE_INCHES) return straight(x, y, degrees, m);
            if (Math.hypot(x - slowX, y - slowY) < MIN_DRIVE_INCHES) return straight(x, y, degrees, 1);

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
    // the transfer stops while the top sensor sees a ball, like in teleop
    protected Action intakeOn() {
        return new InstantAction(() -> {
            intake.intake_on();
            intaking = true;
        });
    }

    // intake at quarter power, transfer stopped; keeps the balls inside while driving
    protected Action intakeHold() {
        return new InstantAction(this::hold);
    }

    // stops the intake and the transfer
    protected Action intakeOff() {
        return new InstantAction(() -> setFeed(false));
    }

    private void updateTransfer() {
        if (senzor.bila()) transfer.off();
        else transfer.on();
    }

    private void hold() {
        intaking = false;
        intake.set_power(-0.25);
        transfer.off();
    }

    private void setFeed(boolean on) {
        intaking = false;
        if (on) {
            intake.intake_on();
            transfer.on();
        } else {
            intake.intake_off();
            transfer.off();
        }
    }

    // shoots NOW, no checks: opens the blocker, feeds for ms, closes it; flywheel stays on
    protected Action feed(double ms) {
        return new Shot(false, 0, ms);
    }

    // waits until at speed and locked, feeds for feedMs, then stops the flywheel
    // if the flywheel is still not at speed after maxWaitMs (weak battery, encoder cable out) it shoots anyway
    // skips the shot only if the turret can't hit the target after maxWaitMs; needs shooterOn() before it
    // pauses the feed while the target can't be hit; waiting and pauses share maxWaitMs
    protected Action shoot(double maxWaitMs, double feedMs) {
        return new Shot(true, Math.min(maxWaitMs, waitLimitMs), feedMs);
    }

    private enum Step {WAITING, OPENING, FEEDING, CLOSING, DONE}

    private class Shot implements Cuttable {
        private final boolean check;
        private final double maxWaitMs;
        private final double feedMs;

        private Step step = Step.WAITING;
        private ElapsedTime timer;
        private double fedMs = 0;
        private double pausedMs = 0;

        Shot(boolean check, double maxWaitMs, double feedMs) {
            this.check = check;
            this.maxWaitMs = maxWaitMs;
            this.feedMs = feedMs;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (timer == null) timer = new ElapsedTime();

            switch (step) {
                case WAITING:
                    boolean timeout = timer.milliseconds() >= maxWaitMs;
                    if (!check || readyToShoot() || (timeout && shooterRunning && canHit())) {
                        pausedMs = Math.min(timer.milliseconds(), maxWaitMs - MIN_PAUSE_MS);
                        shooter.deblocat();
                        next(Step.OPENING);
                    } else if (timeout && (!shooterRunning || timer.milliseconds() >= maxWaitMs + MIN_PAUSE_MS)) {
                        finish();
                    }
                    break;

                case OPENING:
                    if (timer.milliseconds() >= BLOCKER_OPEN_MS) {
                        setFeed(true);
                        next(Step.FEEDING);
                    }
                    break;

                case FEEDING:
                    double loopMs = timer.milliseconds();
                    timer.reset();
                    boolean canHit = !check || canHit();
                    if (canHit) fedMs += loopMs;
                    else pausedMs += loopMs;

                    if (fedMs >= feedMs) {
                        setFeed(false);
                        next(Step.CLOSING);
                    } else if (!canHit && pausedMs >= maxWaitMs) {
                        hold();
                        next(Step.CLOSING);
                    } else if (canHit) {
                        setFeed(true);
                    } else {
                        hold();
                    }
                    break;

                case CLOSING:
                    if (timer.milliseconds() >= BLOCKER_CLOSE_MS) finish();
                    break;
            }
            return step != Step.DONE;
        }

        // the shot was cut by firstOf or doUntil: close the blocker and keep the remaining balls inside
        @Override
        public void cut() {
            if (timer == null || step == Step.DONE) return;
            if (step == Step.OPENING || step == Step.FEEDING) hold();
            finish();
        }

        private void next(Step step) {
            this.step = step;
            timer.reset();
        }

        private void finish() {
            step = Step.DONE;
            shooter.blocat();
            if (check) stopShooter();
        }
    }

    // true when the flywheel is at speed and the turret is locked on the target
    protected boolean readyToShoot() {
        return shooter.atSpeed() && canHit();
    }

    // true when the turret is locked on the target, or when the auto has no turret
    private boolean canHit() {
        return tureta == null || tureta.canShoot();
    }
}
