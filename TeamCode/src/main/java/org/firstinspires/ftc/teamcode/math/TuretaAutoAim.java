package org.firstinspires.ftc.teamcode.math;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.systems.tureta;

@Config
public class TuretaAutoAim {

    private final tureta tureta;
    private final PinpointDrive drive;

    private final double targetInitX;
    private final double targetInitY;
    private volatile double targetX;
    private volatile double targetY;

    private volatile double zoneXMin;
    private volatile double zoneXMax;
    private volatile double aimYMin;
    private volatile double aimYMax;

    private volatile boolean trackInIntake;
    private volatile boolean checkAim;

    // false = manual, tureta sta pe TURETA_CENTRU
    private volatile boolean enabled = true;
    private volatile boolean inRange = false;

    private static final double SERVO_POS_MIN = 0.1;
    private static final double SERVO_POS_MAX = 0.9;
    private static final double SERVO_CENTER = 0.50;

    private double calculatedPos = SERVO_CENTER;
    private volatile double lastPos = SERVO_CENTER;
    private double estimatedPos = SERVO_CENTER;
    private static final double MAX_LOOP_S = 0.05;
    private double loopTolerance = 0.0;
    private long lastNanos = 0;

    public static double SERVO_FULL_RANGE_DEG = 355.0;
    public static double CENTER_TRIM_DEG = 0.0;
    public static double TURRET_OFFSET_X = 9.337 / 25.4;
    public static double TURRET_OFFSET_Y = 0.0;
    public static double LATENCY_S = 0.0;
    public static double FLIGHT_TIME_S = 0.0;
    public static double TURN_P = 0.05;
    public static double MIN_SPEED = 1.0;
    public static boolean AIM_IN_NO_ZONE = false;
    public static double SERVO_SPEED_DEG_PER_S = 300.0;
    public static double AIM_TOL_DEG = 2.0;
    public static double TURETA_CENTRU = 0.5;

    private PoseVelocity2d currentVelocity = new PoseVelocity2d(
            new Vector2d(0, 0), 0);

    public TuretaAutoAim(HardwareMap hardwareMap, PinpointDrive drive,
                         double targetX, double targetY,
                         double zoneXMin, double zoneXMax, double aimYMin, double aimYMax,
                         boolean trackInIntake, boolean checkAim) {
        this.tureta = new tureta(hardwareMap);
        this.drive = drive;
        this.targetInitX = targetX;
        this.targetInitY = targetY;
        setTarget(targetX, targetY);
        setZone(zoneXMin, zoneXMax, aimYMin, aimYMax);
        setTrackInIntake(trackInIntake);
        setCheckAim(checkAim);
    }

    public void update(PoseVelocity2d velocity, boolean shooterOn) {
        if (velocity != null) {
            currentVelocity = velocity;
        }

        updateEstimate();
        inRange = calculate() && isAligned();

        if (shooterOn || trackInIntake || !enabled) {
            move();
        }
    }

    public boolean canShoot() {
        return !checkAim || !enabled || inRange;
    }

    public boolean isInRange() {
        return inRange;
    }

    public void toggle() {
        enabled = !enabled;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public void setTarget(double x, double y) {
        this.targetX = x;
        this.targetY = y;
    }

    public void resetTarget() {
        setTarget(targetInitX, targetInitY);
    }

    public void setZone(double xMin, double xMax, double yMin, double yMax) {
        zoneXMin = xMin;
        zoneXMax = xMax;
        aimYMin = yMin;
        aimYMax = yMax;
    }

    public void setTrackInIntake(boolean trackInIntake) {
        this.trackInIntake = trackInIntake;
    }

    public void setCheckAim(boolean checkAim) {
        this.checkAim = checkAim;
    }

    public void setPoz(double poz) {
        lastPos = poz;
        tureta.setPoz(poz);
    }

    public void center() {
        setPoz(TURETA_CENTRU);
    }

    private static double maxAngle() {
        return (SERVO_POS_MAX - SERVO_CENTER) * SERVO_FULL_RANGE_DEG;
    }

    private static double minAngle() {
        return (SERVO_POS_MIN - SERVO_CENTER) * SERVO_FULL_RANGE_DEG;
    }

    private double angleToServoPosition(double angleDegrees) {
        double servoPos = SERVO_CENTER + angleDegrees / SERVO_FULL_RANGE_DEG;
        return Math.max(SERVO_POS_MIN, Math.min(SERVO_POS_MAX, servoPos));
    }

    private double turretX(double x, double heading) {
        return x + TURRET_OFFSET_X * Math.cos(heading) - TURRET_OFFSET_Y * Math.sin(heading);
    }

    private double turretY(double y, double heading) {
        return y + TURRET_OFFSET_X * Math.sin(heading) + TURRET_OFFSET_Y * Math.cos(heading);
    }

    private boolean isInNoMoveZone() {
        double x = drive.pose.position.x;
        double y = drive.pose.position.y;
        boolean inCenterX = x >= zoneXMin && x <= zoneXMax;
        boolean inAimY = y >= aimYMin && y <= aimYMax;
        return inCenterX || !inAimY;
    }

    // 1/|v|, cu |v| limitat inferior la MIN_SPEED
    private double inverseSpeed() {
        double speed = Math.hypot(currentVelocity.linearVel.x, currentVelocity.linearVel.y);
        return 1.0 / Math.max(speed, MIN_SPEED);
    }

    // P * 1/|v| * viteza unghiulara (grade/s)
    private double turnCompensation() {
        return TURN_P * inverseSpeed() * Math.toDegrees(currentVelocity.angVel);
    }

    private void updateEstimate() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0.0 : (now - lastNanos) * 1e-9;
        lastNanos = now;

        double servoStep = SERVO_SPEED_DEG_PER_S * dt / SERVO_FULL_RANGE_DEG;
        estimatedPos += Math.max(-servoStep, Math.min(servoStep, lastPos - estimatedPos));
        // a single slow loop must not make a turret that is still turning look aligned
        loopTolerance = SERVO_SPEED_DEG_PER_S * Math.min(dt, MAX_LOOP_S) / SERVO_FULL_RANGE_DEG;
    }

    private boolean isAligned() {
        return Math.abs(calculatedPos - estimatedPos) <= AIM_TOL_DEG / SERVO_FULL_RANGE_DEG + loopTolerance;
    }

    private boolean calculate() {
        boolean noMoveZone = isInNoMoveZone();
        if (noMoveZone && !AIM_IN_NO_ZONE) {
            calculatedPos = lastPos;
            return false;
        }

        if (getDistance() < 0.001) {
            return false;
        }

        double requiredTurretAngle = angleToTarget(LATENCY_S, FLIGHT_TIME_S) + CENTER_TRIM_DEG - turnCompensation();

        if (Double.isNaN(requiredTurretAngle) || Double.isInfinite(requiredTurretAngle)) {
            return false;
        }

        requiredTurretAngle = normalizeAngle(requiredTurretAngle);
        boolean reachable = requiredTurretAngle >= minAngle() && requiredTurretAngle <= maxAngle();

        // tinta e in spate: daca tureta e deja la o limita, ramane acolo in loc sa se intoarca degeaba
        if (!reachable && isAtLimit()) {
            calculatedPos = lastPos;
        } else {
            calculatedPos = angleToServoPosition(requiredTurretAngle);
        }
        return !noMoveZone && reachable;
    }

    private void move() {
        if (enabled) {
            setPoz(calculatedPos);
        } else {
            center();
        }
    }

    private boolean isAtLimit() {
        return lastPos == SERVO_POS_MIN || lastPos == SERVO_POS_MAX;
    }

    private double angleToTarget(double leadSeconds, double flightSeconds) {
        Pose2d pose = drive.pose;
        double x = pose.position.x + currentVelocity.linearVel.x * leadSeconds;
        double y = pose.position.y + currentVelocity.linearVel.y * leadSeconds;
        double heading = pose.heading.toDouble() + currentVelocity.angVel * leadSeconds;

        double deltaX = targetX - currentVelocity.linearVel.x * flightSeconds - turretX(x, heading);
        double deltaY = targetY - currentVelocity.linearVel.y * flightSeconds - turretY(y, heading);

        double destinationAngle = Math.toDegrees(Math.atan2(deltaY, deltaX));
        return normalizeAngle(destinationAngle - Math.toDegrees(heading));
    }

    public double getHeadingError() {
        return angleToTarget(0, 0);
    }

    public double getDistance() {
        Pose2d pose = drive.pose;
        double heading = pose.heading.toDouble();
        return Math.hypot(targetX - turretX(pose.position.x, heading),
                targetY - turretY(pose.position.y, heading));
    }

    private double normalizeAngle(double angle) {
        angle %= 360;
        if (angle > 180) angle -= 360;
        if (angle < -180) angle += 360;
        return angle;
    }
}