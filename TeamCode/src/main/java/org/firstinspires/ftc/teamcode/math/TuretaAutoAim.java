package org.firstinspires.ftc.teamcode.math;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.systems.tureta;


@Config
public class TuretaAutoAim {

    public static double SERVO_CENTER = 0.50;
    public static double TURRET_DEG_PER_SERVO_RANGE = 350.0;
    public static double SERVO_DIRECTION = 1.0;
    public static double MARGIN_DEG = 0.5;

    public static double TURRET_OFFSET_X = 0.0;
    public static double TURRET_OFFSET_Y = 0.0;

    public static double LATENCY_S = 0.04;
    public static double VEL_FILTER = 0.4;
    public static double PROJECTILE_SPEED = 0.0;

    public static double FLIP_HYST_DEG = 15.0;
    public static double SERVO_SPEED_DEG_PER_S = 300.0;
    public static double AIM_TOL_DEG = 2.0;
    public static double MAX_AIM_OMEGA_DEG_PER_S = 90.0;
    public static double MIN_DIST = 3.0;
    public static double SERVO_DEADBAND = 0.0005;

    private final tureta tureta;
    private final PinpointDrive drive;

    private volatile double targetX = 0.0;
    private volatile double targetY = 0.0;
    private volatile boolean enabled = true;
    private volatile double trimDeg = 0.0;

    private volatile double requiredDeg = 0.0;
    private volatile double commandedDeg = 0.0;
    private volatile double estimatedDeg = 0.0;
    private volatile boolean reachable = false;
    private volatile double distance = 0.0;
    private volatile double omega = 0.0;

    private long lastNanos = 0;
    private boolean hasLast = false;
    private double lastX, lastY, lastH;
    private double vx = 0.0, vy = 0.0;
    private double lastCmdDeg = Double.NaN;
    private double lastServoPos = Double.NaN;

    public TuretaAutoAim(HardwareMap hardwareMap, PinpointDrive drive) {
        this.tureta = new tureta(hardwareMap);
        this.drive = drive;
    }

    public void setTarget(double x, double y) {
        this.targetX = x;
        this.targetY = y;
    }

    public void setEnabled(boolean on) { enabled = on; }
    public boolean isEnabled()         { return enabled; }
    public void toggle()               { enabled = !enabled; }

    public void addTrim(double deg)    { trimDeg += deg; }
    public void resetTrim()            { trimDeg = 0.0; }
    public double getTrim()            { return trimDeg; }

    private static double limitA() { return (0.0 - SERVO_CENTER) * TURRET_DEG_PER_SERVO_RANGE / SERVO_DIRECTION; }
    private static double limitB() { return (1.0 - SERVO_CENTER) * TURRET_DEG_PER_SERVO_RANGE / SERVO_DIRECTION; }
    private static double minDeg() { return Math.min(limitA(), limitB()) + MARGIN_DEG; }
    private static double maxDeg() { return Math.max(limitA(), limitB()) - MARGIN_DEG; }

    public void update() {
        long now = System.nanoTime();
        double dt = (lastNanos == 0) ? 0.0 : (now - lastNanos) * 1e-9;
        lastNanos = now;

        Pose2d pose = drive.pose;
        double x = pose.position.x;
        double y = pose.position.y;
        double h = pose.heading.toDouble();

        estimateVelocity(x, y, h, dt);

        double cmd;
        boolean ok = false;

        if (!enabled) {
            cmd = 0.0;
            requiredDeg = 0.0;
            lastCmdDeg = Double.NaN;
        } else {
            double hp = h + omega * LATENCY_S;
            double cos = Math.cos(hp);
            double sin = Math.sin(hp);
            double turretX = x + vx * LATENCY_S + TURRET_OFFSET_X * cos - TURRET_OFFSET_Y * sin;
            double turretY = y + vy * LATENCY_S + TURRET_OFFSET_X * sin + TURRET_OFFSET_Y * cos;

            double aimX = targetX;
            double aimY = targetY;
            double dist = Math.hypot(aimX - turretX, aimY - turretY);
            if (PROJECTILE_SPEED > 1e-6) {
                for (int i = 0; i < 2; i++) {
                    double t = dist / PROJECTILE_SPEED;
                    aimX = targetX - vx * t;
                    aimY = targetY - vy * t;
                    dist = Math.hypot(aimX - turretX, aimY - turretY);
                }
            }
            distance = dist;

            if (dist < MIN_DIST) {
                cmd = Double.isNaN(lastCmdDeg) ? 0.0 : lastCmdDeg;
            } else {
                double fieldAngle = Math.atan2(aimY - turretY, aimX - turretX);
                double req = wrapDeg(Math.toDegrees(fieldAngle - hp) + trimDeg);

                double lo = minDeg();
                double hi = maxDeg();
                cmd = clamp(req, lo, hi);


                if (!Double.isNaN(lastCmdDeg) && Math.abs(cmd - lastCmdDeg) > 180.0
                        && (cmd < lo + FLIP_HYST_DEG || cmd > hi - FLIP_HYST_DEG)) {
                    cmd = (lastCmdDeg > (lo + hi) / 2.0) ? hi : lo;
                }

                ok = Math.abs(wrapDeg(req - cmd)) <= AIM_TOL_DEG;
                requiredDeg = req;
            }
            lastCmdDeg = cmd;
        }

        double step = SERVO_SPEED_DEG_PER_S * dt;
        estimatedDeg += clamp(cmd - estimatedDeg, -step, step);

        commandedDeg = cmd;
        reachable = ok;

        double pos = angleToServo(cmd);
        if (Double.isNaN(lastServoPos) || Math.abs(pos - lastServoPos) >= SERVO_DEADBAND) {
            tureta.setPoz(pos);
            lastServoPos = pos;
        }
    }

    private void estimateVelocity(double x, double y, double h, double dt) {
        if (hasLast && dt > 1e-3 && dt < 0.25) {
            double dx = x - lastX;
            double dy = y - lastY;
            double dh = wrapRad(h - lastH);
            if (Math.hypot(dx, dy) > 6.0 || Math.abs(dh) > 1.0) {
                // pose was reset / jumped, not real motion
                vx = 0.0; vy = 0.0; omega = 0.0;
            } else {
                double a = clamp(VEL_FILTER, 0.05, 1.0);
                vx += a * (dx / dt - vx);
                vy += a * (dy / dt - vy);
                omega += a * (dh / dt - omega);
            }
        } else {
            vx = 0.0; vy = 0.0; omega = 0.0;
        }
        lastX = x; lastY = y; lastH = h;
        hasLast = true;
    }

    public static double angleToServo(double turretDeg) {
        double pos = SERVO_CENTER + SERVO_DIRECTION * turretDeg / TURRET_DEG_PER_SERVO_RANGE;
        return clamp(pos, 0.0, 1.0);
    }

    public boolean isAimed() {
        return enabled
                && reachable
                && Math.abs(estimatedDeg - commandedDeg) <= AIM_TOL_DEG
                && Math.abs(Math.toDegrees(omega)) <= MAX_AIM_OMEGA_DEG_PER_S;
    }

    public boolean isReachable()      { return reachable; }
    public double getRequiredAngle()  { return requiredDeg; }
    public double getCommandedAngle() { return commandedDeg; }
    public double getEstimatedAngle() { return estimatedDeg; }
    public double getDistance()       { return distance; }
    public tureta getTureta()         { return tureta; }

    private static double wrapRad(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private static double wrapDeg(double a) {
        return Math.toDegrees(wrapRad(Math.toRadians(a)));
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}