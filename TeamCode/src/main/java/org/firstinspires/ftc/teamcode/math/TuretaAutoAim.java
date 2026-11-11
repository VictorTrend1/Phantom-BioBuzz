package org.firstinspires.ftc.teamcode.math;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.systems.tureta;

@Config
public class TuretaAutoAim {

    public static double SERVO_CENTER = 0.50;

    public static double TURRET_DEG_PER_SERVO_RANGE = 350.0;

    public static double SERVO_DIRECTION = 1.0;




    public static double TURRET_OFFSET_X = 0.0;
    public static double TURRET_OFFSET_Y = 0.0;

    public static double SETTLE_MS = 150;

    private final tureta tureta;
    private final PinpointDrive drive;

    private volatile double targetX = 0.0;
    private volatile double targetY = 0.0;

    private volatile double requiredDeg = 0.0;
    private volatile double commandedDeg = 0.0;
    private volatile boolean reachable = false;
    private volatile double distance = 0.0;

    private volatile boolean enabled = true;

    private double anchorDeg = Double.NaN;
    private final ElapsedTime settleTimer = new ElapsedTime();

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

    public static double MARGIN_DEG = 0.5;

    private static double minDeg() {
        double a = (0.0 - SERVO_CENTER) * TURRET_DEG_PER_SERVO_RANGE / SERVO_DIRECTION;
        double b = (1.0 - SERVO_CENTER) * TURRET_DEG_PER_SERVO_RANGE / SERVO_DIRECTION;
        return Math.min(a, b) + MARGIN_DEG;
    }

    private static double maxDeg() {
        double a = (0.0 - SERVO_CENTER) * TURRET_DEG_PER_SERVO_RANGE / SERVO_DIRECTION;
        double b = (1.0 - SERVO_CENTER) * TURRET_DEG_PER_SERVO_RANGE / SERVO_DIRECTION;
        return Math.max(a, b) - MARGIN_DEG;
    }
    public void update() {
        if (!enabled) {
            reachable = false;
            requiredDeg = 0.0;
            commandedDeg = 0.0;
            anchorDeg = Double.NaN;
            tureta.setPoz(angleToServo(0.0));
            return;
        }

        Pose2d pose = drive.pose;
        double heading = pose.heading.toDouble();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        double turretX = pose.position.x + TURRET_OFFSET_X * cos - TURRET_OFFSET_Y * sin;
        double turretY = pose.position.y + TURRET_OFFSET_X * sin + TURRET_OFFSET_Y * cos;

        double dx = targetX - turretX;
        double dy = targetY - turretY;
        double dist = Math.hypot(dx, dy);
        distance = dist;
        if (dist < 1e-3) return;

        double fieldAngle = Math.atan2(dy, dx);
        double req = Math.toDegrees(wrapRad(fieldAngle - heading));

        reachable = req >= minDeg() && req <= maxDeg();
        double cmd = clamp(req, minDeg(), maxDeg());

        requiredDeg = req;
        commandedDeg = cmd;

        if (Double.isNaN(anchorDeg) || Math.abs(cmd - anchorDeg) > 2.0) {
            anchorDeg = cmd;
            settleTimer.reset();
        }

        tureta.setPoz(angleToServo(cmd));
    }

    public static double angleToServo(double turretDeg) {
        double pos = SERVO_CENTER + SERVO_DIRECTION * turretDeg / TURRET_DEG_PER_SERVO_RANGE;
        return clamp(pos, 0.0, 1.0);
    }

    public boolean isAimed() {
        return reachable && settleTimer.milliseconds() > SETTLE_MS;
    }

    public boolean isReachable()      { return reachable; }
    public double getRequiredAngle()  { return requiredDeg; }
    public double getCommandedAngle() { return commandedDeg; }
    public double getDistance()       { return distance; }
    public tureta getTureta()         { return tureta; }

    private static double wrapRad(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}