package org.firstinspires.ftc.teamcode.math;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.systems.tureta;

@Config
public class TuretaAutoAim {

    private final tureta tureta;
    private PinpointDrive drive;

    private double targetX = 0.0;
    private double targetY = 0.0;

    // false = auto-aim oprit, tureta ramane unde e
    private volatile boolean enabled = true;

    private static final double SERVO_POS_MIN = 0.1;
    private static final double SERVO_POS_MAX = 0.9;
    private static final double SERVO_CENTER = 0.50;
    private static final double SERVO_FULL_RANGE_DEG = 355.0;

    private volatile double calculatedPos = SERVO_CENTER;

    public static double GAIN = 1;
    public static double TURN_P = 0.05;
    public static double MIN_SPEED = 1.0;
    public static double TURRET_OFFSET_MM = 9.337;

    public static double CENTER_ZONE_X_MIN = 35;
    public static double CENTER_ZONE_X_MAX = 97;

    public static double AIM_Y_MIN = -28;
    public static double AIM_Y_MAX = 22;

    private PoseVelocity2d currentVelocity = new PoseVelocity2d(
            new Vector2d(0, 0), 0);

    public TuretaAutoAim(HardwareMap hardwareMap, PinpointDrive drive) {
        this.tureta = new tureta(hardwareMap);
        this.drive = drive;
    }

    public void start() {
        enabled = true;
    }

    public void stop() {
        enabled = false;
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

    public void setVelocity(PoseVelocity2d velocity) {
        if (velocity != null) {
            this.currentVelocity = velocity;
        }
    }

    public static double maxAngle() {
        return (SERVO_POS_MAX - SERVO_CENTER) * SERVO_FULL_RANGE_DEG;
    }

    public static double minAngle() {
        return (SERVO_POS_MIN - SERVO_CENTER) * SERVO_FULL_RANGE_DEG;
    }

    private double angleToServoPosition(double angleDegrees) {
        double servoPos = SERVO_CENTER + angleDegrees / SERVO_FULL_RANGE_DEG;
        return Math.max(SERVO_POS_MIN, Math.min(SERVO_POS_MAX, servoPos));
    }

    private double turretX() {
        return drive.pose.position.x + TURRET_OFFSET_MM / 25.4 * Math.cos(drive.pose.heading.toDouble());
    }

    private double turretY() {
        return drive.pose.position.y + TURRET_OFFSET_MM / 25.4 * Math.sin(drive.pose.heading.toDouble());
    }

    public boolean isInNoMoveZone() {
        double x = drive.pose.position.x;
        double y = drive.pose.position.y;
        boolean inCenterX = x >= CENTER_ZONE_X_MIN && x <= CENTER_ZONE_X_MAX;
        boolean inAimY = y >= AIM_Y_MIN && y <= AIM_Y_MAX;
        return inCenterX || !inAimY;
    }

    public boolean isInAimZone() {
        return !isInNoMoveZone();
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

    public boolean calculate() {
        if (isInNoMoveZone()) {
            calculatedPos = SERVO_CENTER;
            return false;
        }

        double deltaX = targetX - turretX();
        double deltaY = targetY - turretY();

        if (Math.hypot(deltaX, deltaY) < 0.001) {
            return false;
        }

        double requiredTurretAngle = getHeadingError() * GAIN - turnCompensation();

        if (Double.isNaN(requiredTurretAngle) || Double.isInfinite(requiredTurretAngle)) {
            return false;
        }

        requiredTurretAngle = normalizeAngle(requiredTurretAngle);
        calculatedPos = angleToServoPosition(requiredTurretAngle);
        return requiredTurretAngle >= minAngle() && requiredTurretAngle <= maxAngle();
    }

    public void move() {
        if (enabled) {
            tureta.setPoz(calculatedPos);
        }
    }

    public double getCalculatedPos() {
        return calculatedPos;
    }

    public boolean aimToTarget(double TOLERANCE) {
        if (!enabled) {
            return false; // oprit, nu misca servo-ul
        }
        boolean inRange = calculate();
        move();
        return inRange;
    }

    public boolean isAimed(double toleranceDegrees) {
        if (!enabled || isInNoMoveZone()) {
            return false;
        }

        double a = getHeadingError();
        return a >= minAngle() - toleranceDegrees && a <= maxAngle() + toleranceDegrees;
    }

    public double getHeadingError() {
        double deltaX = targetX - turretX();
        double deltaY = targetY - turretY();

        double destinationAngle = Math.toDegrees(Math.atan2(deltaY, deltaX));
        return normalizeAngle(destinationAngle - getRobotHeading());
    }

    public double getDistance() {
        return Math.hypot(targetX - turretX(), targetY - turretY());
    }

    private double getRobotHeading() {
        return Math.toDegrees(drive.pose.heading.toDouble());
    }

    private double normalizeAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    public tureta getTureta() {
        return tureta;
    }
}