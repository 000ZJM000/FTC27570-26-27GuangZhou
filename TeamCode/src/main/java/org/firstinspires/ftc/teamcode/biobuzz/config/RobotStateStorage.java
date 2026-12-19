package org.firstinspires.ftc.teamcode.biobuzz.config;

/**
 * Shared cross-OpMode handoff state between Autonomous and TeleOp.
 * Keeps field pose and last commanded mechanical turret angle across transitions without touching the robot.
 */
public final class RobotStateStorage {
    public static volatile boolean autoPoseValid = false;
    public static volatile double autoForwardMm = 0.0;
    public static volatile double autoLeftMm = 0.0;
    public static volatile double autoHeadingRad = 0.0;

    public static volatile boolean turretPhiValid = false;
    public static volatile double turretLastPhiRad = 0.0;

    private RobotStateStorage() {}

    public static void clear() {
        clearAutoPose();
        clearTurretPhi();
    }

    public static void clearAutoPose() {
        autoPoseValid = false;
        autoForwardMm = 0.0;
        autoLeftMm = 0.0;
        autoHeadingRad = 0.0;
    }

    public static void clearTurretPhi() {
        turretPhiValid = false;
        turretLastPhiRad = 0.0;
    }

    public static void recordAutoPose(double forwardMm, double leftMm, double headingRad) {
        if (!Double.isFinite(forwardMm) || !Double.isFinite(leftMm) || !Double.isFinite(headingRad)) return;
        autoForwardMm = forwardMm;
        autoLeftMm = leftMm;
        autoHeadingRad = headingRad;
        autoPoseValid = true;
    }

    public static void recordTurretPhi(double phiRad) {
        if (!Double.isFinite(phiRad)) return;
        turretLastPhiRad = phiRad;
        turretPhiValid = true;
    }

    public static boolean hasAutoPose() { return autoPoseValid; }

    public static boolean hasTurretPhi() { return turretPhiValid; }

    public static boolean autoPoseMovedFromOrigin() {
        return autoPoseValid && (Math.hypot(autoForwardMm, autoLeftMm) > 25.0 || Math.abs(autoHeadingRad) > Math.toRadians(2.0));
    }
}
