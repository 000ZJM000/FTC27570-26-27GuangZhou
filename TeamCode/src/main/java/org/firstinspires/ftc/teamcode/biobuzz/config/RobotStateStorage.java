package org.firstinspires.ftc.teamcode.biobuzz.config;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;

/**
 * Shared cross-OpMode handoff state between Autonomous and TeleOp.
 * Keeps field pose and last commanded mechanical turret angle across transitions without touching the robot.
 */
public final class RobotStateStorage {
    public static volatile boolean autoPoseValid = false;
    public static volatile double autoForwardMm = 0.0;
    public static volatile double autoLeftMm = 0.0;
    public static volatile double autoHeadingRad = 0.0;
    public static volatile HubImuHandoff autoHubImu;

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
        autoHubImu = null;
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

    /** Field-frame Hub IMU alignment saved at the last valid autonomous heading. */
    public static final class HubImuHandoff {
        public final double yawOffset;
        public final LogoFacingDirection logo;
        public final UsbFacingDirection usb;
        public final boolean verified;

        public HubImuHandoff(double yawOffset, LogoFacingDirection logo, UsbFacingDirection usb, boolean verified) {
            this.yawOffset = yawOffset;
            this.logo = logo;
            this.usb = usb;
            this.verified = verified;
        }
    }
}
