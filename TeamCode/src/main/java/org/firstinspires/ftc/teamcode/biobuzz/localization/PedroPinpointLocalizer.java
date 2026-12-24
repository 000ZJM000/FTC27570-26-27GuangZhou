package org.firstinspires.ftc.teamcode.biobuzz.localization;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

/** PedroPathing 3.0 Localizer adapter backed by PinpointPose with transient-loss dead-reckoning grace. */
public final class PedroPinpointLocalizer implements Localizer {
    public static final double MM_PER_INCH = RobotConfig.MM_PER_INCH;
    private static final double FIELD_WIDTH_MM = RobotConfig.FIELD_SIZE_MM;
    private static final double TRANSIENT_LOSS_GRACE_SECONDS = 0.60;
    private final PinpointPose pinpoint;
    private double estForwardMm, estLeftMm;
    private double lastUpdateTime = Double.NaN;
    private boolean inTransientLoss;

    public PedroPinpointLocalizer(PinpointPose pinpoint) {
        this.pinpoint = pinpoint;
    }

    @Override public void setPose(Pose pose) {
        if (!pinpoint.anchor(fieldForwardMm(pose), fieldRightMm(pose), pose.heading())
                || !pinpoint.positionValid) {
            throw new IllegalStateException("Pinpoint 起点未就绪：" + pinpoint.status);
        }
        estForwardMm = pinpoint.forward;
        estLeftMm = pinpoint.left;
        lastUpdateTime = Maths.time();
        inTransientLoss = false;
    }

    public static boolean anchorRouteStart(PinpointPose pinpoint, Pose start) {
        if (!pinpoint.isReadyForAnchor()) return false;
        return pinpoint.anchor(fieldForwardMm(start), fieldRightMm(start), start.heading());
    }

    // Unified 144x144 in Driver POV: Red arrow = Forward (+X, 0..144 in), Blue arrow = Right (144 - Y, 0..144 in).
    public static double fieldForwardMm(Pose pose) { return pose.x() * MM_PER_INCH; }

    public static double fieldRightMm(Pose pose) {
        return FIELD_WIDTH_MM - pose.y() * MM_PER_INCH;
    }

    @Override public MotionState state() {
        double fwdMm = (!Double.isFinite(lastUpdateTime) || pinpoint.positionValid) ? pinpoint.forward : estForwardMm;
        double leftMm = (!Double.isFinite(lastUpdateTime) || pinpoint.positionValid) ? pinpoint.left : estLeftMm;
        Pose pose = new Pose(fwdMm / MM_PER_INCH, (FIELD_WIDTH_MM + leftMm) / MM_PER_INCH,
                pinpoint.heading);
        Velocity velocity = new Velocity(pinpoint.forwardVelocity / MM_PER_INCH,
                pinpoint.leftVelocity / MM_PER_INCH, pinpoint.yawRate);
        return MotionState.ofVelocity(pose, velocity);
    }

    @Override public void update() {
        double now = Maths.time();
        double dt = Double.isFinite(lastUpdateTime) ? Maths.clip(now - lastUpdateTime, 0.0, 0.10) : 0.0;
        lastUpdateTime = now;
        if (sample()) {
            estForwardMm = pinpoint.forward;
            estLeftMm = pinpoint.left;
            if (inTransientLoss) {
                RobotLog.ii("BioBuzzPinpoint", "Pedro localizer recovered from transient loss");
                inTransientLoss = false;
            }
            return;
        }
        if (pinpoint.recentlyLocated(TRANSIENT_LOSS_GRACE_SECONDS)) {
            estForwardMm += pinpoint.forwardVelocity * dt;
            estLeftMm += pinpoint.leftVelocity * dt;
            if (!inTransientLoss) {
                inTransientLoss = true;
                RobotLog.ww("BioBuzzPinpoint", "Pedro localizer transient hold (%s): dead-reckoning up to %.2fs",
                        pinpoint.status, TRANSIENT_LOSS_GRACE_SECONDS);
            }
            return;
        }
        throw new PositionUnavailable(pinpoint.status);
    }

    public boolean sample() {
        pinpoint.update();
        if (pinpoint.positionValid) {
            estForwardMm = pinpoint.forward;
            estLeftMm = pinpoint.left;
            inTransientLoss = false;
        }
        return pinpoint.positionValid;
    }

    public static final class PositionUnavailable extends IllegalStateException {
        PositionUnavailable(String status) { super("Pinpoint 定位失效：" + status); }
    }

    @Override public void reset() {
        lastUpdateTime = Double.NaN;
        inTransientLoss = false;
        if (!pinpoint.startImu()) throw new IllegalStateException(pinpoint.status);
    }
}
