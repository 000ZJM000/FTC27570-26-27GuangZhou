package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.biobuzz.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.localization.PinpointPose;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.NonlinearJumpRamp;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.Range420;

/**
 * Pure direct-position 4x BYNX ULTRA servo turret controller (ST1..ST4).
 * Covers a rear-centered 420-degree active travel with overlap hysteresis, 360-degree unwrap,
 * forced 0.20s C1 nonlinear position-jump ramping, and zero external turret sensors or PID loops.
 */
public final class Turret {
    private enum ControlMode { IDLE, AIM, LOCK_FORWARD, DIRECT }

    private final TurretServoConfig servoConfig;
    private final TurretServoDrive drive;
    private final Range420 range;
    private final NonlinearJumpRamp jumpRamp = new NonlinearJumpRamp();
    private final double minPhi, maxPhi;

    private boolean engaged;
    private boolean freewheeling;
    private boolean fieldTracking;
    private ControlMode controlMode = ControlMode.IDLE;
    private int trackedGoal;
    private double worldBearing = Double.NaN;
    private double localHold = Double.NaN;
    private double lockedForwardPhi = 0.0;
    private double settleRemainingSec;
    private double pendingSettleAfterRamp;
    private double stillSeconds;
    private double estimatedPhi;
    private double estimatedSpeed;

    /** Current ramped mechanical angle phi (rad, 0 = straight forward 正前, CCW positive). */
    public double angle;
    /** Raw un-ramped desired mechanical angle phi (rad). */
    public double target;
    /** Current ramped angular speed command (rad/s). */
    public double speed;
    /** World-frame aiming error (rad). */
    public double worldError;

    public Turret(HardwareMap map, CalibrationStore store) {
        this.servoConfig = TurretServoConfig.load(store);
        this.drive = new TurretServoDrive(map, servoConfig);
        double lo = servoConfig.phiRightMinRad() + RobotConfig.TURRET_MARGIN;
        double hi = servoConfig.phiLeftMaxRad() - RobotConfig.TURRET_MARGIN;
        if (lo >= hi) {
            lo = servoConfig.phiRightMinRad();
            hi = servoConfig.phiLeftMaxRad();
        }
        this.minPhi = lo;
        this.maxPhi = hi;
        this.range = new Range420(minPhi, maxPhi);
    }

    public Turret(HardwareMap map, CalibrationStore store, BatteryVoltage unusedBattery) {
        this(map, store);
    }

    public TurretServoConfig servoConfig() { return servoConfig; }
    public TurretServoDrive servoDrive() { return drive; }

    public boolean calibrated() {
        return servoConfig.calibrated && servoConfig.isValid() && drive.hasHardware();
    }

    public double minPhiRad() { return minPhi; }
    public double maxPhiRad() { return maxPhi; }
    public double span() { return servoConfig.totalSpanRad(); }
    public double boreRelative() { return Maths.wrap(angle); }
    public double estimatedPhiRad() { return estimatedPhi; }
    public double estimatedBoreRelative() { return Maths.wrap(estimatedPhi); }
    public double nearestForwardPhi() { return range.nearestForward(angle); }
    public boolean motorResponding() { return drive.responding(); }
    public boolean ready() { return calibrated() && engaged && motorResponding(); }
    public boolean isFreewheeling() { return freewheeling; }
    public boolean isRamping() { return jumpRamp.isActive(); }
    public double rampedTarget() { return jumpRamp.rampedTarget(); }
    public boolean rewinding() { return range.rewinding; }
    public boolean targetReachable() { return range.reachable; }
    public double lastLogicalU() { return drive.lastLogicalU(); }
    public double shotAimTolerance() { return RobotConfig.SHOT_AIM_TOLERANCE; }

    public double previewPhi(double boreBearingRad) {
        return range.preview(boreBearingRad, angle);
    }

    /** Engages all 4 servos synchronously at initialPhiRad without a 0.2s startup jump. */
    public void engageAt(double initialPhiRad) {
        if (!calibrated()) return;
        double clamped = Maths.clip(Double.isFinite(initialPhiRad) ? initialPhiRad : 0.0, minPhi, maxPhi);
        angle = estimatedPhi = target = clamped;
        speed = estimatedSpeed = 0.0;
        engaged = true;
        freewheeling = false;
        controlMode = ControlMode.IDLE;
        range.reset();
        jumpRamp.reset();
        stillSeconds = 0.0;
        settleRemainingSec = RobotConfig.TURRET_SETTLE_SECONDS;
        drive.enableAllAtLogicalU(servoConfig.phiToLogicalU(angle));
    }

    /** True freewheel via setPwmDisable() when free=true; re-engages synchronized hold when free=false. */
    public void teachingMode(boolean free) {
        freewheeling = free;
        controlMode = ControlMode.IDLE;
        range.reset();
        jumpRamp.reset();
        speed = estimatedSpeed = 0.0;
        stillSeconds = 0.0;
        if (free) {
            engaged = false;
            drive.disableAll();
        } else if (calibrated()) {
            engageAt(angle);
        } else {
            engaged = false;
            drive.disableAll();
        }
    }

    /** Actively moves to nearest chassis forward (boreRelative = 0) using the 0.20s jump ramp. */
    public void lockAtForward(double dt) {
        if (!calibrated()) {
            stop();
            return;
        }
        if (!engaged) engageAt(angle);
        if (controlMode != ControlMode.LOCK_FORWARD) {
            lockedForwardPhi = range.nearestForward(angle);
            jumpRamp.trigger(angle, RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS);
            controlMode = ControlMode.LOCK_FORWARD;
        }
        fieldTracking = false;
        trackedGoal = 0;
        worldBearing = Double.NaN;
        localHold = Double.NaN;
        range.reset();
        target = lockedForwardPhi;
        commandPhi(lockedForwardPhi, 0.0, dt);
        worldError = Maths.wrap(lockedForwardPhi - estimatedPhi);
    }

    public boolean atForwardZero() {
        return ready() && !jumpRamp.isActive() && settleRemainingSec <= 0.0
                && Math.abs(boreRelative()) <= RobotConfig.SHOT_AIM_TOLERANCE
                && Math.abs(estimatedBoreRelative()) <= RobotConfig.SHOT_AIM_TOLERANCE;
    }

    /** Field-centric aiming with 70ms servo response pre-prediction, overlap hysteresis, and 360-deg unwrap. */
    public void aim(PinpointPose pose, int goalNumber, double bearing, double lineRate,
                    double yawTrim, double stick, double dt) {
        double safeRate = goalNumber == 0 || !Double.isFinite(lineRate) ? 0.0 : Maths.clip(lineRate, -8.0, 8.0);
        double leadHorizon = (pose != null && pose.headingUsable())
                ? Math.max(0.0, RobotConfig.TURRET_SERVO_LEAD_SECONDS) + pose.headingStaleSeconds(Maths.time())
                : 0.0;
        double predictedBearing = goalNumber == 0 ? bearing : Maths.wrap(bearing + safeRate * leadHorizon);
        aimInternal(pose, goalNumber, bearing, predictedBearing, safeRate, leadHorizon, yawTrim, dt);
    }

    /** Field-centric aiming using pre-evaluated current and 70ms-predicted world bearings from ShotMap SOTM. */
    public void aimPredicted(PinpointPose pose, int goalNumber, double currentBearing, double predictedBearing,
                             double lineRate, double yawTrim, double stick, double dt) {
        double safeRate = goalNumber == 0 || !Double.isFinite(lineRate) ? 0.0 : Maths.clip(lineRate, -8.0, 8.0);
        double leadHorizon = (pose != null && pose.headingUsable())
                ? Math.max(0.0, RobotConfig.TURRET_SERVO_LEAD_SECONDS) + pose.headingStaleSeconds(Maths.time())
                : 0.0;
        aimInternal(pose, goalNumber, currentBearing, predictedBearing, safeRate, leadHorizon, yawTrim, dt);
    }

    private void aimInternal(PinpointPose pose, int goalNumber, double currentBearing, double predictedBearing,
                             double goalRate, double leadHorizon, double yawTrim, double dt) {
        if (!calibrated()) {
            stop();
            return;
        }
        if (!engaged) engageAt(angle);
        if (controlMode != ControlMode.AIM) {
            jumpRamp.trigger(angle, RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS);
            range.reset();
            controlMode = ControlMode.AIM;
        }
        fieldTracking = pose != null && pose.headingUsable();
        if (!fieldTracking) {
            if (!Double.isFinite(localHold)) {
                localHold = Maths.clip(angle, minPhi, maxPhi);
                range.reset();
                jumpRamp.trigger(angle, RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS);
            }
            target = localHold;
            worldError = 0.0;
            commandPhi(localHold, 0.0, dt);
            return;
        }
        localHold = Double.NaN;
        double staleHeadingSec = pose.headingStaleSeconds(Maths.time());
        double currentHeading = staleHeadingSec > 0.0 ? pose.predictHeading(staleHeadingSec) : pose.heading;
        if (goalNumber == 0) {
            trackedGoal = 0;
            if (!Double.isFinite(worldBearing)) {
                worldBearing = Maths.wrap(currentHeading + estimatedBoreRelative() - yawTrim);
            }
        } else {
            if (trackedGoal != goalNumber) {
                trackedGoal = goalNumber;
                jumpRamp.trigger(angle, RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS);
            }
            worldBearing = Maths.wrap(currentBearing);
        }

        double targetAtNow = worldBearing;
        double targetAtLead = goalNumber == 0 ? worldBearing : Maths.wrap(predictedBearing);
        double predictedHeading = pose.predictHeading(leadHorizon);
        double predictedYawRate = pose.predictYawRate(leadHorizon);
        double relativeRate = (goalNumber == 0 ? 0.0 : goalRate) - predictedYawRate;
        double desiredBore = Maths.wrap(targetAtLead + yawTrim - predictedHeading);

        target = range.target(desiredBore, angle);
        if (range.unwrapped) {
            jumpRamp.trigger(angle, RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS);
        }
        commandPhi(target, range.reachable ? relativeRate : 0.0, dt);
        double actualBearing = Maths.wrap(currentHeading + estimatedBoreRelative());
        worldError = Maths.wrap(targetAtNow + yawTrim - actualBearing);
        if (range.rewinding && !jumpRamp.isActive() && settleRemainingSec <= 0.0) {
            range.finishRewind();
        }
    }

    /** Direct target move (used by 06 ShotFieldCalibration nudges, preview, and hold). */
    public void moveToPhi(double targetPhiRad, double dt) {
        if (!calibrated()) {
            stop();
            return;
        }
        if (!engaged) engageAt(angle);
        controlMode = ControlMode.DIRECT;
        fieldTracking = false;
        double clamped = Maths.clip(targetPhiRad, minPhi, maxPhi);
        target = clamped;
        commandPhi(clamped, 0.0, dt);
    }

    /** Smooth incremental manual slew (used by 06 right-stick steering without triggering jump ramp). */
    public void slewBy(double deltaPhiRad, double dt) {
        if (!calibrated() || !Double.isFinite(deltaPhiRad)) return;
        if (!engaged) engageAt(angle);
        controlMode = ControlMode.DIRECT;
        fieldTracking = false;
        double safeDt = Maths.clip(dt, 0.001, 0.25);
        double next = Maths.clip(angle + deltaPhiRad, minPhi, maxPhi);
        target = next;
        commandPhi(next, (next - angle) / safeDt, safeDt);
    }

    private void commandPhi(double rawTargetPhi, double rawRate, double dt) {
        double safeDt = Maths.clip(dt, 0.001, 0.25);
        freewheeling = false;
        jumpRamp.update(rawTargetPhi, rawRate, angle, safeDt);
        if (jumpRamp.justStarted()) {
            double jumpDist = Math.abs(rawTargetPhi - jumpRamp.startAngle());
            double physTime = jumpDist / Math.toRadians(Math.max(120.0, RobotConfig.TURRET_SETTLE_DEG_PER_SEC));
            pendingSettleAfterRamp = Math.max(RobotConfig.TURRET_SETTLE_SECONDS,
                    physTime - RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS + 0.04);
        }
        double prevAngle = angle;
        angle = Maths.clip(jumpRamp.rampedTarget(), minPhi, maxPhi);
        speed = (angle - prevAngle) / safeDt;

        double prevEstimated = estimatedPhi;
        double tau = Math.max(0.0, RobotConfig.TURRET_SERVO_LEAD_SECONDS);
        double servoStep = tau > 1e-4 ? (angle - estimatedPhi) * (safeDt / (tau + safeDt)) : (angle - estimatedPhi);
        double maxStep = Math.toRadians(Math.max(120.0, RobotConfig.TURRET_SETTLE_DEG_PER_SEC)) * safeDt;
        estimatedPhi = Maths.clip(estimatedPhi + Maths.clip(servoStep, -maxStep, maxStep), minPhi, maxPhi);
        estimatedSpeed = (estimatedPhi - prevEstimated) / safeDt;

        if (jumpRamp.isActive()) {
            settleRemainingSec = pendingSettleAfterRamp;
            stillSeconds = 0.0;
        } else {
            settleRemainingSec = Math.max(0.0, settleRemainingSec - safeDt);
            if (Math.abs(speed) <= RobotConfig.SHOT_TURRET_STILL_RATE
                    && Math.abs(estimatedSpeed) <= RobotConfig.SHOT_TURRET_STILL_RATE) {
                stillSeconds += safeDt;
            } else {
                stillSeconds = 0.0;
            }
        }
        drive.writeSynchronized(servoConfig.phiToLogicalU(angle));
    }

    public boolean aimReady() {
        return aimReady(RobotConfig.SHOT_AIM_TOLERANCE);
    }

    public boolean aimReady(double tolerance) {
        return ready() && fieldTracking && range.reachable && !range.rewinding
                && !jumpRamp.isActive() && settleRemainingSec <= 0.0
                && Math.abs(worldError) <= tolerance;
    }

    public boolean stableForShot() {
        return ready() && !jumpRamp.isActive() && settleRemainingSec <= 0.0
                && stillSeconds >= RobotConfig.SHOT_TURRET_STILL_SECONDS;
    }

    public void stop() {
        if (freewheeling || !calibrated()) {
            drive.disableAll();
            engaged = false;
        } else {
            drive.holdCurrent();
        }
        speed = estimatedSpeed = 0.0;
        worldBearing = Double.NaN;
        localHold = Double.NaN;
        fieldTracking = false;
        trackedGoal = 0;
        controlMode = ControlMode.IDLE;
        range.reset();
        jumpRamp.reset();
        stillSeconds = 0.0;
    }
}
