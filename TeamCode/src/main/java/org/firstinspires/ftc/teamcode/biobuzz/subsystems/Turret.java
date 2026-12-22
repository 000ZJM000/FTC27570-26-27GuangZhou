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
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.VelocityRampLimiter;

/**
 * Pure direct-position 4x BYNX ULTRA servo turret controller (ST1..ST4).
 * Covers a forward-centered ±180-degree (360-degree) active travel with rear-seam hysteresis, 360-degree unwrap,
 * 80% max speed cap, and 0.30s acceleration/braking/reversal velocity ramping.
 */
public final class Turret {
    private enum ControlMode { IDLE, AIM, LOCK_FORWARD, DIRECT }

    private final TurretServoConfig servoConfig;
    private final TurretServoDrive drive;
    private final Range420 range;
    private final VelocityRampLimiter motionLimiter = new VelocityRampLimiter();
    private final double minPhi, maxPhi;

    private boolean engaged;
    private boolean freewheeling;
    private boolean fieldTracking;
    private boolean rewindBoost;
    private ControlMode controlMode = ControlMode.IDLE;
    private int trackedGoal;
    private double worldBearing = Double.NaN;
    private double localHold = Double.NaN;
    private double lockedForwardPhi = 0.0;
    private double settleRemainingSec;
    private double stillSeconds;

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
    public double nearestForwardPhi() { return range.nearestForward(angle); }
    public boolean motorResponding() { return drive.responding(); }
    public boolean ready() { return calibrated() && engaged && motorResponding(); }
    public boolean isFreewheeling() { return freewheeling; }
    public boolean isRamping() { return motionLimiter.isRamping(); }
    public boolean isMoving() { return motionLimiter.isMoving(); }
    public double rampedTarget() { return motionLimiter.position(); }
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
        angle = target = clamped;
        speed = 0.0;
        engaged = true;
        freewheeling = false;
        controlMode = ControlMode.IDLE;
        range.reset();
        motionLimiter.reset(angle);
        rewindBoost = false;
        stillSeconds = 0.0;
        settleRemainingSec = RobotConfig.TURRET_SETTLE_SECONDS;
        drive.enableAllAtLogicalU(servoConfig.phiToLogicalU(angle));
    }

    /** True freewheel via setPwmDisable() when free=true; re-engages synchronized hold when free=false. */
    public void teachingMode(boolean free) {
        freewheeling = free;
        controlMode = ControlMode.IDLE;
        range.reset();
        motionLimiter.reset(angle);
        rewindBoost = false;
        speed = 0.0;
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
            controlMode = ControlMode.LOCK_FORWARD;
        }
        fieldTracking = false;
        trackedGoal = 0;
        worldBearing = Double.NaN;
        localHold = Double.NaN;
        range.reset();
        target = lockedForwardPhi;
        worldError = Maths.wrap(lockedForwardPhi - angle);
        commandPhi(lockedForwardPhi, 0.0, dt);
    }

    public boolean atForwardZero() {
        return ready() && !motionLimiter.isRamping() && settleRemainingSec <= 0.0
                && Math.abs(boreRelative()) <= RobotConfig.SHOT_AIM_TOLERANCE;
    }

    /** Field-centric aiming with overlap hysteresis, 360-deg unwrap, 80% speed cap, and 0.30s velocity ramp. */
    public void aim(PinpointPose pose, int goalNumber, double bearing, double lineRate,
                    double yawTrim, double stick, double dt) {
        if (!calibrated()) {
            stop();
            return;
        }
        if (!engaged) engageAt(angle);
        if (controlMode != ControlMode.AIM) {
            range.reset();
            controlMode = ControlMode.AIM;
        }
        fieldTracking = pose != null && pose.headingUsable();
        if (!fieldTracking) {
            if (!Double.isFinite(localHold)) {
                localHold = Maths.clip(angle, minPhi, maxPhi);
                range.reset();
            }
            target = localHold;
            worldError = 0.0;
            commandPhi(localHold, 0.0, dt);
            return;
        }
        localHold = Double.NaN;
        double actualBearing = pose.heading + boreRelative();
        if (!Double.isFinite(worldBearing)) worldBearing = actualBearing - yawTrim;
        if (goalNumber != 0 && trackedGoal != goalNumber) {
            trackedGoal = goalNumber;
        }
        if (goalNumber != 0) worldBearing = Maths.wrap(bearing);

        double goalRate = goalNumber == 0 ? 0.0 : Maths.clip(lineRate, -5.0, 5.0);
        double relativeRate = goalRate - pose.yawRate;
        double leadRamp = Maths.clip((Math.abs(relativeRate) - 0.10) / 0.35, 0.0, 1.0);
        double lead = Maths.clip(relativeRate * RobotConfig.TURRET_SERVO_LEAD_SECONDS * leadRamp,
                -Math.toRadians(5.0), Math.toRadians(5.0));
        double desiredBore = Maths.wrap(worldBearing + yawTrim - pose.heading + lead);

        target = range.target(desiredBore, angle);
        worldError = Maths.wrap(worldBearing + yawTrim - actualBearing);
        commandPhi(target, range.reachable ? relativeRate : 0.0, dt);
        if (range.rewinding && !motionLimiter.isRamping() && settleRemainingSec <= 0.0) {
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

    /** Velocity-limited manual slew (used by 06 right-stick steering with 80% cap & 0.30s accel/reversal ramp). */
    public void slewBy(double deltaPhiRad, double dt) {
        if (!calibrated() || !Double.isFinite(deltaPhiRad)) return;
        if (!engaged) engageAt(angle);
        controlMode = ControlMode.DIRECT;
        fieldTracking = false;
        freewheeling = false;
        double safeDt = Maths.clip(dt, 0.001, 0.25);
        double desiredVel = deltaPhiRad / safeDt;
        rewindBoost = false;
        motionLimiter.trackVelocity(desiredVel, safeDt, minPhi, maxPhi);
        angle = motionLimiter.position();
        target = angle;
        speed = motionLimiter.velocity();
        stillSeconds = 0.0;
        settleRemainingSec = RobotConfig.TURRET_SETTLE_SECONDS;
        drive.writeSynchronized(servoConfig.phiToLogicalU(angle));
    }

    /** Smoothly brakes current turret velocity down to 0 along the 0.30s deceleration ramp. */
    public void brake(double dt) {
        if (!calibrated()) {
            stop();
            return;
        }
        if (!engaged) return;
        controlMode = ControlMode.DIRECT;
        fieldTracking = false;
        freewheeling = false;
        double safeDt = Maths.clip(dt, 0.001, 0.25);
        boolean wasMoving = motionLimiter.isMoving();
        rewindBoost = false;
        motionLimiter.trackVelocity(0.0, safeDt, minPhi, maxPhi);
        angle = motionLimiter.position();
        target = angle;
        speed = motionLimiter.velocity();
        if (wasMoving || motionLimiter.isMoving() || motionLimiter.isRamping()) {
            stillSeconds = 0.0;
            settleRemainingSec = Math.max(settleRemainingSec, RobotConfig.TURRET_SETTLE_SECONDS);
        } else {
            settleRemainingSec = Math.max(0.0, settleRemainingSec - safeDt);
            stillSeconds += safeDt;
        }
        drive.writeSynchronized(servoConfig.phiToLogicalU(angle));
    }

    private void commandPhi(double rawTargetPhi, double rawRate, double dt) {
        double safeDt = Maths.clip(dt, 0.001, 0.25);
        freewheeling = false;
        boolean wasRamping = motionLimiter.isRamping();
        if (range.rewinding || Math.abs(rawTargetPhi - angle) > Math.PI) {
            rewindBoost = true;
        }
        double maxSpeed = rewindBoost
                ? RobotConfig.turretRewindMaxSpeedRadPerSec()
                : RobotConfig.turretMaxSpeedRadPerSec();
        motionLimiter.trackPosition(rawTargetPhi, rawRate, safeDt, minPhi, maxPhi,
                maxSpeed, RobotConfig.TURRET_SPEED_RAMP_SECONDS);
        angle = motionLimiter.position();
        speed = motionLimiter.velocity();
        // The frame in which the ramp finishes still belongs to the commanded motion.
        if (wasRamping || motionLimiter.isRamping()) {
            settleRemainingSec = Math.max(settleRemainingSec, RobotConfig.TURRET_SETTLE_SECONDS);
            stillSeconds = 0.0;
        } else {
            settleRemainingSec = Math.max(0.0, settleRemainingSec - safeDt);
            if (settleRemainingSec <= 0.0) rewindBoost = false;
            if (Math.abs(speed) <= RobotConfig.SHOT_TURRET_STILL_RATE) stillSeconds += safeDt;
            else stillSeconds = 0.0;
        }
        drive.writeSynchronized(servoConfig.phiToLogicalU(angle));
    }

    public boolean aimReady() {
        return aimReady(RobotConfig.SHOT_AIM_TOLERANCE);
    }

    public boolean aimReady(double tolerance) {
        return ready() && fieldTracking && range.reachable && !range.rewinding
                && !motionLimiter.isRamping() && settleRemainingSec <= 0.0
                && Math.abs(worldError) <= tolerance;
    }

    public boolean stableForShot() {
        return ready() && !motionLimiter.isRamping() && settleRemainingSec <= 0.0
                && stillSeconds >= RobotConfig.SHOT_TURRET_STILL_SECONDS;
    }

    public void stop() {
        if (freewheeling || !calibrated()) {
            drive.disableAll();
            engaged = false;
        } else {
            drive.holdCurrent();
        }
        speed = 0.0;
        worldBearing = Double.NaN;
        localHold = Double.NaN;
        fieldTracking = false;
        trackedGoal = 0;
        controlMode = ControlMode.IDLE;
        range.reset();
        motionLimiter.reset(angle);
        rewindBoost = false;
        stillSeconds = 0.0;
    }
}
