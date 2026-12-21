package org.firstinspires.ftc.teamcode.biobuzz.localization;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.Register;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

/**
 * Field-frame wrapper around goBILDA Pinpoint with bulk read layout recovery,
 * exponential I2C read backoff, and jump rejection.
 */
public final class PinpointPose {
    private static final double HEADING_GRACE = 0.50;
    private static final double POSITION_GRACE = 0.25;
    private static final double SET_POSE_GRACE_SECONDS = 0.15;
    private static final double RESET_MIN_WAIT_SECONDS = 0.35;
    private static final double READ_RETRY_SECONDS = 0.05;
    private static final double MAX_READ_RETRY_SECONDS = 0.50;
    private static final double BULK_SCOPE_RETRY_SECONDS = 2.0;
    private static final double MAX_YAW_RATE = 18.0;
    private static final double HEADING_SLACK = Math.toRadians(4.5);
    private static final double MAX_POSITION_RATE = 5000.0;
    private static final double POSITION_SLACK_MM = 120.0;
    private static final double ACCEL_FILTER_TAU = 0.035;
    private static final double MAX_YAW_ACCEL = 30.0;
    private static final double MAX_LINEAR_ACCEL = 7000.0;
    private static final double MAX_HEADING_LEAD_RAD = Math.toRadians(35.0);
    private static final String POSITION_REANCHOR = "Pinpoint 位置需要重新对齐，回起点按 Y";

    private final GoBildaPinpointDriver device;
    private final BatteryVoltage battery;
    private boolean started, configured, anchored, positionAnchored, needsAnchor, positionNeedsAnchor, podsValid;
    private boolean waitingReset, calibratingSeen;
    private double resetStartedAt, setPoseGraceUntil = Double.NEGATIVE_INFINITY;
    private double sensorYaw, localX, localY;
    private double previousTime = Double.NEGATIVE_INFINITY, previousX, previousY;
    private double lastHeadingTime = Double.NEGATIVE_INFINITY, lastPinpointHeadingTime = Double.NEGATIVE_INFINITY;
    private double lastHeadingSampleTime;
    private double lastYawRate, observedYaw = Double.NaN, observedYawRate = Double.NaN;
    private boolean headingRejected, positionRejected;
    private double nextRead = Double.NEGATIVE_INFINITY, readRetryDelay = READ_RETRY_SECONDS;
    private double nextScopeRestore = Double.NEGATIVE_INFINITY;
    private int rawX, rawY;

    public boolean headingValid, positionValid;
    public double forward, left, heading, yawRate;
    public double forwardVelocity, leftVelocity;
    public double forwardAccel, leftAccel, yawAccel;
    public String status = "等待 Pinpoint";
    public String lastFault = "";
    public int faults;
    public int badReads, recoveredReads, badReadStreak;
    public int headingJumps, recoveredHeadingJumps;
    public double lastJumpAngle, lastJumpSeconds, lastJumpRate;
    public int positionJumps;
    public double lastPositionJumpMm, lastPositionJumpSeconds;
    public int firmwareVersion;

    public PinpointPose(HardwareMap map) {
        this(map, new BatteryVoltage(map));
    }

    public PinpointPose(HardwareMap map, BatteryVoltage battery) {
        device = map.tryGet(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        this.battery = battery;
    }

    /**
     * Attaches to an already-running Pinpoint (e.g. after Autonomous) and aligns driver configuration
     * and 10-register bulk scope WITHOUT resetting position or recalibrating the IMU.
     */
    public boolean attachExisting() {
        if (device == null) return false;
        started = headingValid = podsValid = positionValid = false;
        configured = false;
        waitingReset = calibratingSeen = false;
        anchored = positionAnchored = needsAnchor = positionNeedsAnchor = false;
        setPoseGraceUntil = Double.NEGATIVE_INFINITY;
        lastHeadingTime = lastPinpointHeadingTime = previousTime = Double.NEGATIVE_INFINITY;
        lastHeadingSampleTime = 0;
        lastYawRate = yawRate = yawAccel = 0;
        forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
        headingRejected = positionRejected = false;
        clearReadBackoff();
        try {
            configure();
            started = true;
            return true;
        } catch (RuntimeException failure) {
            started = true;
            status = "Pinpoint 恢复连接中";
            return false;
        }
    }

    /** Configures Pinpoint and triggers async resetPosAndIMU() for Autonomous / Calibration start. */
    public boolean startImu() {
        if (device == null) return false;
        started = headingValid = podsValid = positionValid = false;
        configured = false;
        try {
            configure();
            device.resetPosAndIMU();
            started = true;
            waitingReset = true;
            calibratingSeen = false;
            resetStartedAt = Maths.time();
            anchored = positionAnchored = needsAnchor = positionNeedsAnchor = false;
            setPoseGraceUntil = Double.NEGATIVE_INFINITY;
            lastHeadingTime = lastPinpointHeadingTime = previousTime = Double.NEGATIVE_INFINITY;
            lastHeadingSampleTime = 0;
            lastYawRate = yawRate = yawAccel = 0;
            forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
            headingRejected = positionRejected = false;
            clearReadBackoff();
            status = "等待 Pinpoint IMU 校零";
            return true;
        } catch (RuntimeException failure) {
            status = "Pinpoint 初始化失败";
            return false;
        }
    }

    private void configure() {
        firmwareVersion = RobotConfig.configurePinpoint(device);
        if (firmwareVersion >= 3) restoreBulkScope();
        configured = true;
    }

    private void restoreBulkScope() {
        device.setBulkReadScope(
                Register.DEVICE_STATUS, Register.LOOP_TIME,
                Register.X_ENCODER_VALUE, Register.Y_ENCODER_VALUE,
                Register.X_POSITION, Register.Y_POSITION, Register.H_ORIENTATION,
                Register.X_VELOCITY, Register.Y_VELOCITY, Register.H_VELOCITY);
    }

    public void update() {
        headingValid = podsValid = positionValid = false;
        observedYaw = observedYawRate = Double.NaN;
        double readStart = Maths.time();
        if (!isAnchored() || readStart - lastHeadingTime > POSITION_GRACE) {
            yawRate = yawAccel = 0;
        }
        if (!hasPositionAnchor() || readStart - previousTime > POSITION_GRACE) {
            forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
        }
        battery.update(readStart);
        if (device == null) {
            yawRate = yawAccel = 0;
            forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
            status = "找不到 " + RobotConfig.PINPOINT;
            return;
        }
        if (!started) {
            yawRate = yawAccel = 0;
            forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
            return;
        }
        if (readStart < nextRead) {
            yawAccel *= 0.7;
            forwardAccel *= 0.7;
            leftAccel *= 0.7;
            return;
        }

        try {
            if (!configured) {
                configure();
            }
            // A Pinpoint restart resets custom bulk layout. Always allow restoration in both Auto and TeleOp.
            if (firmwareVersion >= 3 && badReadStreak >= 4 && readStart >= nextScopeRestore) {
                nextScopeRestore = readStart + BULK_SCOPE_RETRY_SECONDS;
                restoreBulkScope();
                return;
            }
            device.update();
            DeviceStatus state = device.getDeviceStatus();
            double now = Maths.time();
            if (state == DeviceStatus.FAULT_BAD_READ) {
                failRead(state.name(), now);
                return;
            }
            boolean recoveredFromBadRead = badReadStreak > 0;
            if (recoveredFromBadRead) recoveredReads++;
            clearReadBackoff();

            if (state == DeviceStatus.CALIBRATING || state == DeviceStatus.NOT_READY) {
                yawRate = yawAccel = 0;
                forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
                if (waitingReset) {
                    calibratingSeen = true;
                    status = "Pinpoint IMU 校零中";
                    return;
                }
                if (anchored) needsAnchor = true;
            }
            if (waitingReset) {
                if (!calibratingSeen && now - resetStartedAt < RESET_MIN_WAIT_SECONDS) {
                    status = "等待 Pinpoint 进入校零";
                    return;
                }
                waitingReset = false;
                lastHeadingTime = lastPinpointHeadingTime = previousTime = Double.NEGATIVE_INFINITY;
            }
            if (state == DeviceStatus.FAULT_IMU_RUNAWAY && anchored) {
                needsAnchor = true;
                yawRate = yawAccel = 0;
            }
            boolean ready = state == DeviceStatus.READY;
            if (!ready && state != DeviceStatus.FAULT_X_POD_NOT_DETECTED
                    && state != DeviceStatus.FAULT_Y_POD_NOT_DETECTED
                    && state != DeviceStatus.FAULT_NO_PODS_DETECTED) {
                yawRate = yawAccel = 0;
                forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
                status = state.name();
                if (anchored || state == DeviceStatus.FAULT_IMU_RUNAWAY) reportFault(status);
                return;
            }
            if (ready) {
                rawX = device.getEncoderX();
                rawY = device.getEncoderY();
            }
            double sampleTime = readStart + 0.5 * (now - readStart);
            updateHeading(sampleTime, now, recoveredFromBadRead);
            if (!headingValid) {
                yawRate = yawAccel = 0;
                forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
                return;
            }
            if (needsAnchor) {
                status = "Pinpoint 需要重新对齐，回起点按 Y";
            } else {
                status = state.name();
            }
            if (ready) updatePosition(sampleTime, now, recoveredFromBadRead);
            else {
                forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
                reportFault(state.name());
            }
        } catch (RuntimeException unavailable) {
            headingValid = podsValid = positionValid = false;
            double now = Maths.time();
            String reason = "Pinpoint 读取失败 " + unavailable.getClass().getSimpleName();
            failRead(reason, now);
        }
    }

    private void failRead(String reason, double now) {
        if (badReadStreak == 0) {
            RobotLog.ww("BioBuzzPinpoint", "%s V_bat=%.2f V measured=%b", reason, battery.volts(), battery.measured());
        }
        badReads++;
        badReadStreak++;
        yawAccel *= 0.5;
        forwardAccel *= 0.5;
        leftAccel *= 0.5;
        nextRead = now + readRetryDelay;
        readRetryDelay = Math.min(MAX_READ_RETRY_SECONDS, 2 * readRetryDelay);
        reportFault(reason);
    }

    private void clearReadBackoff() {
        badReadStreak = 0;
        nextRead = nextScopeRestore = Double.NEGATIVE_INFINITY;
        readRetryDelay = READ_RETRY_SECONDS;
    }

    private void updateHeading(double sampleTime, double now, boolean skipConsistencyCheck) {
        double nextYaw = device.getHeading(UnnormalizedAngleUnit.RADIANS);
        double rate = device.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        observedYaw = Maths.wrap(nextYaw);
        observedYawRate = rate;
        double elapsed = sampleTime - lastHeadingSampleTime;
        double delta = Maths.wrap(nextYaw - sensorYaw);
        boolean ratesValid = Maths.finite(nextYaw, rate) && Math.abs(rate) <= MAX_YAW_RATE;
        double expected = 0.5 * (lastYawRate + rate) * elapsed;
        double slack = HEADING_SLACK + 0.35 * Math.abs(rate - lastYawRate) * elapsed + 0.15 * Math.abs(expected);
        boolean inGrace = now < setPoseGraceUntil;
        boolean inconsistent = !inGrace && !skipConsistencyCheck && !needsAnchor
                && Double.isFinite(lastPinpointHeadingTime)
                && elapsed > 0 && elapsed < 0.20 && Math.abs(delta - expected) > slack;
        if (!ratesValid || inconsistent) {
            headingJumps++;
            lastJumpAngle = delta;
            lastJumpSeconds = elapsed;
            lastJumpRate = rate;
            yawAccel = 0;
            if (!headingRejected) {
                RobotLog.ww("BioBuzzPinpoint",
                        "Heading rejected: raw=%+.2f last=%+.2f delta=%+.2f gyro=%+.2f dt=%.0f ms V_bat=%.2f V measured=%b",
                        Math.toDegrees(observedYaw), Math.toDegrees(Maths.wrap(sensorYaw)), Math.toDegrees(delta),
                        Math.toDegrees(rate), 1000 * elapsed, battery.volts(), battery.measured());
            }
            headingRejected = true;
            if (now - lastPinpointHeadingTime >= HEADING_GRACE && !anchored) {
                lastPinpointHeadingTime = Double.NEGATIVE_INFINITY;
                lastHeadingTime = Double.NEGATIVE_INFINITY;
            }
            reportFault("Pinpoint 航向跳变");
            return;
        }
        if (!inGrace && !skipConsistencyCheck && !headingRejected && !needsAnchor
                && Double.isFinite(lastPinpointHeadingTime) && elapsed >= 0.002 && elapsed <= 0.12) {
            double rawYawAccel = Maths.clip((rate - lastYawRate) / elapsed, -MAX_YAW_ACCEL, MAX_YAW_ACCEL);
            yawAccel += (elapsed / (ACCEL_FILTER_TAU + elapsed)) * (rawYawAccel - yawAccel);
        } else {
            yawAccel = 0;
        }
        if (headingRejected) recoveredHeadingJumps++;
        headingRejected = false;
        sensorYaw = nextYaw;
        lastHeadingSampleTime = sampleTime;
        lastPinpointHeadingTime = now;
        lastHeadingTime = now;
        lastYawRate = rate;
        headingValid = true;
        if (!needsAnchor) {
            heading = observedYaw;
            yawRate = rate;
        } else {
            yawRate = yawAccel = 0;
        }
    }

    private void updatePosition(double sampleTime, double now, boolean skipAccelUpdate) {
        localX = device.getPosX(DistanceUnit.MM);
        localY = device.getPosY(DistanceUnit.MM);
        double vx = device.getVelX(DistanceUnit.MM);
        double vy = device.getVelY(DistanceUnit.MM);
        podsValid = Maths.finite(localX, localY);
        if (!hasPositionAnchor()) {
            forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
            if (positionNeedsAnchor && !needsAnchor) status = POSITION_REANCHOR;
            else if (!podsValid) reportFault("Pinpoint 位置非有限值");
            return;
        }
        double elapsed = sampleTime - previousTime;
        boolean inGrace = now < setPoseGraceUntil || !Double.isFinite(previousTime);
        double window = Math.min(Math.max(0, elapsed), 0.25);
        double distance = Math.hypot(localX - previousX, localY - previousY);
        boolean jumped = !inGrace && podsValid && elapsed > 0 && elapsed < 0.20
                && distance > MAX_POSITION_RATE * window + POSITION_SLACK_MM;
        if (!podsValid || jumped) {
            forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
            if (jumped) {
                positionJumps++;
                lastPositionJumpMm = distance;
                lastPositionJumpSeconds = elapsed;
                if (!positionRejected) {
                    RobotLog.ww("BioBuzzPinpoint", "Position rejected: delta=%.0f mm dt=%.0f ms V_bat=%.2f V measured=%b",
                            distance, 1000 * elapsed, battery.volts(), battery.measured());
                }
            }
            positionRejected = true;
            status = jumped ? "Pinpoint 位置跳变" : "Pinpoint 位置非有限值";
            if (!podsValid) reportFault(status);
            return;
        }
        forward = localX;
        left = localY;
        if (Maths.finite(vx, vy)) {
            if (!inGrace && !skipAccelUpdate && !positionRejected && elapsed >= 0.002 && elapsed <= 0.12) {
                double alpha = elapsed / (ACCEL_FILTER_TAU + elapsed);
                double rawAx = Maths.clip((vx - forwardVelocity) / elapsed, -MAX_LINEAR_ACCEL, MAX_LINEAR_ACCEL);
                double rawAy = Maths.clip((vy - leftVelocity) / elapsed, -MAX_LINEAR_ACCEL, MAX_LINEAR_ACCEL);
                forwardAccel += alpha * (rawAx - forwardAccel);
                leftAccel += alpha * (rawAy - leftAccel);
            } else {
                forwardAccel = leftAccel = 0;
            }
            forwardVelocity = vx;
            leftVelocity = vy;
        } else {
            forwardVelocity = leftVelocity = forwardAccel = leftAccel = 0;
        }
        positionRejected = false;
        copySample(sampleTime);
        positionValid = true;
    }

    /** Writes absolute field coordinates directly into Pinpoint hardware registers. */
    public boolean anchor(double forwardMm, double rightMm, double fieldHeading) {
        if (device == null || !started || waitingReset) return false;
        double now = Maths.time();
        try {
            if (!configured || needsAnchor) {
                configure();
            }
            double wrapped = Maths.wrap(fieldHeading);
            device.setPosition(new Pose2D(DistanceUnit.MM, forwardMm, -rightMm, AngleUnit.RADIANS, wrapped));
            forward = localX = forwardMm;
            left = localY = -rightMm;
            heading = sensorYaw = wrapped;
            forwardVelocity = leftVelocity = forwardAccel = leftAccel = yawRate = lastYawRate = yawAccel = 0;
            lastHeadingTime = lastPinpointHeadingTime = previousTime = now;
            lastHeadingSampleTime = now;
            setPoseGraceUntil = now + SET_POSE_GRACE_SECONDS;
            anchored = true;
            needsAnchor = positionNeedsAnchor = false;
            headingRejected = positionRejected = false;
            headingValid = podsValid = positionAnchored = positionValid = true;
            status = DeviceStatus.READY.name();
            return true;
        } catch (RuntimeException failure) {
            reportFault("Pinpoint 设置坐标失败");
            return false;
        }
    }

    /** Adopts Pinpoint's live hardware field coordinates without touching any position register. */
    public boolean acceptCurrentHardwarePose() {
        if (!canAnchorPosition() || waitingReset) return false;
        double now = Maths.time();
        forward = localX;
        left = localY;
        heading = Maths.wrap(sensorYaw);
        forwardAccel = leftAccel = yawAccel = 0;
        anchored = positionAnchored = true;
        needsAnchor = positionNeedsAnchor = false;
        headingRejected = positionRejected = false;
        lastHeadingTime = lastPinpointHeadingTime = now;
        positionValid = true;
        copySample(lastHeadingSampleTime);
        status = DeviceStatus.READY.name();
        return true;
    }

    /** True if live Pinpoint registers appear freshly reset around (0, 0, 0). */
    public boolean looksHardwareReset() {
        return canAnchorPosition()
                && Math.hypot(localX, localY) < 15.0
                && Math.abs(Maths.wrap(sensorYaw)) < Math.toRadians(1.0);
    }

    public boolean anchorManualCorner() {
        return canAnchorPosition()
                && anchor(RobotConfig.CENTER_FROM_REAR_EDGE_MM, RobotConfig.CENTER_FROM_LEFT_EDGE_MM, 0);
    }

    public boolean isReadyForAnchor() { return started && !waitingReset && canAnchorPosition(); }
    public boolean isAnchored() { return anchored && !needsAnchor; }
    public boolean canAnchorPosition() { return headingValid && podsValid; }
    public boolean hasPositionAnchor() { return positionAnchored && !requiresReanchor(); }
    public boolean requiresReanchor() { return needsAnchor || positionNeedsAnchor; }
    public int encoderX() { return rawX; }
    public int encoderY() { return rawY; }
    public double sensorYaw() { return Maths.wrap(sensorYaw); }
    public double observedYaw() { return observedYaw; }
    public double observedYawRate() { return observedYawRate; }
    public boolean headingUsable() {
        return isAnchored() && Maths.time() - lastHeadingTime <= HEADING_GRACE;
    }
    public boolean recentlyLocated(double maxAge) {
        return hasPositionAnchor() && Maths.time() - previousTime <= maxAge;
    }
    public boolean velocityUsable() {
        return positionValid || (badReadStreak > 0 && recentlyLocated(POSITION_GRACE));
    }

    /** Extra age since last heading read during brief I2C backoff frames (0 on normal live reads). */
    public double headingStaleSeconds(double now) {
        if (headingValid || badReadStreak == 0 || !headingUsable() || !Double.isFinite(lastHeadingTime)) return 0.0;
        return Maths.clip(now - lastHeadingTime, 0.0, POSITION_GRACE);
    }

    /** Extra age since last position read during brief I2C backoff frames (0 on normal live reads). */
    public double positionStaleSeconds(double now) {
        if (positionValid || !velocityUsable() || !Double.isFinite(previousTime)) return 0.0;
        return Maths.clip(now - previousTime, 0.0, POSITION_GRACE);
    }

    /** Angular rate with conservative 0.5-scaled acceleration correction over horizonSec. */
    public double predictYawRate(double horizonSec) {
        if (Math.abs(yawRate) <= Math.toRadians(2.0)) return 0.0;
        double h = Math.max(0.0, horizonSec);
        double kAcc = Maths.clip(RobotConfig.TURRET_ACCEL_CORRECTION, 0.0, 1.0);
        double rate = yawRate + kAcc * yawAccel * h;
        return yawRate * rate <= 0.0 ? 0.0 : Maths.clip(rate, -MAX_YAW_RATE, MAX_YAW_RATE);
    }

    /** Extrapolated chassis heading over horizonSec: heading + (yawRate + kAcc * yawAccel * h) * h. */
    public double predictHeading(double horizonSec) {
        double h = Math.max(0.0, horizonSec);
        double omega = predictYawRate(h);
        return Maths.wrap(heading + Maths.clip(omega * h, -MAX_HEADING_LEAD_RAD, MAX_HEADING_LEAD_RAD));
    }

    private void reportFault(String reason) {
        status = lastFault = reason;
        faults++;
    }

    private void copySample(double now) {
        previousX = localX;
        previousY = localY;
        previousTime = now;
    }
}
