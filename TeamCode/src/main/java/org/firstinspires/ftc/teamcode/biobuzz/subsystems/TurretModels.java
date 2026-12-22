package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

/**
 * Positional ±180-degree (360-degree) turret kinematics models:
 * 1) {@link Range420}: hysteresis-preserving branch planner with rear-seam protection.
 * 2) {@link NonlinearJumpRamp}: legacy C1 raised-cosine jump ramp helper.
 * 3) {@link VelocityRampLimiter}: second-order speed cap (80%) + 0.30s startup/braking/reversal ramp.
 */
public final class TurretModels {
    private static final double MAX_RAMP_RATE = 25.0; // rad/s cap on analytical C1 derivative

    private TurretModels() {}

    /**
     * Branch selector for a forward-centered ±180-degree (360-degree) turret:
     * phi = 0 is straight forward (正前); phi = +pi and -pi are both straight backward (正后).
     * Holds the active side near the rear seam without chattering, and triggers a clean 360-degree
     * unwrap when crossing past the soft travel limit to the opposite side.
     */
    public static final class Range420 {
        private final double minPhi, maxPhi;
        private double previousTarget = Double.NaN;
        public boolean reachable, rewinding, unwrapped;

        public Range420(double minPhiRad, double maxPhiRad) {
            if (minPhiRad <= maxPhiRad) {
                this.minPhi = minPhiRad;
                this.maxPhi = maxPhiRad;
            } else {
                this.minPhi = maxPhiRad;
                this.maxPhi = minPhiRad;
            }
        }

        public void reset() {
            previousTarget = Double.NaN;
            reachable = false;
            rewinding = false;
            unwrapped = false;
        }

        public void finishRewind() {
            rewinding = false;
            unwrapped = false;
        }

        /** Maps chassis-relative boreBearingRad (0 = forward, CCW+) to optimal mechanical phi. */
        public double target(double boreBearingRad, double currentPhiRad) {
            double ref = Double.isFinite(previousTarget) ? previousTarget : currentPhiRad;
            double best = preview(boreBearingRad, ref);
            if (Double.isFinite(best)) {
                reachable = true;
            } else {
                reachable = false;
                best = nearestClamped(boreBearingRad, ref);
            }
            unwrapped = Double.isFinite(previousTarget) && Math.abs(best - previousTarget) > Math.PI;
            if (unwrapped) rewinding = true;
            previousTarget = best;
            return best;
        }

        /** Pure query without mutating hysteresis state; returns NaN if outside [minPhi, maxPhi]. */
        public double preview(double boreBearingRad, double refPhiRad) {
            double base = Maths.wrap(boreBearingRad);
            double best = Double.NaN;
            double bestDist = Double.POSITIVE_INFINITY;
            for (int k = -1; k <= 1; k++) {
                double candidate = base + k * Maths.TURN;
                if (candidate >= minPhi - 1e-9 && candidate <= maxPhi + 1e-9) {
                    double clipped = Maths.clip(candidate, minPhi, maxPhi);
                    double dist = Math.abs(clipped - refPhiRad);
                    if (dist < bestDist) {
                        bestDist = dist;
                        best = clipped;
                    }
                }
            }
            return best;
        }

        private double nearestClamped(double boreBearingRad, double refPhiRad) {
            double base = Maths.wrap(boreBearingRad);
            double best = Maths.clip(base, minPhi, maxPhi);
            double bestDist = Double.POSITIVE_INFINITY;
            for (int k = -1; k <= 1; k++) {
                double candidate = base + k * Maths.TURN;
                double clamped = Maths.clip(candidate, minPhi, maxPhi);
                double dist = Math.abs(candidate - refPhiRad);
                if (dist < bestDist) {
                    bestDist = dist;
                    best = clamped;
                }
            }
            return best;
        }

        /** Center straight forward (phi = 0) when centered at 0.50. */
        public double nearestForward(double currentPhiRad) {
            return Maths.clip(0.0, minPhi, maxPhi);
        }
    }

    /**
     * Mandatory 0.2s C1 raised-cosine ramp on nonlinear turret position changes
     * (step jumps, target switching, wrap-around rewind, or mode transitions),
     * while adding ZERO lag during smooth continuous tracking.
     */
    public static final class NonlinearJumpRamp {
        private static final double MIN_TRIGGER_RAD = Math.toRadians(0.5);
        private static final double MAX_EXPECTED_STEP_RAD = Math.toRadians(45.0);

        private boolean active;
        private boolean pendingTrigger;
        private boolean justStarted;
        private boolean initialized;
        private double rampStartAngle;
        private double pendingStartAngle;
        private double pendingDuration;
        private double prevRawTarget;
        private double elapsed;
        private double duration = 0.30;
        private double rampedTarget;
        private double rampedRate;

        public void reset() {
            active = false;
            pendingTrigger = false;
            justStarted = false;
            initialized = false;
            elapsed = 0.0;
        }

        public void trigger(double currentAngle, double durationSeconds) {
            pendingDuration = Math.max(0.05, durationSeconds);
            pendingStartAngle = active ? rampedTarget : currentAngle;
            pendingTrigger = true;
            if (!initialized) {
                rampedTarget = currentAngle;
                rampedRate = 0.0;
            }
        }

        public void update(double rawTarget, double rawRate, double currentAngle, double dt) {
            update(rawTarget, rawRate, currentAngle, dt,
                    RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS,
                    Math.toRadians(Math.max(1.0, RobotConfig.TURRET_NONLINEAR_JUMP_DEG)));
        }

        public void update(double rawTarget, double rawRate, double currentAngle, double dt,
                           double rampSeconds, double jumpThresholdRad) {
            double dur = Math.max(0.05, rampSeconds);
            double safeDt = Maths.clip(dt, 0.0005, 0.25);
            double safeRate = Double.isFinite(rawRate) ? rawRate : 0.0;
            double expectedDelta = Maths.clip(safeRate * safeDt, -MAX_EXPECTED_STEP_RAD, MAX_EXPECTED_STEP_RAD);
            justStarted = false;

            if (pendingTrigger) {
                pendingTrigger = false;
                if (Math.abs(rawTarget - pendingStartAngle) > MIN_TRIGGER_RAD) {
                    startRamp(pendingStartAngle, pendingDuration);
                } else {
                    active = false;
                }
                initialized = true;
            } else if (!initialized) {
                if (!active && Math.abs(rawTarget - currentAngle) > jumpThresholdRad) {
                    startRamp(currentAngle, dur);
                }
                initialized = true;
            } else if (Math.abs(rawTarget - (prevRawTarget + expectedDelta)) > jumpThresholdRad) {
                startRamp(active ? rampedTarget : currentAngle, dur);
            }
            prevRawTarget = rawTarget;

            if (active) {
                elapsed += safeDt;
                if (elapsed >= duration) {
                    active = false;
                    rampedTarget = rawTarget;
                    rampedRate = safeRate;
                } else {
                    double s = Maths.clip(elapsed / duration, 0.0, 1.0);
                    double alpha = 0.5 * (1.0 - Math.cos(Math.PI * s));
                    double dAlphaDt = (Math.PI / (2.0 * duration)) * Math.sin(Math.PI * s);
                    double delta = rawTarget - rampStartAngle;
                    rampedTarget = rampStartAngle + alpha * delta;
                    rampedRate = Maths.clip(dAlphaDt * delta + alpha * safeRate, -MAX_RAMP_RATE, MAX_RAMP_RATE);
                }
            } else {
                rampedTarget = rawTarget;
                rampedRate = safeRate;
            }
        }

        private void startRamp(double startAngle, double rampDuration) {
            rampStartAngle = startAngle;
            duration = rampDuration;
            elapsed = 0.0;
            active = true;
            justStarted = true;
        }

        public boolean isActive() { return active || pendingTrigger; }
        public boolean justStarted() { return justStarted; }
        public double startAngle() { return rampStartAngle; }
        public double durationSeconds() { return duration; }
        public double rampedTarget() { return rampedTarget; }
        public double rampedRate() { return rampedRate; }
        public double progress() { return active ? Maths.clip(elapsed / Math.max(0.05, duration), 0.0, 1.0) : 1.0; }
    }

    /**
     * Second-order kinematic limiter enforcing:
     * - speed cap at vMax (default 80% of TURRET_FULL_SPEED_DEG_PER_SEC)
     * - linear acceleration/braking/reversal ramp of 0 <-> vMax in rampSeconds (default 0.30 s)
     * - exact discrete trapezoidal braking envelope so stops and reversals never overshoot
     * - zero lag during smooth continuous tracking below vMax and aMax
     */
    public static final class VelocityRampLimiter {
        private boolean initialized;
        private boolean ramping;
        private double position;
        private double velocity;

        public void reset() {
            initialized = false;
            ramping = false;
            position = 0.0;
            velocity = 0.0;
        }

        public void reset(double currentPosition) {
            position = Double.isFinite(currentPosition) ? currentPosition : 0.0;
            velocity = 0.0;
            initialized = true;
            ramping = false;
        }

        public double position() { return position; }
        public double velocity() { return velocity; }
        public boolean isRamping() { return ramping; }
        public boolean isMoving() { return Math.abs(velocity) > 1e-4; }

        public double trackPosition(double targetPos, double targetVel, double dt,
                                    double minPos, double maxPos) {
            return trackPosition(targetPos, targetVel, dt, minPos, maxPos,
                    RobotConfig.turretMaxSpeedRadPerSec(),
                    RobotConfig.TURRET_SPEED_RAMP_SECONDS);
        }

        public double trackPosition(double targetPos, double targetVel, double dt,
                                    double minPos, double maxPos,
                                    double maxSpeed, double rampSeconds) {
            double lo = Math.min(minPos, maxPos);
            double hi = Math.max(minPos, maxPos);
            double vMax = Math.max(1e-4, maxSpeed);
            double aMax = vMax / Math.max(0.05, rampSeconds);
            double safeDt = Maths.clip(dt, 0.0005, 0.25);
            double xRef = Maths.clip(Double.isFinite(targetPos) ? targetPos : position, lo, hi);
            double vRef = Maths.clip(Double.isFinite(targetVel) ? targetVel : 0.0, -vMax, vMax);
            if (!initialized) {
                reset(xRef);
                return position;
            }

            double eRel = (xRef - position) - vRef * safeDt;
            double dir = eRel >= 0.0 ? 1.0 : -1.0;
            double vRelAlong = Math.max(0.0, (velocity - vRef) * dir);
            double uBrake = safeNextBrakingSpeed(Math.abs(eRel), vRelAlong, aMax, safeDt);
            double uSafe = Math.abs(eRel) <= 1e-9
                    ? 0.0
                    : dir * Math.min(Math.abs(eRel) / safeDt, uBrake);
            double vRawDes = vRef + uSafe;
            double vDes = Maths.clip(vRawDes, -vMax, vMax);

            // Soft-limit braking headroom at [lo, hi] (exact trapezoidal zero-overshoot envelope)
            vDes = Math.min(vDes, safeNextBrakingSpeed(Math.max(0.0, hi - position), Math.max(0.0, velocity), aMax, safeDt));
            vDes = Math.max(vDes, -safeNextBrakingSpeed(Math.max(0.0, position - lo), Math.max(0.0, -velocity), aMax, safeDt));

            double maxDv = aMax * safeDt;
            double dvReq = vDes - velocity;
            boolean accelLimited = Math.abs(dvReq) > maxDv + 1e-6;
            boolean speedLimited = Math.abs(vRawDes) > vMax + 1e-6;
            double nextVel = Maths.clip(velocity + Maths.clip(dvReq, -maxDv, maxDv), -vMax, vMax);
            double nextPos = position + 0.5 * (velocity + nextVel) * safeDt;

            if (Math.abs(vRef) < 1e-6
                    && Math.abs(xRef - position) <= 0.5 * maxDv * safeDt
                    && Math.abs(velocity) <= maxDv) {
                nextPos = xRef;
                nextVel = 0.0;
                accelLimited = false;
            }

            if (nextPos >= hi) {
                nextPos = hi;
                if (nextVel > 0.0) nextVel = 0.0;
            } else if (nextPos <= lo) {
                nextPos = lo;
                if (nextVel < 0.0) nextVel = 0.0;
            }

            position = nextPos;
            velocity = nextVel;
            ramping = accelLimited || speedLimited || Math.abs(xRef - position) > Math.toRadians(0.5);
            return position;
        }

        public double trackVelocity(double targetVel, double dt,
                                    double minPos, double maxPos) {
            return trackVelocity(targetVel, dt, minPos, maxPos,
                    RobotConfig.turretMaxSpeedRadPerSec(),
                    RobotConfig.TURRET_SPEED_RAMP_SECONDS);
        }

        public double trackVelocity(double targetVel, double dt,
                                    double minPos, double maxPos,
                                    double maxSpeed, double rampSeconds) {
            double lo = Math.min(minPos, maxPos);
            double hi = Math.max(minPos, maxPos);
            double vMax = Math.max(1e-4, maxSpeed);
            double aMax = vMax / Math.max(0.05, rampSeconds);
            double safeDt = Maths.clip(dt, 0.0005, 0.25);
            double vCmd = Maths.clip(Double.isFinite(targetVel) ? targetVel : 0.0, -vMax, vMax);
            if (!initialized) {
                reset(Maths.clip(position, lo, hi));
            }

            double vDes = vCmd;
            vDes = Math.min(vDes, safeNextBrakingSpeed(Math.max(0.0, hi - position), Math.max(0.0, velocity), aMax, safeDt));
            vDes = Math.max(vDes, -safeNextBrakingSpeed(Math.max(0.0, position - lo), Math.max(0.0, -velocity), aMax, safeDt));

            double maxDv = aMax * safeDt;
            double dvReq = vDes - velocity;
            boolean accelLimited = Math.abs(dvReq) > maxDv + 1e-6;
            double nextVel = Maths.clip(velocity + Maths.clip(dvReq, -maxDv, maxDv), -vMax, vMax);
            if (Math.abs(vCmd) < 1e-9 && Math.abs(nextVel) < 1e-6) {
                nextVel = 0.0;
            }
            double nextPos = position + 0.5 * (velocity + nextVel) * safeDt;

            if (nextPos >= hi) {
                nextPos = hi;
                if (nextVel > 0.0) nextVel = 0.0;
            } else if (nextPos <= lo) {
                nextPos = lo;
                if (nextVel < 0.0) nextVel = 0.0;
            }

            position = nextPos;
            velocity = nextVel;
            ramping = accelLimited || Math.abs(nextVel) > 1e-4;
            return position;
        }

        /**
         * Exact maximum next velocity u >= 0 such that taking one trapezoidal step
         * 0.5*(vCurrent + u)*dt and then decelerating at -aMax to 0 stays <= dist.
         */
        private static double safeNextBrakingSpeed(double dist, double vCurrent, double aMax, double dt) {
            if (dist <= 0.0) return 0.0;
            double stepV = aMax * dt;
            double rhs = 2.0 * aMax * dist - stepV * vCurrent;
            if (rhs <= 0.0) return 0.0;
            return Math.max(0.0, 0.5 * (-stepV + Math.sqrt(stepV * stepV + 4.0 * rhs)));
        }
    }
}
