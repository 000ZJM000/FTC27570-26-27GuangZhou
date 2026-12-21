package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

/**
 * Positional 420-degree turret kinematics models:
 * 1) {@link Range420}: hysteresis-preserving branch planner across the ~60 deg forward overlap.
 * 2) {@link NonlinearJumpRamp}: mandatory 0.2s C1 raised-cosine ramp on nonlinear position jumps
 *    with ZERO lag during smooth continuous tracking.
 */
public final class TurretModels {
    private static final double MAX_RAMP_RATE = 25.0; // rad/s cap on analytical C1 derivative

    private TurretModels() {}

    /**
     * Branch selector for a 420-degree rear-centered turret:
     * phi = 0 is straight rear (正后); phi = +pi and -pi are both straight forward (正前).
     * Keeps the active branch inside the ~60 deg forward overlap without unnecessary flipping,
     * and triggers a clean 360-degree unwrap only at soft travel limits.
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
            double base = Maths.wrap(boreBearingRad - Math.PI);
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
            double base = Maths.wrap(boreBearingRad - Math.PI);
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

        /** Closer of the two straight-forward branches (boreBearing = 0, i.e., phi = +pi or -pi). */
        public double nearestForward(double currentPhiRad) {
            double best = preview(0.0, currentPhiRad);
            return Double.isFinite(best) ? best : nearestClamped(0.0, currentPhiRad);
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
        private double duration = 0.20;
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
}
