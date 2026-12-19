package org.firstinspires.ftc.teamcode.biobuzz.calibration;

import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

import java.util.Arrays;
import java.util.List;

/**
 * Pure-Java on-Control-Hub physical model SysId & discrete digital-twin PID optimizer for the flywheel.
 * Replaces multi-round trial-and-error Bayesian tuning with:
 *   1) Open-loop FLOAT coast drag (c0, c1) + step inertia (kA) & transport delay (L) identification
 *      using the already-calibrated 12V quadratic feedforward curve (kS, kV, kQ).
 *   2) Fast multi-scenario + multi-corner robustness PID optimization mirroring Flywheel.requestRpm.
 */
public final class FlywheelSysIdOptimizer {
    public static final double[] PID_MIN = {0.40, 0.10, 0.000};
    public static final double[] PID_MAX = {5.50, 5.00, 0.120};
    private static final double NOMINAL_VOLTS = 12.0;
    private static final double DT = 0.010;
    private static final double FLYWHEEL_IIR_VEL_TAU = 0.012;
    private static final double FLYWHEEL_IIR_ACCEL_TAU = 0.045;
    private static final double INTEGRAL_HARD_LIMIT = 0.25;
    private static final double INTEGRAL_CONFIG_LIMIT = 0.08;
    private static final double INTEGRAL_ZONE_RPM = 140.0;
    private static final double OVERSPEED_COAST_RPM = 85.0;

    private FlywheelSysIdOptimizer() {}

    public static final class Sample {
        public final double t;
        public final double volts;
        public final double speed; // ticks per second

        public Sample(double t, double volts, double speed) {
            this.t = t;
            this.volts = volts;
            this.speed = speed;
        }
    }

    public static final class PlantModel {
        public final double refSpeed;
        public final double kS, kV, kQ;
        public final double kA;
        public final double coastC0, coastC1;
        public final double delaySec;
        public final double fitR2;
        public final double fitRmseRpm;

        public PlantModel(double refSpeed, double kS, double kV, double kQ,
                          double kA, double coastC0, double coastC1, double delaySec,
                          double fitR2, double fitRmseRpm) {
            this.refSpeed = refSpeed;
            this.kS = kS;
            this.kV = kV;
            this.kQ = kQ;
            this.kA = kA;
            this.coastC0 = coastC0;
            this.coastC1 = coastC1;
            this.delaySec = delaySec;
            this.fitR2 = fitR2;
            this.fitRmseRpm = fitRmseRpm;
        }

        public double vFf(double r) {
            double safeR = Math.max(0.0, r);
            return kS + safeR * (kV + safeR * kQ);
        }
    }

    public static final class OptResult {
        public final double[] gains;
        public final double cost;
        public final double simSettleSec;
        public final double simOvershootPct;
        public final double simSteadyRpm;

        public OptResult(double[] gains, double cost,
                         double simSettleSec, double simOvershootPct, double simSteadyRpm) {
            this.gains = gains;
            this.cost = cost;
            this.simSettleSec = simSettleSec;
            this.simOvershootPct = simOvershootPct;
            this.simSteadyRpm = simSteadyRpm;
        }
    }

    public static PlantModel identify(double[] voltageModel, double ticksPerRev,
                                      List<Sample> step1, List<Sample> coast, List<Sample> step2) {
        double ref = voltageModel[0];
        double kS = voltageModel[1], kV = voltageModel[2], kQ = voltageModel[3];
        double[] coastDrag = fitCoastDrag(coast, ref);
        double c0 = coastDrag[0], c1 = coastDrag[1];

        double bestDelay = 0.020;
        double bestKa = 2.5;
        double bestLoss = Double.POSITIVE_INFINITY;

        // Coarse grid over delay L in [0, 0.060] s and log-spaced kA in [0.25, 18.0]
        double logMin = Math.log(0.25);
        double logMax = Math.log(18.0);
        for (int li = 0; li <= 12; li++) {
            double delay = li * 0.005;
            for (int ki = 0; ki < 30; ki++) {
                double kA = Math.exp(logMin + (logMax - logMin) * (ki / 29.0));
                double loss = excitationSse(ref, kS, kV, kQ, kA, c0, c1, delay, step1, step2);
                if (loss < bestLoss) {
                    bestLoss = loss;
                    bestKa = kA;
                    bestDelay = delay;
                }
            }
        }

        // Coordinate + golden-section refinement around best (kA, delay)
        for (int round = 0; round < 3; round++) {
            double delaySpan = round == 0 ? 0.008 : 0.003;
            double dLo = Math.max(0.0, bestDelay - delaySpan);
            double dHi = Math.min(0.070, bestDelay + delaySpan);
            for (int i = 0; i <= 8; i++) {
                double d = dLo + (dHi - dLo) * (i / 8.0);
                double loss = excitationSse(ref, kS, kV, kQ, bestKa, c0, c1, d, step1, step2);
                if (loss < bestLoss) {
                    bestLoss = loss;
                    bestDelay = d;
                }
            }
            double finalDelay = bestDelay;
            bestKa = goldenSearch(bestKa * 0.65, Math.min(25.0, bestKa * 1.45), 18,
                    ka -> excitationSse(ref, kS, kV, kQ, ka, c0, c1, finalDelay, step1, step2));
            bestLoss = excitationSse(ref, kS, kV, kQ, bestKa, c0, c1, bestDelay, step1, step2);
        }

        double[] stats = excitationStats(ref, kS, kV, kQ, bestKa, c0, c1, bestDelay, step1, step2, ticksPerRev);
        return new PlantModel(ref, kS, kV, kQ, bestKa, c0, c1, bestDelay, stats[0], stats[1]);
    }

    private static double[] fitCoastDrag(List<Sample> coast, double ref) {
        if (coast == null || coast.size() < 6) {
            return new double[]{0.02, 0.35};
        }
        Maths.LeastSquares ls = new Maths.LeastSquares(new double[]{1e-3, 1e-4}, new double[]{0.02, 0.35});
        int pairs = 0;
        for (int i = 0; i < coast.size(); i++) {
            Sample a = coast.get(i);
            for (int j = i + 1; j < coast.size(); j++) {
                Sample b = coast.get(j);
                double dt = b.t - a.t;
                if (dt < 0.045) continue;
                double ra = a.speed / ref, rb = b.speed / ref;
                if (ra > 0.12 && rb > 0.06 && ra >= rb) {
                    double decel = (ra - rb) / dt;
                    double rMid = 0.5 * (ra + rb);
                    ls.add(new double[]{1.0, rMid}, decel, 1.0);
                    pairs++;
                }
                break;
            }
        }
        if (pairs < 3) return new double[]{0.02, 0.35};
        double[] sol = ls.solve();
        if (sol == null || !Maths.finite(sol)) return new double[]{0.02, 0.35};
        return new double[]{Maths.clip(sol[0], 0.0, 0.50), Maths.clip(sol[1], 0.02, 3.0)};
    }

    private static double excitationSse(double ref, double kS, double kV, double kQ,
                                        double kA, double c0, double c1, double delay,
                                        List<Sample> step1, List<Sample> step2) {
        double sse = 0.0;
        sse += simulateSegmentSse(ref, kS, kV, kQ, kA, c0, c1, delay, step1);
        sse += simulateSegmentSse(ref, kS, kV, kQ, kA, c0, c1, delay, step2);
        return sse;
    }

    private static double simulateSegmentSse(double ref, double kS, double kV, double kQ,
                                             double kA, double c0, double c1, double delay,
                                             List<Sample> seg) {
        if (seg == null || seg.size() < 3) return 0.0;
        double rTrue = seg.get(0).speed / ref;
        double rMeas = rTrue;
        double sse = 0.0;
        for (int i = 1; i < seg.size(); i++) {
            Sample prev = seg.get(i - 1);
            Sample curr = seg.get(i);
            double dt = Maths.clip(curr.t - prev.t, 0.001, 0.10);
            int sub = Math.max(1, (int) Math.ceil(dt / 0.005));
            double h = dt / sub;
            for (int s = 0; s < sub; s++) {
                double tMid = prev.t + (s + 0.5) * h;
                double vDel = voltsAt(seg, tMid - delay);
                double vFf = kS + rTrue * (kV + rTrue * kQ);
                double dr;
                if (vDel > vFf) {
                    dr = (vDel - vFf) / Math.max(0.05, kA);
                } else {
                    double frac = Maths.clip((vFf - vDel) / Math.max(0.5, vFf), 0.0, 1.0);
                    dr = -(c0 + c1 * rTrue) * frac;
                }
                rTrue = Math.max(0.0, rTrue + dr * h);
            }
            rMeas += dt / (FLYWHEEL_IIR_VEL_TAU + dt) * (rTrue - rMeas);
            double err = rMeas - curr.speed / ref;
            sse += err * err;
        }
        return sse;
    }

    private static double[] excitationStats(double ref, double kS, double kV, double kQ,
                                            double kA, double c0, double c1, double delay,
                                            List<Sample> step1, List<Sample> step2, double ticksPerRev) {
        int count = 0;
        double sumY = 0.0, sumY2 = 0.0;
        for (List<Sample> seg : Arrays.asList(step1, step2)) {
            if (seg == null || seg.size() < 3) continue;
            for (int i = 1; i < seg.size(); i++) {
                double y = seg.get(i).speed / ref;
                sumY += y;
                sumY2 += y * y;
                count++;
            }
        }
        if (count < 4) return new double[]{0.0, Double.POSITIVE_INFINITY};
        double sse = excitationSse(ref, kS, kV, kQ, kA, c0, c1, delay, step1, step2);
        double sst = Math.max(1e-9, sumY2 - (sumY * sumY) / count);
        double r2 = 1.0 - sse / sst;
        double rmseRate = Math.sqrt(sse / count);
        double rmseRpm = ticksPerRev > 0 ? rmseRate * ref * 60.0 / ticksPerRev : rmseRate * ref;
        return new double[]{r2, rmseRpm};
    }

    private static double voltsAt(List<Sample> seg, double queryT) {
        if (queryT <= seg.get(0).t) return seg.get(0).volts;
        int n = seg.size();
        if (queryT >= seg.get(n - 1).t) return seg.get(n - 1).volts;
        int lo = 0, hi = n - 1;
        while (hi - lo > 1) {
            int mid = (lo + hi) >>> 1;
            if (seg.get(mid).t <= queryT) lo = mid;
            else hi = mid;
        }
        Sample a = seg.get(lo), b = seg.get(hi);
        double span = b.t - a.t;
        if (span <= 1e-6) return a.volts;
        double f = (queryT - a.t) / span;
        return a.volts + f * (b.volts - a.volts);
    }

    private interface ScalarFn {
        double eval(double x);
    }

    private static double goldenSearch(double a, double b, int iters, ScalarFn fn) {
        final double invPhi = (Math.sqrt(5.0) - 1.0) * 0.5;
        double lo = Math.min(a, b), hi = Math.max(a, b);
        double c = hi - invPhi * (hi - lo);
        double d = lo + invPhi * (hi - lo);
        double fc = fn.eval(c), fd = fn.eval(d);
        for (int i = 0; i < iters; i++) {
            if (fc < fd) {
                hi = d;
                d = c;
                fd = fc;
                c = hi - invPhi * (hi - lo);
                fc = fn.eval(c);
            } else {
                lo = c;
                c = d;
                fc = fd;
                d = lo + invPhi * (hi - lo);
                fd = fn.eval(d);
            }
        }
        return 0.5 * (lo + hi);
    }

    /** Solves deterministic optimal (kP, kI, kD) over multi-scenario + robustness corners. */
    public static OptResult optimizePid(PlantModel plant, double ticksPerRev) {
        final double[] pGrid = {0.7, 1.3, 2.0, 2.8, 3.8, 4.8};
        final double[] iGrid = {0.3, 0.9, 1.7, 2.7, 3.8};
        final double[] dGrid = {0.0, 0.008, 0.020, 0.040, 0.070};

        double[][] topGains = new double[3][3];
        double[] topCosts = {Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY};

        for (double p : pGrid) {
            for (double iv : iGrid) {
                for (double d : dGrid) {
                    double[] g = {p, iv, d};
                    double cost = robustCost(plant, ticksPerRev, g, null);
                    if (cost < topCosts[2]) {
                        topCosts[2] = cost;
                        topGains[2] = g;
                        for (int k = 1; k >= 0; k--) {
                            if (topCosts[k + 1] < topCosts[k]) {
                                double tc = topCosts[k];
                                double[] tg = topGains[k];
                                topCosts[k] = topCosts[k + 1];
                                topGains[k] = topGains[k + 1];
                                topCosts[k + 1] = tc;
                                topGains[k + 1] = tg;
                            }
                        }
                    }
                }
            }
        }

        double[] bestGains = topGains[0].clone();
        double bestCost = topCosts[0];
        for (int s = 0; s < 3; s++) {
            double[] refined = nelderMead(plant, ticksPerRev, topGains[s]);
            double c = robustCost(plant, ticksPerRev, refined, null);
            if (c < bestCost) {
                bestCost = c;
                bestGains = refined;
            }
        }

        double[] metrics = new double[3]; // [settleSec, overshootPct, steadyRpm]
        double finalCost = robustCost(plant, ticksPerRev, bestGains, metrics);
        return new OptResult(bestGains, finalCost, metrics[0], metrics[1], metrics[2]);
    }

    private static double[] nelderMead(PlantModel plant, double ticksPerRev, double[] seed) {
        double[][] simplex = new double[4][3];
        double[] costs = new double[4];
        simplex[0] = clipGains(seed);
        costs[0] = robustCost(plant, ticksPerRev, simplex[0], null);
        double[] step = {0.35, 0.35, 0.012};
        for (int i = 1; i <= 3; i++) {
            simplex[i] = seed.clone();
            simplex[i][i - 1] += (seed[i - 1] + step[i - 1] <= PID_MAX[i - 1]) ? step[i - 1] : -step[i - 1];
            simplex[i] = clipGains(simplex[i]);
            costs[i] = robustCost(plant, ticksPerRev, simplex[i], null);
        }

        double[] centroid = new double[3];
        double[] trial = new double[3];
        for (int iter = 0; iter < 55; iter++) {
            sortSimplex(simplex, costs);
            if (costs[3] - costs[0] < 1e-4) break;
            for (int j = 0; j < 3; j++) {
                centroid[j] = (simplex[0][j] + simplex[1][j] + simplex[2][j]) / 3.0;
            }
            for (int j = 0; j < 3; j++) trial[j] = centroid[j] + 1.0 * (centroid[j] - simplex[3][j]);
            double[] reflected = clipGains(trial);
            double fRef = robustCost(plant, ticksPerRev, reflected, null);

            if (fRef < costs[0]) {
                for (int j = 0; j < 3; j++) trial[j] = centroid[j] + 2.0 * (reflected[j] - centroid[j]);
                double[] expanded = clipGains(trial);
                double fExp = robustCost(plant, ticksPerRev, expanded, null);
                if (fExp < fRef) {
                    simplex[3] = expanded;
                    costs[3] = fExp;
                } else {
                    simplex[3] = reflected;
                    costs[3] = fRef;
                }
            } else if (fRef < costs[2]) {
                simplex[3] = reflected;
                costs[3] = fRef;
            } else {
                boolean contractOut = fRef < costs[3];
                double[] base = contractOut ? reflected : simplex[3];
                for (int j = 0; j < 3; j++) trial[j] = centroid[j] + 0.5 * (base[j] - centroid[j]);
                double[] contracted = clipGains(trial);
                double fCon = robustCost(plant, ticksPerRev, contracted, null);
                if (fCon < Math.min(fRef, costs[3])) {
                    simplex[3] = contracted;
                    costs[3] = fCon;
                } else {
                    for (int i = 1; i <= 3; i++) {
                        for (int j = 0; j < 3; j++) simplex[i][j] = 0.5 * (simplex[0][j] + simplex[i][j]);
                        simplex[i] = clipGains(simplex[i]);
                        costs[i] = robustCost(plant, ticksPerRev, simplex[i], null);
                    }
                }
            }
        }
        sortSimplex(simplex, costs);
        return simplex[0];
    }

    private static void sortSimplex(double[][] simplex, double[] costs) {
        for (int i = 0; i < 4; i++) {
            for (int j = i + 1; j < 4; j++) {
                if (costs[j] < costs[i]) {
                    double tc = costs[i];
                    costs[i] = costs[j];
                    costs[j] = tc;
                    double[] tv = simplex[i];
                    simplex[i] = simplex[j];
                    simplex[j] = tv;
                }
            }
        }
    }

    private static double[] clipGains(double[] g) {
        return new double[]{
                Maths.clip(g[0], PID_MIN[0], PID_MAX[0]),
                Maths.clip(g[1], PID_MIN[1], PID_MAX[1]),
                Maths.clip(g[2], PID_MIN[2], PID_MAX[2])
        };
    }

    private static double robustCost(PlantModel plant, double ticksPerRev, double[] gains, double[] outNominalMetrics) {
        final double[] kaScale = {1.00, 1.25, 0.80};
        final double[] delayAdd = {0.000, 0.010, -0.005};
        final double[] weights = {0.60, 0.20, 0.20};

        double total = 0.0;
        for (int c = 0; c < 3; c++) {
            double kA = plant.kA * kaScale[c];
            double delay = Math.max(0.0, plant.delaySec + delayAdd[c]);
            double[] m1 = new double[3];
            double cStep1 = simulateScenario(plant, ticksPerRev, gains, kA, delay,
                    0.55, 0.72, 0.0, 1.00, 12.0, m1);
            double[] m2 = new double[3];
            double cDrop = simulateScenario(plant, ticksPerRev, gains, kA, delay,
                    0.75, 0.75, -0.09, 1.03, 12.0, m2);
            double[] m3 = new double[3];
            double cStep2 = simulateScenario(plant, ticksPerRev, gains, kA, delay,
                    0.68, 0.85, 0.0, 0.97, 11.6, m3);
            double cornerCost = 0.35 * cStep1 + 0.40 * cDrop + 0.25 * cStep2;
            total += weights[c] * cornerCost;

            if (c == 0 && outNominalMetrics != null) {
                outNominalMetrics[0] = Math.max(m1[0], m2[0]);
                outNominalMetrics[1] = Math.max(m1[1], m2[1]);
                outNominalMetrics[2] = Math.max(m1[2], Math.max(m2[2], m3[2]));
            }
        }
        return total;
    }

    /**
     * Simulates Flywheel.requestRpm discrete loop over 1.8 s on a single scenario.
     * Returns smooth cost and writes [settleSec, overshootPct, tailSteadyRpm] into outMetrics.
     */
    private static double simulateScenario(PlantModel plant, double ticksPerRev, double[] gains,
                                           double kA, double delaySec,
                                           double startRatio, double targetRatio, double instantDropRatio,
                                           double ffScale, double vCap, double[] outMetrics) {
        final int steps = 180; // 1.80 s at 10ms
        final int delaySteps = Math.max(0, (int) Math.round(delaySec / DT));
        final double[] voltRing = new double[delaySteps + 1];
        int ringIdx = 0;

        double rInit = Math.max(0.05, startRatio + instantDropRatio);
        double vInit = plant.vFf(rInit) * ffScale;
        for (int i = 0; i < voltRing.length; i++) voltRing[i] = vInit;

        double rTrue = rInit;
        double rMeas = rInit;
        double accelRate = 0.0; // normalized acceleration (r / s)
        Maths.Pid pid = new Maths.Pid(gains, INTEGRAL_HARD_LIMIT);
        double safeTpr = ticksPerRev > 0 ? ticksPerRev : 28.0;
        double rpmPerRate = plant.refSpeed * 60.0 / safeTpr;

        double itae = 0.0;
        double maxOvershootRatio = 0.0;
        double effortSum = 0.0;
        double prevDuty = vInit / NOMINAL_VOLTS;
        double quietTime = 0.0;
        double settleSec = 1.80;
        boolean settledFound = false;
        double tailErrSum = 0.0;
        int tailCount = 0;
        double deltaScale = Math.max(0.08, Math.abs(targetRatio - rInit));

        for (int k = 0; k < steps; k++) {
            double t = k * DT;
            // Deterministic micro-jitter (+/- 10 RPM) keeps D gain physically regularized
            double jitterRate = 10.0 * Math.sin(1.9 * k) / Math.max(100.0, rpmPerRate);
            double noisyR = Math.max(0.0, rTrue + jitterRate);
            double priorMeas = rMeas;
            rMeas += DT / (FLYWHEEL_IIR_VEL_TAU + DT) * (noisyR - rMeas);
            double rawAcc = (rMeas - priorMeas) / DT;
            accelRate += DT / (FLYWHEEL_IIR_ACCEL_TAU + DT) * (rawAcc - accelRate);

            double errRpm = (targetRatio - rMeas) * rpmPerRate;
            double vFfTarget = plant.vFf(targetRatio) * ffScale;
            double availableDuty = vCap / NOMINAL_VOLTS;
            double cmdDuty;
            if (errRpm < -OVERSPEED_COAST_RPM) {
                pid.clampIntegral(-INTEGRAL_CONFIG_LIMIT, 0.0);
                cmdDuty = 0.0;
            } else {
                boolean allowIntegral = Math.abs(errRpm) <= INTEGRAL_ZONE_RPM;
                pid.clampIntegral(-INTEGRAL_CONFIG_LIMIT, INTEGRAL_CONFIG_LIMIT);
                cmdDuty = pid.update(targetRatio - rMeas, Maths.clip(accelRate, -1.5, 1.5),
                        vFfTarget / NOMINAL_VOLTS, DT, 0.0, availableDuty, allowIntegral);
                pid.clampIntegral(-INTEGRAL_CONFIG_LIMIT, INTEGRAL_CONFIG_LIMIT);
            }
            double cmdVolts = Maths.clip(NOMINAL_VOLTS * cmdDuty, 0.0, vCap);
            effortSum += Math.abs(cmdDuty - prevDuty);
            prevDuty = cmdDuty;

            voltRing[ringIdx] = cmdVolts;
            int readIdx = (ringIdx + 1) % voltRing.length;
            double vDel = voltRing[readIdx];
            ringIdx = readIdx;

            // Integrate plant over DT in 2 substeps
            double h = 0.5 * DT;
            for (int s = 0; s < 2; s++) {
                double vFf = plant.vFf(rTrue);
                double dr;
                if (vDel > vFf) {
                    dr = (vDel - vFf) / Math.max(0.05, kA);
                } else {
                    double frac = Maths.clip((vFf - vDel) / Math.max(0.5, vFf), 0.0, 1.0);
                    dr = -(plant.coastC0 + plant.coastC1 * rTrue) * frac;
                }
                rTrue = Math.max(0.0, rTrue + dr * h);
            }

            double absErrNorm = Math.abs(targetRatio - rTrue) / deltaScale;
            itae += t * absErrNorm * DT;
            double over = rTrue - targetRatio;
            if (over > maxOvershootRatio) maxOvershootRatio = over;

            double trueErrRpm = Math.abs(targetRatio - rTrue) * rpmPerRate;
            double tolRpm = Math.max(55.0, 0.025 * targetRatio * rpmPerRate);
            if (trueErrRpm <= tolRpm) {
                quietTime += DT;
                if (!settledFound && quietTime >= 0.15) {
                    settleSec = Math.max(0.0, t - 0.15);
                    settledFound = true;
                }
            } else {
                quietTime = 0.0;
            }
            if (t >= 1.35) {
                tailErrSum += trueErrRpm;
                tailCount++;
            }
        }

        double overshootPct = 100.0 * (maxOvershootRatio / deltaScale);
        double tailSteadyRpm = tailCount > 0 ? tailErrSum / tailCount : 0.0;
        double normItae = itae / (0.5 * 1.8 * 1.8);
        double overPenalty = overshootPct > 4.0 ? 0.18 * (overshootPct - 4.0) : 0.04 * overshootPct;
        double steadyPenalty = tailSteadyRpm / 60.0;
        double cost = 2.0 * normItae + 0.85 * (settleSec / 1.8) + overPenalty + steadyPenalty + 0.06 * effortSum;

        if (outMetrics != null) {
            outMetrics[0] = settleSec;
            outMetrics[1] = overshootPct;
            outMetrics[2] = tailSteadyRpm;
        }
        return cost;
    }
}
