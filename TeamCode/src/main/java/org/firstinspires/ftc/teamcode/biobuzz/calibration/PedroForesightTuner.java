package org.firstinspires.ftc.teamcode.biobuzz.calibration;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.biobuzz.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.biobuzz.config.PedroConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.PedroTuningResult;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotStateStorage;
import org.firstinspires.ftc.teamcode.biobuzz.core.ControlLoop;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.localization.PedroPinpointLocalizer;
import org.firstinspires.ftc.teamcode.biobuzz.localization.PinpointPose;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.File;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Locale;

import static com.pedropathing.utils.Utils.linearFit;
import static com.pedropathing.utils.Utils.quadraticFit;

/**
 * Foresight identification procedure adapted from Pedro-Pathing/Quickstart v3.0.2
 * (pedro/procedures/ForesightTuner.java), using the original motion profiles and fits.
 * Uses BIOBUZZ hardware, localization, bounded measurement steps and on-robot persistence.
 */
public final class PedroForesightTuner extends Procedure {
    @Tuner(name = "BIOBUZZ Foresight Tuner")
    public static Procedure foresightTuner() {
        return new PedroForesightTuner();
    }

    private PedroForesightTuner() {
        super("BIOBUZZ Foresight Tuner", "Tune Foresight using m-1 through m-4 and Pinpoint. "
                + "All ten successful measurements are automatically saved on the Robot Controller.");
    }

    @Override public void run() throws InterruptedException {
        Inputs distanceInput = inputs("Velocity test distance", "Clear space for a full-power drive and coast in each direction (inches).");
        Inputs.Field<Double> distance = distanceInput.d("Distance").withDefault(48.0);
        awaitInputs(distanceInput);
        double velocityDistance = positive(distance.get(), "Velocity test distance");
        double forwardVelocity = runOpMode(new VelocityStep(Axis.FORWARD, velocityDistance));
        double strafeVelocity = runOpMode(new VelocityStep(Axis.STRAFE, velocityDistance));

        Inputs velocityInput = inputs("Deceleration test velocity", "Target speed before coasting (inches/second).");
        Inputs.Field<Double> velocity = velocityInput.d("Velocity").withDefault(30.0);
        awaitInputs(velocityInput);
        double targetVelocity = positive(velocity.get(), "Deceleration test velocity");
        double maxAllowedTarget = Math.max(5.0, 0.75 * Math.min(forwardVelocity, strafeVelocity));
        if (targetVelocity >= maxAllowedTarget) {
            RobotLog.ww("BioBuzzAutoTune",
                    "Clamping deceleration target velocity %.1f -> %.1f in/s (min max vel=%.1f)",
                    targetVelocity, maxAllowedTarget, Math.min(forwardVelocity, strafeVelocity));
            targetVelocity = maxAllowedTarget;
        }
        double forwardDeceleration = runOpMode(new DecelerationStep(Axis.FORWARD, targetVelocity));
        double strafeDeceleration = runOpMode(new DecelerationStep(Axis.STRAFE, targetVelocity));

        double[] headingBraking = runOpMode(new HeadingBrakingStep());
        double[] heading = runOpMode(new SystemIdentificationStep(Axis.HEADING));

        Inputs brakingInput = inputs("Braking test distance", "Distance for repeated forward and lateral braking runs (inches).");
        Inputs.Field<Double> brakingDistance = brakingInput.d("Distance").withDefault(36.0);
        awaitInputs(brakingInput);
        double brakingTravel = Math.max(15.0, positive(brakingDistance.get(), "Braking test distance"));
        double[] forwardBraking = runOpMode(new TranslationalBrakingStep(Axis.FORWARD, brakingTravel, headingBraking, heading[0]));
        double[] strafeBraking = runOpMode(new TranslationalBrakingStep(Axis.STRAFE, brakingTravel, headingBraking, heading[0]));
        double[] forward = runOpMode(new SystemIdentificationStep(Axis.FORWARD));
        double[] strafe = runOpMode(new SystemIdentificationStep(Axis.STRAFE));

        PedroTuningResult tuned = new PedroTuningResult(forwardVelocity, strafeVelocity,
                forwardDeceleration, strafeDeceleration, headingBraking[0], headingBraking[1], heading[0],
                forwardBraking[0], forwardBraking[1], strafeBraking[0], strafeBraking[1],
                forward[0], forward[1], strafe[0], strafe[1], forward[2], forward[3]);
        if (Thread.currentThread().isInterrupted()) throw new InterruptedException();
        CalibrationStore store = new CalibrationStore(AppUtil.getDefContext());
        if (!tuned.save(store)) abort("Unable to write the Foresight calibration file. Check Robot Controller storage.");

        try {
            JSONObject json = tuned.toJson();
            Iterator<String> names = json.keys();
            while (names.hasNext()) {
                String name = names.next();
                result(name, json.get(name));
            }
            result("Saved to", new File(store.directory(), PedroTuningResult.FILE_NAME).getAbsolutePath());
            code(Language.JSON, json.toString(2));
        } catch (JSONException invalid) {
            throw new IllegalStateException("Unable to display the AutoTune result", invalid);
        }
    }

    private static double positive(double value, String name) {
        if (!Double.isFinite(value) || value <= 0) throw new IllegalArgumentException("Invalid " + name);
        return value;
    }

    private enum Axis {
        FORWARD, STRAFE, HEADING;

        DrivePowers powers(double power, double correction) {
            switch (this) {
                case FORWARD: return new DrivePowers(power, 0, correction);
                case STRAFE: return new DrivePowers(0, power, correction);
                default: return new DrivePowers(0, 0, power);
            }
        }

        double position(Pose pose) {
            return this == FORWARD ? pose.x() : pose.y();
        }

        double velocity(Localizer localizer) {
            switch (this) {
                case FORWARD: return localizer.twist().toVector2D().x();
                case STRAFE: return localizer.twist().toVector2D().y();
                default: return localizer.velocity().omega;
            }
        }
    }

    /** Robot-origin localizer for AutoTune so Pose.zero() maps directly to Pinpoint (0, 0, 0),
     * with transient-loss dead-reckoning grace so single I2C bad reads never abort tuning. */
    private static final class TunerLocalizer implements Localizer {
        private static final double MM_PER_INCH = PedroPinpointLocalizer.MM_PER_INCH;
        private static final double TRANSIENT_LOSS_GRACE_SECONDS = 1.0;
        private final PinpointPose pinpoint;
        private double estForwardMm, estLeftMm;
        private double lastUpdateTime = Double.NaN;
        private boolean lastSampleFresh;
        private boolean inTransientLoss;

        TunerLocalizer(PinpointPose pinpoint) {
            this.pinpoint = pinpoint;
        }

        @Override public void setPose(Pose pose) {
            if (!pinpoint.anchor(pose.x() * MM_PER_INCH, -pose.y() * MM_PER_INCH, pose.heading())
                    || !pinpoint.positionValid) {
                throw new IllegalStateException("Pinpoint 起点未就绪：" + pinpoint.status);
            }
            estForwardMm = pinpoint.forward;
            estLeftMm = pinpoint.left;
            lastUpdateTime = Maths.time();
            lastSampleFresh = true;
            inTransientLoss = false;
        }

        @Override public MotionState state() {
            double fwdMm = (!Double.isFinite(lastUpdateTime) || pinpoint.positionValid) ? pinpoint.forward : estForwardMm;
            double leftMm = (!Double.isFinite(lastUpdateTime) || pinpoint.positionValid) ? pinpoint.left : estLeftMm;
            Pose pose = new Pose(fwdMm / MM_PER_INCH, leftMm / MM_PER_INCH, pinpoint.heading);
            Velocity velocity = new Velocity(pinpoint.forwardVelocity / MM_PER_INCH,
                    pinpoint.leftVelocity / MM_PER_INCH, pinpoint.yawRate);
            return MotionState.ofVelocity(pose, velocity);
        }

        @Override public void update() {
            double now = Maths.time();
            double dt = Double.isFinite(lastUpdateTime) ? Maths.clip(now - lastUpdateTime, 0.0, 0.10) : 0.0;
            lastUpdateTime = now;
            if (sample()) {
                if (inTransientLoss) {
                    RobotLog.ii("BioBuzzAutoTune", "TunerLocalizer recovered from transient loss");
                    inTransientLoss = false;
                }
                return;
            }
            if (pinpoint.recentlyLocated(TRANSIENT_LOSS_GRACE_SECONDS)) {
                estForwardMm += pinpoint.forwardVelocity * dt;
                estLeftMm += pinpoint.leftVelocity * dt;
                if (!inTransientLoss) {
                    inTransientLoss = true;
                    RobotLog.ww("BioBuzzAutoTune",
                            "TunerLocalizer transient hold (%s): dead-reckoning up to %.2fs",
                            pinpoint.status, TRANSIENT_LOSS_GRACE_SECONDS);
                }
                return;
            }
            throw new IllegalStateException("Pinpoint 定位失效：" + pinpoint.status);
        }

        boolean sample() {
            pinpoint.update();
            lastSampleFresh = pinpoint.positionValid;
            if (pinpoint.positionValid) {
                estForwardMm = pinpoint.forward;
                estLeftMm = pinpoint.left;
                inTransientLoss = false;
            }
            return pinpoint.positionValid;
        }

        boolean freshSample() {
            return lastSampleFresh;
        }

        String status() {
            return pinpoint.status;
        }

        @Override public void reset() {
            lastUpdateTime = Double.NaN;
            lastSampleFresh = false;
            inTransientLoss = false;
            if (!pinpoint.startImu()) throw new IllegalStateException(pinpoint.status);
        }
    }

    /** AutoTune creates each step as a separate SDK OpMode; initialize and stop that hardware here. */
    private abstract static class MotionStep<T> extends TuningOpMode<T> {
        private final double timeout, travelLimit;
        private ControlLoop loop;
        private double startedAt, lastFrame, nextDisplay;
        TunerLocalizer localizer;
        Mecanum drivetrain;

        MotionStep(String name, String description, double timeout, double travelLimit) {
            super(name, description + " Keep the chassis still during Pinpoint initialization.", false);
            this.timeout = timeout;
            this.travelLimit = travelLimit;
        }

        @Override protected final T runTuningOpMode() throws InterruptedException {
            RobotStateStorage.clearAutoPose();
            try (ControlLoop control = new ControlLoop(hardwareMap)) {
                loop = control;
                drivetrain = new Mecanum(hardwareMap, PedroConfig.mecanumConfig());
                try {
                    drivetrain.stop(true);
                    PinpointPose pinpoint = new PinpointPose(hardwareMap);
                    localizer = new TunerLocalizer(pinpoint);
                    if (!pinpoint.startImu()) {
                        sleep(100);
                        if (!pinpoint.startImu()) throw new IllegalStateException(pinpoint.status);
                    }
                    double deadline = Maths.time() + 8.0;
                    while (!pinpoint.isReadyForAnchor()) {
                        checkStop();
                        if (Maths.time() >= deadline) throw new IllegalStateException("Pinpoint: " + pinpoint.status);
                        control.beginFrame();
                        localizer.sample();
                        sleep(20);
                    }
                    waitForStart();
                    checkStop();
                    anchorZeroAndConfirm(control);
                    startedAt = Maths.time();
                    nextDisplay = startedAt;
                    lastFrame = control.beginFrame();
                    sample();
                    T measurement = measure();
                    checkStop();
                    return measurement;
                } finally {
                    boolean interrupted = Thread.interrupted();
                    try {
                        ControlLoop.safeStop("Pedro AutoTune", () -> drivetrain.stop(true));
                    } finally {
                        if (interrupted) Thread.currentThread().interrupt();
                    }
                }
            }
        }

        private void anchorZeroAndConfirm(ControlLoop control) throws InterruptedException {
            localizer.setPose(Pose.zero());
            double deadline = Maths.time() + 0.60;
            int reanchors = 0;
            while (Maths.time() < deadline) {
                checkStop();
                sleep(20);
                control.beginFrame();
                if (localizer.sample() && localizer.pose().distance(Pose.zero()) <= 1.0) {
                    return;
                }
                double elapsed = 0.60 - (deadline - Maths.time());
                if ((reanchors == 0 && elapsed >= 0.20) || (reanchors == 1 && elapsed >= 0.40)) {
                    reanchors++;
                    localizer.setPose(Pose.zero());
                }
            }
            Pose pose = localizer.pose();
            String msg = String.format(Locale.ROOT,
                    "Pinpoint zero anchor did not latch (x=%.2f in, y=%.2f in, h=%.1f deg, status=%s)",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()), localizer.status());
            RobotLog.ww("BioBuzzAutoTune", "%s", msg);
            throw new IllegalStateException(msg);
        }

        abstract T measure() throws InterruptedException;

        final double sample() throws InterruptedException {
            checkStop();
            sleep(loop.remainingMillis(lastFrame));
            checkStop();
            lastFrame = loop.beginFrame();
            if (lastFrame - startedAt > timeout) {
                Pose p = localizer.pose();
                Velocity v = localizer.velocity();
                String msg = String.format(Locale.ROOT,
                        "%s timed out (x=%.2f in, y=%.2f in, h=%.1f deg, vx=%.1f in/s, vy=%.1f in/s)",
                        name, p.x(), p.y(), Math.toDegrees(p.heading()), v.vx, v.vy);
                RobotLog.ww("BioBuzzAutoTune", "%s", msg);
                throw new IllegalStateException(msg);
            }
            localizer.update();
            double dist = localizer.pose().distance(Pose.zero());
            if (dist > travelLimit) {
                Pose p = localizer.pose();
                Velocity v = localizer.velocity();
                String msg = String.format(Locale.ROOT,
                        "%s exceeded the allowed travel distance (dist=%.2f > %.2f in, x=%.2f, y=%.2f, h=%.1f deg, vx=%.1f, vy=%.1f)",
                        name, dist, travelLimit, p.x(), p.y(), Math.toDegrees(p.heading()), v.vx, v.vy);
                RobotLog.ww("BioBuzzAutoTune", "%s", msg);
                throw new IllegalStateException(msg);
            }
            if (lastFrame >= nextDisplay) {
                nextDisplay = lastFrame + 0.25;
                telemetry.addData("Pedro AutoTune", name);
                telemetry.addData("Pose", localizer.pose());
                telemetry.addData("Elapsed", "%.1f s", lastFrame - startedAt);
                telemetry.update();
            }
            return lastFrame;
        }

        final void checkDriveAxisSanity(Axis axis) {
            if (axis != Axis.FORWARD && axis != Axis.STRAFE) return;
            Pose pose = localizer.pose();
            double along = axis.position(pose);
            double cross = axis == Axis.FORWARD ? pose.y() : pose.x();
            if (along < -8.0) {
                drivetrain.stop(true);
                String podConst = axis == Axis.FORWARD ? "RobotConfig.X_POD_DIRECTION" : "RobotConfig.Y_POD_DIRECTION";
                String msg = String.format(Locale.ROOT,
                        "%s detected negative travel (along=%.2f in, x=%.2f, y=%.2f, h=%.1f deg). "
                                + "Check %s (likely reversed).",
                        name, along, pose.x(), pose.y(), Math.toDegrees(pose.heading()), podConst);
                RobotLog.ww("BioBuzzAutoTune", "%s", msg);
                throw new IllegalStateException(msg);
            }
            if (Math.abs(cross) > 12.0 && Math.abs(along) < 3.0) {
                drivetrain.stop(true);
                String msg = String.format(Locale.ROOT,
                        "%s detected large lateral drift with almost no forward progress "
                                + "(along=%.2f in, cross=%.2f in, x=%.2f, y=%.2f, h=%.1f deg). "
                                + "X/Y odometry pods may be swapped or chassis is veering sharply.",
                        name, along, cross, pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                RobotLog.ww("BioBuzzAutoTune", "%s", msg);
                throw new IllegalStateException(msg);
            }
        }

        final void drive(Axis axis, double power, double correction) {
            drivetrain.drive(axis.powers(power, correction), false);
        }

        private void checkStop() throws InterruptedException {
            if (isStopRequested() || Thread.currentThread().isInterrupted()) throw new InterruptedException();
        }
    }

    private static final class VelocityStep extends MotionStep<Double> {
        private final Axis axis;
        private final double distance;

        VelocityStep(Axis axis, double distance) {
            super("Max " + axis + " Velocity", "Drives " + distance + " in at full power.", 8,
                    Math.max(distance * 1.8, distance + 60.0));
            this.axis = axis;
            this.distance = distance;
        }

        @Override Double measure() throws InterruptedException {
            ArrayDeque<Double> velocities = new ArrayDeque<>();
            double peakVel = 0.0;
            drive(axis, 1, 0);
            while (axis.position(localizer.pose()) < distance) {
                sample();
                checkDriveAxisSanity(axis);
                if (localizer.freshSample()) {
                    double v = Math.abs(axis.velocity(localizer));
                    peakVel = Math.max(peakVel, v);
                    velocities.addLast(v);
                    if (velocities.size() > 10) velocities.removeFirst();
                }
            }
            drivetrain.stop(false);
            if (velocities.size() >= 3) {
                double total = 0;
                for (double value : velocities) total += value;
                return positive(total / velocities.size(), name);
            }
            if (peakVel > 1.0) return peakVel;
            throw new IllegalStateException("Not enough velocity samples");
        }
    }

    private static final class DecelerationStep extends MotionStep<Double> {
        private final Axis axis;
        private final double targetVelocity;

        DecelerationStep(Axis axis, double targetVelocity) {
            super(axis + " Deceleration", "Accelerates to " + targetVelocity + " in/s, then coasts to a stop.", 12, 136.0);
            this.axis = axis;
            this.targetVelocity = targetVelocity;
        }

        @Override Double measure() throws InterruptedException {
            drive(axis, 1, 0);
            double previousTime, previousVelocity;
            do {
                previousTime = sample();
                checkDriveAxisSanity(axis);
                previousVelocity = axis.velocity(localizer);
            } while (previousVelocity < targetVelocity);
            drivetrain.stop(false);

            double coastStartTime = previousTime;
            double coastStartVel = Math.abs(previousVelocity);
            double coastEndTime = previousTime;
            double coastEndVel = coastStartVel;
            double accelerationSum = 0;
            int count = 0;
            while (Math.abs(previousVelocity) > 1) {
                double time = sample();
                double velocity = axis.velocity(localizer);
                if (localizer.freshSample()) {
                    double dt = time - previousTime;
                    if (dt > 0) {
                        accelerationSum += (previousVelocity - velocity) / dt;
                        count++;
                    }
                    coastEndTime = time;
                    coastEndVel = Math.abs(velocity);
                    previousTime = time;
                    previousVelocity = velocity;
                }
            }
            if (count >= 2 && Double.isFinite(accelerationSum) && accelerationSum > 0) {
                return accelerationSum / count;
            }
            double totalDt = coastEndTime - coastStartTime;
            double totalDv = coastStartVel - coastEndVel;
            if (totalDt > 0.02 && totalDv > 1.0) {
                return totalDv / totalDt;
            }
            throw new IllegalStateException("Not enough deceleration samples");
        }
    }

    private static double trialPower(int trial, int trials, double minPower) {
        double fraction = (double) trial / (trials - 1);
        return minPower + (1 - Math.pow(fraction, 1.5)) * (1 - minPower);
    }

    private static double[] brakingFit(List<double[]> samples) {
        if (samples.isEmpty()) throw new IllegalStateException("Invalid braking model: no samples");
        if (samples.size() >= 3) {
            try {
                double[] coefficients = quadraticFit(samples);
                if (Maths.finite(coefficients) && (coefficients[0] > 0 || coefficients[1] > 0)) {
                    double c0 = Math.max(0.0, coefficients[0]);
                    double c1 = Math.max(0.0, coefficients[1]);
                    if (c0 > 0 || c1 > 0) {
                        if (coefficients[0] < 0 || coefficients[1] < 0) {
                            // Ensure clamped model stays close to measured data; otherwise use linear fit.
                            return linearBrakingFit(samples);
                        }
                        return new double[]{c0, c1};
                    }
                }
            } catch (RuntimeException ignored) {
                // Fall back to constrained positive linear fit below.
            }
        }
        return linearBrakingFit(samples);
    }

    private static double[] linearBrakingFit(List<double[]> samples) {
        double sumVD = 0.0, sumVV = 0.0;
        for (double[] s : samples) {
            double v = Math.abs(s[0]);
            double d = Math.abs(s[1]);
            sumVD += v * d;
            sumVV += v * v;
        }
        if (sumVV <= 1e-6) throw new IllegalStateException("Invalid braking model: degenerate velocities");
        return new double[]{Math.max(1e-4, sumVD / sumVV), 0.0};
    }

    private static final class HeadingBrakingStep extends MotionStep<double[]> {
        HeadingBrakingStep() {
            super("Heading Braking", "Spins in both directions at 12 different powers to identify braking.", 80, 72.0);
        }

        @Override double[] measure() throws InterruptedException {
            List<double[]> samples = new ArrayList<>();
            double totalHeading = 0;
            double previousHeading = localizer.pose().heading();
            for (int trial = 0; trial < 12; trial++) {
                int direction = trial % 2 == 0 ? 1 : -1;
                double power = trialPower(trial, 12, 0.2) * direction;
                drive(Axis.HEADING, power, 0);
                double start = Maths.time();
                while (Maths.time() - start < 2) {
                    sample();
                    double heading = localizer.pose().heading();
                    totalHeading += Angle.normalizeSigned(heading - previousHeading);
                    previousHeading = heading;
                }
                double rate = Math.abs(localizer.velocity().omega);
                double brakeStart = totalHeading;
                drive(Axis.HEADING, -0.001 * direction, 0);
                start = Maths.time();
                while (Math.abs(localizer.velocity().omega) > 0.001 && Maths.time() - start < 3) {
                    sample();
                    double heading = localizer.pose().heading();
                    totalHeading += Angle.normalizeSigned(heading - previousHeading);
                    previousHeading = heading;
                }
                double brakeDist = Math.abs(totalHeading - brakeStart);
                if (Double.isFinite(rate) && rate >= 0.08 && brakeDist >= 0.005) {
                    samples.add(new double[]{rate, brakeDist});
                } else {
                    RobotLog.ww("BioBuzzAutoTune", "Skipping degenerate heading braking trial %d (rate=%.3f, dist=%.4f)",
                            trial, rate, brakeDist);
                }
            }
            drivetrain.stop(false);
            return brakingFit(samples);
        }
    }

    private static final class TranslationalBrakingStep extends MotionStep<double[]> {
        private final Axis axis;
        private final double distance, headingP, headingLinear, headingQuadratic;

        TranslationalBrakingStep(Axis axis, double distance, double[] headingBraking, double headingP) {
            super(axis + " Braking", "Drives back and forth " + distance + " in at five powers. Leave space to coast.",
                    90, Math.max(distance * 2.0, distance + 72.0));
            this.axis = axis;
            this.distance = distance;
            this.headingP = headingP;
            headingLinear = headingBraking[0];
            headingQuadratic = headingBraking[1];
        }

        @Override double[] measure() throws InterruptedException {
            List<double[]> samples = new ArrayList<>();
            double returnDistance = axis == Axis.FORWARD ? 12 : 6;
            for (int trial = 0; trial < 5; trial++) {
                int direction = trial % 2 == 0 ? 1 : -1;
                double target = direction > 0 ? distance : returnDistance;
                double power = trialPower(trial, 5, 0.3) * direction;
                drive(axis, power, headingPower());
                double lastFreshSpeed = 0.0;
                do {
                    sample();
                    if (localizer.freshSample()) {
                        lastFreshSpeed = localizer.velocity().toVector2D().magnitude();
                    }
                    drive(axis, power, headingPower());
                } while (direction * (target - axis.position(localizer.pose())) > 0);

                Vector2D start = localizer.pose().toVector2D();
                double speed = localizer.freshSample()
                        ? localizer.velocity().toVector2D().magnitude()
                        : lastFreshSpeed;
                double brakeStarted = Maths.time();
                do {
                    double correction = headingPower();
                    drive(axis, -direction * (Math.abs(correction) + 0.001), correction);
                    sample();
                } while (localizer.velocity().toVector2D().magnitude() > 0.25 && Maths.time() - brakeStarted < 7);
                double brakeDist = localizer.pose().toVector2D().minus(start).magnitude();
                if (Double.isFinite(speed) && speed >= 0.5 && brakeDist >= 0.05) {
                    samples.add(new double[]{speed, brakeDist});
                } else {
                    RobotLog.ww("BioBuzzAutoTune", "Skipping degenerate %s braking trial %d (speed=%.2f, dist=%.3f)",
                            axis, trial, speed, brakeDist);
                }
                drivetrain.stop();
                double settle = Maths.time();
                while (Maths.time() - settle < 1 && trial < 4) sample();
            }
            return brakingFit(samples);
        }

        private double headingPower() {
            double rate = localizer.velocity().omega;
            double brakeDistance = headingLinear * rate + headingQuadratic * rate * Math.abs(rate);
            double error = Angle.normalizeSigned(-localizer.pose().heading()) - brakeDistance;
            return Maths.clip(headingP * error, -0.3, 1.0) / 2;
        }
    }

    /** Quickstart first-order velocity model and the same large/small error gain calculation. */
    private static final class SystemIdentificationStep extends MotionStep<double[]> {
        private static final double POWER = 0.4, RUNTIME = 1.2;
        private static final int STEADY_SAMPLES = 15;
        private final Axis axis;

        SystemIdentificationStep(Axis axis) {
            super(axis + " Controller Tuner", "Applies a 0.4 power step for 1.2 seconds to identify controller gains.",
                    5, axis == Axis.HEADING ? 48.0 : 120.0);
            this.axis = axis;
        }

        @Override double[] measure() throws InterruptedException {
            List<Double> times = new ArrayList<>();
            List<Double> velocities = new ArrayList<>();
            drive(axis, POWER, 0);
            double start = Maths.time();
            double elapsed;
            do {
                elapsed = sample() - start;
                if (localizer.freshSample()) {
                    times.add(elapsed);
                    velocities.add(Math.abs(axis.velocity(localizer)) / POWER);
                }
            } while (elapsed < RUNTIME);
            drivetrain.stop(false);
            if (velocities.size() < 3) throw new IllegalStateException("Not enough system identification samples");

            int steadyCount = Math.min(STEADY_SAMPLES, Math.max(3, velocities.size() / 3));
            double sum = 0;
            for (int i = velocities.size() - steadyCount; i < velocities.size(); i++) sum += velocities.get(i);
            double gain = positive(sum / steadyCount, "Steady-state velocity gain");
            List<Double> x = new ArrayList<>(), y = new ArrayList<>();
            for (int i = 0; i < velocities.size(); i++) {
                double velocity = velocities.get(i);
                if (velocity >= 0.05 * gain && velocity <= 0.90 * gain) {
                    x.add(times.get(i));
                    y.add(Math.log(gain - velocity));
                }
            }
            double tau = Double.NaN;
            if (x.size() >= 2) {
                double[] fit = linearFit(x.toArray(new Double[0]), y.toArray(new Double[0]));
                if (Double.isFinite(fit[1]) && fit[1] < -0.05) {
                    tau = -1.0 / fit[1];
                }
            }
            if (!Double.isFinite(tau) || tau <= 0.0) {
                double threshold = 0.632 * gain;
                for (int i = 0; i < velocities.size(); i++) {
                    if (velocities.get(i) >= threshold) {
                        tau = times.get(i);
                        break;
                    }
                }
                if (!Double.isFinite(tau) || tau <= 0.0) tau = 0.25;
                tau = Maths.clip(tau, 0.03, 1.5);
                RobotLog.ww("BioBuzzAutoTune", "%s SysId fallback tau=%.3fs (gain=%.2f, fitSamples=%d)",
                        name, tau, gain, x.size());
            }
            if (axis == Axis.HEADING) return new double[]{tau * 18.25 * 18.25 / gain};
            double kV = 1 / gain;
            return new double[]{tau * 10.2 * 10.2 / gain, tau * 6.2 * 6.2 / gain, kV, 0.85 * kV};
        }
    }
}
