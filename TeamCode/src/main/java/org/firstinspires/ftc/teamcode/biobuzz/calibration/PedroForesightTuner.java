package org.firstinspires.ftc.teamcode.biobuzz.calibration;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.pedropathing.utils.Angle;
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
        if (targetVelocity >= Math.min(forwardVelocity, strafeVelocity)) {
            abort("Deceleration target must be below both measured maximum velocities.");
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

        double velocity(PedroPinpointLocalizer localizer) {
            switch (this) {
                case FORWARD: return localizer.twist().toVector2D().x();
                case STRAFE: return localizer.twist().toVector2D().y();
                default: return localizer.velocity().omega;
            }
        }
    }

    /** AutoTune creates each step as a separate SDK OpMode; initialize and stop that hardware here. */
    private abstract static class MotionStep<T> extends TuningOpMode<T> {
        private final double timeout, travelLimit;
        private ControlLoop loop;
        private double startedAt, lastFrame, nextDisplay;
        PedroPinpointLocalizer localizer;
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
                    localizer = new PedroPinpointLocalizer(pinpoint);
                    if (!pinpoint.startImu()) throw new IllegalStateException(pinpoint.status);
                    double deadline = Maths.time() + 5;
                    while (!pinpoint.isReadyForAnchor()) {
                        checkStop();
                        if (Maths.time() >= deadline) throw new IllegalStateException("Pinpoint: " + pinpoint.status);
                        control.beginFrame();
                        localizer.sample();
                        sleep(20);
                    }
                    waitForStart();
                    checkStop();
                    localizer.setPose(Pose.zero());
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

        abstract T measure() throws InterruptedException;

        final double sample() throws InterruptedException {
            checkStop();
            sleep(loop.remainingMillis(lastFrame));
            checkStop();
            lastFrame = loop.beginFrame();
            if (lastFrame - startedAt > timeout) throw new IllegalStateException(name + " timed out");
            localizer.update();
            if (localizer.pose().distance(Pose.zero()) > travelLimit) {
                throw new IllegalStateException(name + " exceeded the allowed travel distance");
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
            super("Max " + axis + " Velocity", "Drives " + distance + " in at full power.", 8, distance + 24);
            this.axis = axis;
            this.distance = distance;
        }

        @Override Double measure() throws InterruptedException {
            ArrayDeque<Double> velocities = new ArrayDeque<>();
            drive(axis, 1, 0);
            while (axis.position(localizer.pose()) < distance) {
                sample();
                velocities.addLast(Math.abs(axis.velocity(localizer)));
                if (velocities.size() > 10) velocities.removeFirst();
            }
            drivetrain.stop(false);
            if (velocities.size() < 10) throw new IllegalStateException("Not enough velocity samples");
            double total = 0;
            for (double value : velocities) total += value;
            return positive(total / velocities.size(), name);
        }
    }

    private static final class DecelerationStep extends MotionStep<Double> {
        private final Axis axis;
        private final double targetVelocity;

        DecelerationStep(Axis axis, double targetVelocity) {
            super(axis + " Deceleration", "Accelerates to " + targetVelocity + " in/s, then coasts to a stop.", 12, 84);
            this.axis = axis;
            this.targetVelocity = targetVelocity;
        }

        @Override Double measure() throws InterruptedException {
            drive(axis, 1, 0);
            double previousTime, previousVelocity;
            do {
                previousTime = sample();
                previousVelocity = axis.velocity(localizer);
            } while (previousVelocity < targetVelocity);
            drivetrain.stop(false);

            double accelerationSum = 0;
            int count = 0;
            while (Math.abs(previousVelocity) > 1) {
                double time = sample();
                double velocity = axis.velocity(localizer);
                double dt = time - previousTime;
                if (dt > 0) {
                    accelerationSum += (previousVelocity - velocity) / dt;
                    count++;
                }
                previousTime = time;
                previousVelocity = velocity;
            }
            if (count < 2) throw new IllegalStateException("Not enough deceleration samples");
            return positive(accelerationSum / count, name);
        }
    }

    private static double trialPower(int trial, int trials, double minPower) {
        double fraction = (double) trial / (trials - 1);
        return minPower + (1 - Math.pow(fraction, 1.5)) * (1 - minPower);
    }

    private static double[] brakingFit(List<double[]> samples) {
        double[] coefficients = quadraticFit(samples);
        if (!Maths.finite(coefficients) || (coefficients[0] <= 0 && coefficients[1] <= 0)) {
            throw new IllegalStateException("Invalid braking model");
        }
        return coefficients;
    }

    private static final class HeadingBrakingStep extends MotionStep<double[]> {
        HeadingBrakingStep() {
            super("Heading Braking", "Spins in both directions at 12 different powers to identify braking.", 80, 36);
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
                double rate = positive(Math.abs(localizer.velocity().omega), "Heading braking velocity");
                double brakeStart = totalHeading;
                drive(Axis.HEADING, -0.001 * direction, 0);
                start = Maths.time();
                while (Math.abs(localizer.velocity().omega) > 0.001 && Maths.time() - start < 3) {
                    sample();
                    double heading = localizer.pose().heading();
                    totalHeading += Angle.normalizeSigned(heading - previousHeading);
                    previousHeading = heading;
                }
                samples.add(new double[]{rate, Math.abs(totalHeading - brakeStart)});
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
                    90, distance + 36);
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
                do {
                    sample();
                    drive(axis, power, headingPower());
                } while (direction * (target - axis.position(localizer.pose())) > 0);

                Vector2D start = localizer.pose().toVector2D();
                double speed = positive(localizer.velocity().toVector2D().magnitude(), "Braking velocity");
                double brakeStarted = Maths.time();
                do {
                    double correction = headingPower();
                    drive(axis, -direction * (Math.abs(correction) + 0.001), correction);
                    sample();
                } while (localizer.velocity().toVector2D().magnitude() > 0.25 && Maths.time() - brakeStarted < 7);
                samples.add(new double[]{speed, localizer.pose().toVector2D().minus(start).magnitude()});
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
                    5, axis == Axis.HEADING ? 24 : 48);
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
                times.add(elapsed);
                velocities.add(Math.abs(axis.velocity(localizer)) / POWER);
            } while (elapsed < RUNTIME);
            drivetrain.stop(false);
            if (velocities.size() < STEADY_SAMPLES) throw new IllegalStateException("Not enough system identification samples");

            double sum = 0;
            for (int i = velocities.size() - STEADY_SAMPLES; i < velocities.size(); i++) sum += velocities.get(i);
            double gain = positive(sum / STEADY_SAMPLES, "Steady-state velocity gain");
            List<Double> x = new ArrayList<>(), y = new ArrayList<>();
            for (int i = 0; i < velocities.size(); i++) {
                double velocity = velocities.get(i);
                if (velocity >= 0.1 * gain && velocity <= 0.8 * gain) {
                    x.add(times.get(i));
                    y.add(Math.log(gain - velocity));
                }
            }
            if (x.size() < 2) throw new IllegalStateException("Not enough acceleration samples for " + name);
            double[] fit = linearFit(x.toArray(new Double[0]), y.toArray(new Double[0]));
            double tau = positive(-1.0 / fit[1], "Time constant");
            if (axis == Axis.HEADING) return new double[]{tau * 18.25 * 18.25 / gain};
            double kV = 1 / gain;
            return new double[]{tau * 10.2 * 10.2 / gain, tau * 6.2 * 6.2 / gain, kV, 0.85 * kV};
        }
    }
}
