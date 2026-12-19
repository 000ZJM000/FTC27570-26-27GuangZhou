package org.firstinspires.ftc.teamcode.biobuzz.config;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.json.JSONException;
import org.json.JSONObject;

/** Complete Pedro 3 Foresight AutoTune result, in inches and radians. */
public final class PedroTuningResult {
    public static final String FILE_NAME = "pedro_foresight.json";
    private static final int VERSION = 1;
    private static final double TRANSLATIONAL_SWITCH_IN = 2.5;

    public final double forwardVelocity, strafeVelocity, forwardDeceleration, strafeDeceleration;
    public final double headingLinear, headingQuadratic, headingP;
    public final double forwardLinear, forwardQuadratic, strafeLinear, strafeQuadratic;
    public final double forwardPrimaryP, forwardSecondaryP, strafePrimaryP, strafeSecondaryP;
    public final double coastKV, brakeKV;

    public PedroTuningResult(double forwardVelocity, double strafeVelocity,
                             double forwardDeceleration, double strafeDeceleration,
                             double headingLinear, double headingQuadratic, double headingP,
                             double forwardLinear, double forwardQuadratic, double strafeLinear, double strafeQuadratic,
                             double forwardPrimaryP, double forwardSecondaryP,
                             double strafePrimaryP, double strafeSecondaryP, double coastKV, double brakeKV) {
        this.forwardVelocity = forwardVelocity;
        this.strafeVelocity = strafeVelocity;
        this.forwardDeceleration = forwardDeceleration;
        this.strafeDeceleration = strafeDeceleration;
        this.headingLinear = headingLinear;
        this.headingQuadratic = headingQuadratic;
        this.headingP = headingP;
        this.forwardLinear = forwardLinear;
        this.forwardQuadratic = forwardQuadratic;
        this.strafeLinear = strafeLinear;
        this.strafeQuadratic = strafeQuadratic;
        this.forwardPrimaryP = forwardPrimaryP;
        this.forwardSecondaryP = forwardSecondaryP;
        this.strafePrimaryP = strafePrimaryP;
        this.strafeSecondaryP = strafeSecondaryP;
        this.coastKV = coastKV;
        this.brakeKV = brakeKV;
        if (!isValid()) throw new IllegalArgumentException("Invalid Foresight AutoTune result");
    }

    private boolean isValid() {
        return Maths.finite(forwardVelocity, strafeVelocity, forwardDeceleration, strafeDeceleration,
                headingLinear, headingQuadratic, headingP, forwardLinear, forwardQuadratic, strafeLinear,
                strafeQuadratic, forwardPrimaryP, forwardSecondaryP, strafePrimaryP, strafeSecondaryP, coastKV, brakeKV)
                && forwardVelocity > 0 && strafeVelocity > 0 && forwardDeceleration > 0 && strafeDeceleration > 0
                && headingP > 0 && forwardPrimaryP > 0 && forwardSecondaryP > 0
                && strafePrimaryP > 0 && strafeSecondaryP > 0 && coastKV > 0 && brakeKV > 0
                && (headingLinear > 0 || headingQuadratic > 0)
                && (forwardLinear > 0 || forwardQuadratic > 0)
                && (strafeLinear > 0 || strafeQuadratic > 0);
    }

    public void applyTo(ForesightConfig c) {
        c.forwardTranslational.set(Controller.piecewise(Controller.proportional(forwardSecondaryP))
                .put(TRANSLATIONAL_SWITCH_IN, Controller.proportional(forwardPrimaryP)));
        c.strafeTranslational.set(Controller.piecewise(Controller.proportional(strafeSecondaryP))
                .put(TRANSLATIONAL_SWITCH_IN, Controller.proportional(strafePrimaryP)));
        c.headingFeedback.set(Controller.proportional(headingP));
        c.coast.set(Controller.proportionalFeedforward(coastKV));
        c.brake.set(Controller.proportionalFeedforward(brakeKV));
        c.linearBrakeCoefficients.set(Matrix.diag(forwardLinear, strafeLinear));
        c.quadraticBrakeCoefficients.set(Matrix.diag(forwardQuadratic, strafeQuadratic));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(headingLinear, headingQuadratic));
        c.maxAchievableForwardVelocity.set(forwardVelocity);
        c.maxAchievableStrafeVelocity.set(strafeVelocity);
        c.naturalForwardDeceleration.set(forwardDeceleration);
        c.naturalStrafeDeceleration.set(strafeDeceleration);
    }

    public JSONObject toJson() throws JSONException {
        return new JSONObject().put("version", VERSION)
                .put("maxAchievableForwardVelocity", forwardVelocity)
                .put("maxAchievableStrafeVelocity", strafeVelocity)
                .put("naturalForwardDeceleration", forwardDeceleration)
                .put("naturalStrafeDeceleration", strafeDeceleration)
                .put("headingBrakingLinearCoefficient", headingLinear)
                .put("headingBrakingQuadraticCoefficient", headingQuadratic)
                .put("headingP", headingP)
                .put("forwardBrakingLinearCoefficient", forwardLinear)
                .put("forwardBrakingQuadraticCoefficient", forwardQuadratic)
                .put("strafeBrakingLinearCoefficient", strafeLinear)
                .put("strafeBrakingQuadraticCoefficient", strafeQuadratic)
                .put("forwardTranslationalPrimaryP", forwardPrimaryP)
                .put("forwardTranslationalSecondaryP", forwardSecondaryP)
                .put("strafeTranslationalPrimaryP", strafePrimaryP)
                .put("strafeTranslationalSecondaryP", strafeSecondaryP)
                .put("coastKV", coastKV).put("brakeKV", brakeKV);
    }

    public boolean save(CalibrationStore store) {
        try {
            return store.writeJson(FILE_NAME, toJson());
        } catch (JSONException invalid) {
            return false;
        }
    }

    /** Invalid, incomplete or absent data uses RobotConfig defaults. */
    public static PedroTuningResult load(CalibrationStore store) {
        JSONObject json = store.readLocalJson(FILE_NAME);
        if (json == null || json.optInt("version") != VERSION) return null;
        try {
            return new PedroTuningResult(json.getDouble("maxAchievableForwardVelocity"),
                    json.getDouble("maxAchievableStrafeVelocity"), json.getDouble("naturalForwardDeceleration"),
                    json.getDouble("naturalStrafeDeceleration"), json.getDouble("headingBrakingLinearCoefficient"),
                    json.getDouble("headingBrakingQuadraticCoefficient"), json.getDouble("headingP"),
                    json.getDouble("forwardBrakingLinearCoefficient"), json.getDouble("forwardBrakingQuadraticCoefficient"),
                    json.getDouble("strafeBrakingLinearCoefficient"), json.getDouble("strafeBrakingQuadraticCoefficient"),
                    json.getDouble("forwardTranslationalPrimaryP"), json.getDouble("forwardTranslationalSecondaryP"),
                    json.getDouble("strafeTranslationalPrimaryP"), json.getDouble("strafeTranslationalSecondaryP"),
                    json.getDouble("coastKV"), json.getDouble("brakeKV"));
        } catch (JSONException | IllegalArgumentException invalid) {
            return null;
        }
    }
}
