package org.firstinspires.ftc.teamcode.biobuzz.config;

import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

/**
 * Shared JSON calibration schema for the 4x BYNX ULTRA positional servo turret (ST1..ST4).
 * Mechanical geometry: 180 deg servo stroke x 1:2.7 speed-up = 486 deg full travel, active 360 deg (±180 deg).
 * Center 0.50 corresponds to straight FORWARD (phi = 0, 正前); CCW/left is positive.
 */
public final class TurretServoConfig {
    public static final int COUNT = 4;
    public static final int VERSION = 5;
    public static final String KIND = "biobuzz-turret-positional-v5";

    public static final class ServoCalib {
        public String name;
        public double centerPos = 0.50;
        public double leftTouchPos = 0.50;
        public double rightTouchPos = 0.50;
        public double backlashPos = 0.0;
        public int polarity = 1; // +1 if increasing PWM moves turret CCW/left, -1 if CW/right
        public boolean enabled = true;

        public ServoCalib(String name) {
            this.name = name;
        }

        public ServoCalib copy() {
            ServoCalib c = new ServoCalib(name);
            c.centerPos = centerPos;
            c.leftTouchPos = leftTouchPos;
            c.rightTouchPos = rightTouchPos;
            c.backlashPos = backlashPos;
            c.polarity = polarity;
            c.enabled = enabled;
            return c;
        }

        public JSONObject toJson() throws JSONException {
            return new JSONObject()
                    .put("name", name)
                    .put("centerPos", centerPos)
                    .put("leftTouchPos", leftTouchPos)
                    .put("rightTouchPos", rightTouchPos)
                    .put("backlashPos", backlashPos)
                    .put("polarity", polarity)
                    .put("enabled", enabled);
        }

        public static ServoCalib fromJson(JSONObject o, String fallbackName) {
            ServoCalib c = new ServoCalib(o.optString("name", fallbackName));
            c.centerPos = Maths.clip(finiteOr(o.optDouble("centerPos"), 0.50), 0.05, 0.95);
            c.leftTouchPos = Maths.clip(finiteOr(o.optDouble("leftTouchPos"), c.centerPos), 0.0, 1.0);
            c.rightTouchPos = Maths.clip(finiteOr(o.optDouble("rightTouchPos"), c.centerPos), 0.0, 1.0);
            c.backlashPos = Maths.clip(finiteOr(o.optDouble("backlashPos"), 0.0), 0.0, 0.25);
            c.polarity = o.optInt("polarity", 1) >= 0 ? 1 : -1;
            c.enabled = o.optBoolean("enabled", true);
            return c;
        }
    }

    public int version = VERSION;
    public boolean calibrated = false;
    public boolean step2Done = false;
    public boolean step3Done = false;
    public boolean step4Done = false;
    public final ServoCalib[] servos = new ServoCalib[COUNT];

    // Logical synchronized offset u relative to each servo's centerPos (phi = 0 is straight forward 正前).
    // Active travel is strictly capped to ±180 deg (uRearRight .. uRearLeft); uLeftLimit/uRightLimit kept for legacy JSON compatibility.
    public double uFront = 0.0;
    public double uRearLeft = 180.0 / RobotConfig.TURRET_FULL_STROKE_DEG;
    public double uRearRight = -180.0 / RobotConfig.TURRET_FULL_STROKE_DEG;
    public double uLeftLimit = 180.0 / RobotConfig.TURRET_FULL_STROKE_DEG;
    public double uRightLimit = -180.0 / RobotConfig.TURRET_FULL_STROKE_DEG;

    private TurretServoConfig() {
        for (int i = 0; i < COUNT; i++) {
            servos[i] = new ServoCalib(RobotConfig.TURRET_SERVOS[i]);
        }
    }

    public static TurretServoConfig defaults() {
        return new TurretServoConfig();
    }

    public TurretServoConfig copy() {
        TurretServoConfig c = new TurretServoConfig();
        c.version = version;
        c.calibrated = calibrated;
        c.step2Done = step2Done;
        c.step3Done = step3Done;
        c.step4Done = step4Done;
        c.uFront = uFront;
        c.uRearLeft = uRearLeft;
        c.uRearRight = uRearRight;
        c.uLeftLimit = uLeftLimit;
        c.uRightLimit = uRightLimit;
        for (int i = 0; i < COUNT; i++) {
            c.servos[i] = servos[i].copy();
        }
        return c;
    }

    public static TurretServoConfig load(CalibrationStore store) {
        if (store == null) return defaults();
        JSONObject doc = store.readJson(CalibrationStore.TURRET_SERVO_CALIB_FILE);
        return doc == null ? defaults() : fromJson(doc);
    }

    public boolean save(CalibrationStore store) {
        if (store == null) return false;
        try {
            return store.writeJson(CalibrationStore.TURRET_SERVO_CALIB_FILE, toJson());
        } catch (JSONException malformed) {
            RobotLog.ww("BioBuzzTurret", "Save %s failed: %s", CalibrationStore.TURRET_SERVO_CALIB_FILE, malformed);
            return false;
        }
    }

    public JSONObject toJson() throws JSONException {
        JSONArray mArr = new JSONArray();
        for (int i = 0; i < COUNT; i++) {
            mArr.put(servos[i].toJson());
        }
        return new JSONObject()
                .put("version", VERSION)
                .put("kind", KIND)
                .put("calibrated", calibrated)
                .put("step2Done", step2Done)
                .put("step3Done", step3Done)
                .put("step4Done", step4Done)
                .put("uFront", uFront)
                .put("uRearLeft", uRearLeft)
                .put("uRearRight", uRearRight)
                .put("uLeftLimit", uLeftLimit)
                .put("uRightLimit", uRightLimit)
                .put("servos", mArr);
    }

    public static TurretServoConfig fromJson(JSONObject doc) {
        TurretServoConfig cfg = defaults();
        if (doc == null) return cfg;
        int ver = doc.optInt("version", 0);
        String kind = doc.optString("kind");
        boolean isV5 = ver >= VERSION && KIND.equals(kind);
        boolean isV4 = ver == 4 && "biobuzz-turret-positional-v4".equals(kind);
        boolean isV3 = ver == 3 && "biobuzz-turret-positional-v3".equals(kind);
        boolean isV2 = ver == 2 && "biobuzz-turret-positional-v2".equals(kind);
        if (!isV5 && !isV4 && !isV3 && !isV2) return cfg;

        cfg.version = VERSION;
        cfg.calibrated = doc.optBoolean("calibrated", false);
        if (isV5 || isV3) {
            cfg.step2Done = doc.optBoolean("step2Done", cfg.calibrated);
            cfg.step3Done = doc.optBoolean("step3Done", cfg.calibrated);
            cfg.step4Done = doc.optBoolean("step4Done", cfg.calibrated);
            cfg.uFront = Maths.clip(finiteOr(doc.optDouble("uFront"), cfg.uFront), -0.15, 0.15);
            cfg.uRearLeft = Maths.clip(finiteOr(doc.optDouble("uRearLeft"), cfg.uRearLeft), 0.10, 0.50);
            cfg.uRearRight = Maths.clip(finiteOr(doc.optDouble("uRearRight"), cfg.uRearRight), -0.50, -0.10);
        } else if (isV4) {
            // User physically mounted turret center forward during v4 calibration: preserve directly without re-running 01.
            cfg.step2Done = doc.optBoolean("step2Done", cfg.calibrated);
            cfg.step3Done = doc.optBoolean("step3Done", cfg.calibrated);
            cfg.step4Done = doc.optBoolean("step4Done", cfg.calibrated);
            cfg.uFront = Maths.clip(finiteOr(doc.optDouble("uRear"), cfg.uFront), -0.15, 0.15);
            cfg.uRearLeft = Maths.clip(finiteOr(doc.optDouble("uFwdLeft"), cfg.uRearLeft), 0.10, 0.50);
            cfg.uRearRight = Maths.clip(finiteOr(doc.optDouble("uFwdRight"), cfg.uRearRight), -0.50, -0.10);
        } else {
            cfg.step2Done = true;
            cfg.step3Done = true;
            cfg.step4Done = cfg.calibrated;
            cfg.uFront = Maths.clip(finiteOr(doc.optDouble("uRear"), cfg.uFront), -0.15, 0.15);
            cfg.uRearLeft = Maths.clip(finiteOr(doc.optDouble("uFwdLeft"), cfg.uRearLeft), 0.10, 0.50);
            cfg.uRearRight = Maths.clip(finiteOr(doc.optDouble("uFwdRight"), cfg.uRearRight), -0.50, -0.10);
        }
        cfg.uLeftLimit = Maths.clip(finiteOr(doc.optDouble("uLeftLimit"), cfg.uLeftLimit), 0.15, 0.55);
        cfg.uRightLimit = Maths.clip(finiteOr(doc.optDouble("uRightLimit"), cfg.uRightLimit), -0.55, -0.15);

        JSONArray mArr = doc.optJSONArray("servos");
        if (mArr != null) {
            for (int i = 0; i < Math.min(COUNT, mArr.length()); i++) {
                JSONObject item = mArr.optJSONObject(i);
                if (item != null) cfg.servos[i] = ServoCalib.fromJson(item, RobotConfig.TURRET_SERVOS[i]);
            }
        }
        return cfg;
    }

    public double posPerRadLeft() {
        return Math.max(1e-4, (uRearLeft - uFront) / Math.PI);
    }

    public double posPerRadRight() {
        return Math.max(1e-4, (uFront - uRearRight) / Math.PI);
    }

    public double phiLeftMaxRad() {
        return Math.PI;
    }

    public double phiRightMinRad() {
        return -Math.PI;
    }

    public double totalSpanRad() {
        return phiLeftMaxRad() - phiRightMinRad();
    }

    /** Piecewise-linear map from mechanical turret angle phi (rad, 0 = straight forward 正前, CCW+) to logical servo delta u. */
    public double phiToLogicalU(double phiRad) {
        if (!Double.isFinite(phiRad)) return uFront;
        double clamped = Maths.clip(phiRad, phiRightMinRad(), phiLeftMaxRad());
        double u = clamped >= 0.0
                ? uFront + clamped * posPerRadLeft()
                : uFront + clamped * posPerRadRight();
        return Maths.clip(u, uRearRight, uRearLeft);
    }

    /** Inverse piecewise-linear map from logical servo delta u to mechanical turret angle phi (rad). */
    public double logicalUToPhi(double u) {
        if (!Double.isFinite(u)) return 0.0;
        double clamped = Maths.clip(u, uRearRight, uRearLeft);
        double phi = clamped >= uFront
                ? (clamped - uFront) / posPerRadLeft()
                : (clamped - uFront) / posPerRadRight();
        return Maths.clip(phi, phiRightMinRad(), phiLeftMaxRad());
    }

    /** Computes [uMin, uMax] intersected across all enabled servos so raw PWM stays within [0.01, 0.99]. */
    public double[] safeLogicalUBounds() {
        double uMin = -0.49;
        double uMax = 0.49;
        boolean any = false;
        for (ServoCalib s : servos) {
            if (s == null || !s.enabled) continue;
            any = true;
            double lo, hi;
            if (s.polarity >= 0) {
                lo = 0.01 - s.centerPos;
                hi = 0.99 - s.centerPos;
            } else {
                lo = s.centerPos - 0.99;
                hi = s.centerPos - 0.01;
            }
            uMin = Math.max(uMin, lo);
            uMax = Math.min(uMax, hi);
        }
        if (!any || uMin >= uMax) return new double[]{-0.45, 0.45};
        return new double[]{uMin, uMax};
    }

    public boolean servosValid() {
        int count = 0;
        for (ServoCalib s : servos) {
            if (s != null && s.enabled && Math.abs(s.polarity) == 1
                    && Double.isFinite(s.centerPos) && s.centerPos >= 0.05 && s.centerPos <= 0.95) {
                count++;
            }
        }
        return count >= 1;
    }

    public boolean landmarksValid() {
        return Maths.finite(uFront, uRearLeft, uRearRight, uLeftLimit, uRightLimit)
                && uRightLimit <= uRearRight + 1e-6
                && uRearRight < uFront - 0.12
                && uFront < uRearLeft - 0.12
                && uRearLeft <= uLeftLimit + 1e-6;
    }

    public boolean isValid() {
        return servosValid() && landmarksValid();
    }

    public double meanBacklashPos() {
        double sum = 0.0;
        int n = 0;
        for (ServoCalib s : servos) {
            if (s != null && s.enabled && Double.isFinite(s.backlashPos)) {
                sum += s.backlashPos;
                n++;
            }
        }
        return n > 0 ? sum / n : 0.0;
    }

    private static double finiteOr(double val, double fallback) {
        return Double.isFinite(val) ? val : fallback;
    }
}
