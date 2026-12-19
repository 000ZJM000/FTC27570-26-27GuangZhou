package org.firstinspires.ftc.teamcode.biobuzz.config;

import android.content.Context;
import android.content.res.AssetManager;
import android.os.Environment;
import android.system.ErrnoException;
import android.system.Os;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.Iterator;
import java.util.LinkedHashSet;
import java.util.Set;

/** Calibration and shot-model JSON persistence with APK bundled asset fallback. */
public final class CalibrationStore {
    public static final String FLYWHEEL_DIRECTIONS = "flywheel_directions_v1";
    public static final String FLYWHEEL_ENCODERS = "flywheel_encoders_v1";
    public static final String FLYWHEEL_SCALE = "flywheel_scale";
    public static final String FLYWHEEL_MODEL = "flywheel_model";
    public static final String FLYWHEEL_VOLTAGE_MODEL = "flywheel_voltage_curve";
    public static final String FLYWHEEL_FULL_POWER_MODEL = "flywheel_model_full_power_v1";
    public static final String FLYWHEEL_PID = "flywheel_pid";
    public static final String FLYWHEEL_VOLTAGE_PID = "flywheel_12v_hybrid_pid_v1";
    public static final String TURN_LINEARITY = "drive_turn_linearity_v1";
    public static final String TURRET_SERVO_CALIB_FILE = "turret_servo_calib.json";

    private static final String CALIBRATION = "calibration.json";
    private static final Object LOCK = new Object();
    private final File directory;
    private final AssetManager assets;
    private JSONObject data;

    public CalibrationStore(Context context) {
        assets = context.getAssets();
        File shared = new File(Environment.getExternalStorageDirectory(), "FIRST/biobuzz");
        directory = (shared.isDirectory() || shared.mkdirs()) && shared.canWrite()
                ? shared : new File(context.getFilesDir(), "biobuzz");
        synchronized (LOCK) {
            data = readCalibration();
            if (data != null) return;
            data = new JSONObject();
            JSONObject values = new JSONObject();
            try {
                data.put("version", 1).put("values", values);
                if (!new File(directory, CALIBRATION).exists()) writeJson(CALIBRATION, data);
            } catch (JSONException malformed) {
                throw new IllegalStateException(malformed);
            }
        }
    }

    public File directory() { return directory; }

    private JSONObject readCalibration() {
        JSONObject document = readLocalJson(CALIBRATION);
        return document != null && document.optInt("version") == 1
                && document.optJSONObject("values") != null ? document : null;
    }

    public JSONObject readJson(String name) {
        JSONObject local = readLocalJson(name);
        return local != null ? local : readBundledAssetJson(name);
    }

    public JSONObject readLocalJson(String name) {
        File source = new File(directory, name);
        if (source.length() > 4_000_000) return null;
        try (FileInputStream stream = new FileInputStream(source)) {
            return parseJsonStream(stream);
        } catch (java.io.FileNotFoundException absent) {
            return null;
        } catch (IOException | JSONException unavailable) {
            RobotLog.ww("BioBuzzCalibration", "%s: %s", name, unavailable.toString());
            return null;
        }
    }

    public JSONObject readBundledAssetJson(String name) {
        try (InputStream stream = assets.open("biobuzz/" + name)) {
            return parseJsonStream(stream);
        } catch (java.io.FileNotFoundException absent) {
            return null;
        } catch (IOException | JSONException unavailable) {
            RobotLog.ww("BioBuzzCalibration", "asset biobuzz/%s: %s", name, unavailable.toString());
            return null;
        }
    }

    private static JSONObject parseJsonStream(InputStream stream) throws IOException, JSONException {
        try (ByteArrayOutputStream output = new ByteArrayOutputStream()) {
            byte[] buffer = new byte[8192];
            int count;
            while ((count = stream.read(buffer)) != -1) {
                if (output.size() + count > 4_000_000) return null;
                output.write(buffer, 0, count);
            }
            return new JSONObject(new String(output.toByteArray(), StandardCharsets.UTF_8));
        }
    }

    public boolean writeJson(String name, JSONObject document) {
        synchronized (LOCK) {
            if (!directory.isDirectory() && !directory.mkdirs()) return false;
            File temporary = null;
            try {
                temporary = File.createTempFile(name + ".", ".tmp", directory);
                try (FileOutputStream stream = new FileOutputStream(temporary)) {
                    stream.write(document.toString(2).getBytes(StandardCharsets.UTF_8));
                    stream.getFD().sync();
                }
                Os.rename(temporary.getPath(), new File(directory, name).getPath());
                return true;
            } catch (IOException | JSONException | ErrnoException unavailable) {
                RobotLog.ww("BioBuzzCalibration", "%s: %s", name, unavailable.toString());
                return false;
            } finally {
                if (temporary != null && temporary.exists()) temporary.delete();
            }
        }
    }

    public double[] read(String key, double... fallback) {
        return readRecords(key, fallback.length, fallback.length, fallback.length, fallback);
    }

    public double[] readExact(String key, int count) {
        return readRecords(key, count, count, count, null);
    }

    public double[] readHistory(String key, int stride, int rows) {
        return readRecords(key, 0, stride * rows, stride, new double[0]);
    }

    private double[] readRecords(String key, int min, int max, int stride, double[] fallback) {
        JSONArray record = data.optJSONObject("values").optJSONArray(key);
        if (record == null || stride <= 0 || record.length() < min || record.length() > max
                || record.length() % stride != 0) return fallback;
        double[] values = new double[record.length()];
        for (int i = 0; i < values.length; i++) values[i] = record.optDouble(i);
        return Maths.finite(values) ? values : fallback;
    }

    public boolean save(String key, double... values) { return save(key, values, null, null); }

    public boolean saveShot(String key, double[] values, String id, double battery, double pitch) {
        return save(key, values, "shot_meta_" + id, new double[]{battery, pitch});
    }

    private boolean save(String key, double[] values, String extra, double[] extraValues) {
        if (!Maths.finite(values) || extraValues != null && !Maths.finite(extraValues)) return false;
        if (FLYWHEEL_DIRECTIONS.equals(key)
                && (values.length != 2 || Math.abs(values[0]) != 1 || Math.abs(values[1]) != 1)) return false;
        if (FLYWHEEL_ENCODERS.equals(key)
                && (values.length != 3 || (values[0] != 7 && values[0] != 8)
                || (values[1] != 7 && values[1] != 8)
                || (values[2] != 0 && values[2] != 1))) return false;
        synchronized (LOCK) {
            try {
                JSONObject latest = readCalibration();
                if (latest != null) data = latest;
                JSONObject changed = new JSONObject(data.toString());
                JSONObject records = changed.getJSONObject("values");
                if (extra != null) records.put(extra, array(extraValues));
                records.put(key, array(values));
                if (!writeJson(CALIBRATION, changed)) return false;
                data = changed;
                return true;
            } catch (JSONException malformed) {
                RobotLog.ww("BioBuzzCalibration", "%s: %s", key, malformed.toString());
                return false;
            }
        }
    }

    static JSONArray array(double[] values) throws JSONException {
        JSONArray array = new JSONArray();
        for (double value : values) array.put(value);
        return array;
    }

    public boolean has(String key) { return data.optJSONObject("values").has(key); }

    public boolean clearLegacyShotPoints() {
        synchronized (LOCK) {
            try {
                JSONObject latest = readCalibration();
                JSONObject changed = new JSONObject((latest != null ? latest : data).toString());
                JSONObject records = changed.getJSONObject("values");
                records.remove("shot_vector_refinements_left_v1");
                records.remove("shot_vector_refinements_right_v1");
                if (!writeJson(CALIBRATION, changed)) return false;
                data = changed;
                return true;
            } catch (JSONException malformed) {
                return false;
            }
        }
    }

    public boolean hasJsonFile(String name) {
        return new File(directory, name).isFile();
    }

    public boolean deleteJsonFile(String name) {
        synchronized (LOCK) {
            File target = new File(directory, name);
            return !target.exists() || target.delete();
        }
    }

    public boolean deleteShotFiles() {
        synchronized (LOCK) {
            boolean recordsDeleted = deleteJsonFile("shot_records.json");
            boolean modelDeleted = deleteJsonFile("shot_model.json");
            return recordsDeleted && modelDeleted;
        }
    }

    public boolean clearAllShotData() {
        synchronized (LOCK) {
            try {
                JSONObject latest = readCalibration();
                JSONObject changed = new JSONObject((latest != null ? latest : data).toString());
                JSONObject records = changed.getJSONObject("values");
                records.remove("shot_vector_field_left_v1");
                records.remove("shot_vector_field_right_v1");
                records.remove("shot_vector_refinements_left_v1");
                records.remove("shot_vector_refinements_right_v1");
                records.remove("shot_vector_refinements_left_v2");
                records.remove("shot_vector_refinements_right_v2");
                Iterator<String> keys = records.keys();
                Set<String> metaKeys = new LinkedHashSet<>();
                while (keys.hasNext()) {
                    String key = keys.next();
                    if (key.startsWith("shot_meta_")) metaKeys.add(key);
                }
                for (String key : metaKeys) records.remove(key);
                if (!writeJson(CALIBRATION, changed)) return false;
                data = changed;
                return deleteShotFiles();
            } catch (JSONException malformed) {
                return false;
            }
        }
    }
}
