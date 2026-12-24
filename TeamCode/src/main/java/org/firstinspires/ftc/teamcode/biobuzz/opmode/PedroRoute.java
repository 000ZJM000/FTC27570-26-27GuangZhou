package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import android.content.res.AssetManager;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.paths.interpolator.PiecewiseInterpolator;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** Loads and parses PedroPathing Visualizer JSON route files from APK assets. */
public final class PedroRoute {
    static final String ASSET = "pedro/two-group-route.json";
    static final String WAIT_SHOOT_PARK_ASSET = "pedro/wait-shoot-park-route.json";
    static final String DIRECT_PARK_FAR_ASSET = "pedro/direct-park-far-route.json";
    static final String DIRECT_PARK_NEAR_ASSET = "pedro/direct-park-near-route.json";
    static final String V2_2T4S_ASSET = "pedro/v2-2t4s-route.json";
    public static final String RESET_POINTS_ASSET = "pedro/reset-points.json";
    static final String THREE_T5S_ASSET = "pedro/3t5s-route.json";

    public final Pose start;
    public final List<Leg> legs;
    public final double sourceFieldInches;
    public final double scale;

    private PedroRoute(Pose start, List<Leg> legs, double sourceFieldInches, double scale) {
        this.start = start;
        this.legs = legs;
        this.sourceFieldInches = sourceFieldInches;
        this.scale = scale;
    }

    public static double scaleFactorForSource(double sourceFieldInches) {
        if (!Double.isFinite(sourceFieldInches) || sourceFieldInches <= 1.0) return 1.0;
        return RobotConfig.FIELD_SIZE_INCHES / sourceFieldInches;
    }

    /** PP Visualizer Java export, in the order and with the waits in V2-2T4S.pp.json. */
    static PedroRoute v2Route() {
        V2TwoT4SPaths paths = new V2TwoT4SPaths();
        List<Leg> legs = Arrays.asList(
                new Leg(paths.path1(), "射完吸花园", 0, 0),
                new Leg(paths.path22(), "第2组前往", 0, 0),
                new Leg(paths.path31(), "吸花-1直接射", 0, 0),
                new Leg(paths.path42(), "吸花-2前往", 0, 0),
                new Leg(paths.path5(), "第二组前往", 0, 0),
                new Leg(paths.park(), "park", 0, 0)
        );
        return new PedroRoute(legs.get(0).path.get(0), legs, RobotConfig.FIELD_SIZE_INCHES, 1.0);
    }

    public static PedroRoute load(AssetManager assets) throws IOException, JSONException {
        return load(assets, ASSET);
    }

    public static PedroRoute load(AssetManager assets, String assetPath) throws IOException, JSONException {
        return parse(readProject(assets, assetPath));
    }

    public static Pose loadStart(AssetManager assets) throws IOException, JSONException {
        return load(assets).start;
    }

    private static JSONObject readProject(AssetManager assets, String assetPath) throws IOException, JSONException {
        StringBuilder json = new StringBuilder();
        try (BufferedReader reader = new BufferedReader(new InputStreamReader(assets.open(assetPath), StandardCharsets.UTF_8))) {
            String line;
            while ((line = reader.readLine()) != null) json.append(line);
        }
        return new JSONObject(json.toString());
    }

    static PedroRoute parse(JSONObject project) throws JSONException {
        double sourceFieldIn = detectSourceFieldInches(project);
        double scale = scaleFactorForSource(sourceFieldIn);
        Pose start = point(project.getJSONObject("startPoint"), scale);
        JSONArray lines = project.getJSONArray("lines"), sequence = project.getJSONArray("sequence");
        Map<String, JSONObject> byId = new HashMap<>();
        for (int i = 0; i < lines.length(); i++) {
            JSONObject line = lines.getJSONObject(i);
            byId.put(line.getString("id"), line);
        }
        List<Leg> legs = new ArrayList<>();
        Pose from = start;
        for (int i = 0; i < sequence.length(); i++) {
            JSONObject entry = sequence.getJSONObject(i);
            JSONObject line = byId.get(entry.getString("lineId"));
            if (!"path".equals(entry.getString("kind")) || line == null || !"atomic".equals(line.getString("kind"))) {
                throw new JSONException("不支持的路径段：" + (i + 1));
            }
            long before = line.getLong("waitBeforeMs"), after = line.getLong("waitAfterMs");
            if (before < 0 || after < 0) throw new JSONException("路径等待时间不能为负数");
            Pose end = point(line.getJSONObject("endPoint"), scale);
            String rawName = line.optString("name", "").trim();
            String legName = rawName.isEmpty() ? ("Path " + (i + 1)) : rawName;
            legs.add(new Leg(path(from, end, line, scale), legName, before, after));
            from = end;
        }
        if (legs.isEmpty()) throw new JSONException("路径为空");
        return new PedroRoute(start.withHeading(legs.get(0).path.heading(0)), legs, sourceFieldIn, scale);
    }

    private static double detectSourceFieldInches(JSONObject project) {
        double maxCoord = 0.0;
        JSONArray shapes = project.optJSONArray("shapes");
        if (shapes != null) {
            for (int i = 0; i < shapes.length(); i++) {
                JSONObject shape = shapes.optJSONObject(i);
                if (shape == null) continue;
                JSONArray vertices = shape.optJSONArray("vertices");
                if (vertices == null) continue;
                for (int j = 0; j < vertices.length(); j++) {
                    JSONObject v = vertices.optJSONObject(j);
                    if (v == null) continue;
                    double x = v.optDouble("x", Double.NaN);
                    double y = v.optDouble("y", Double.NaN);
                    if (Double.isFinite(x) && x > maxCoord) maxCoord = x;
                    if (Double.isFinite(y) && y > maxCoord) maxCoord = y;
                }
            }
        }
        if (maxCoord >= 138.0 && maxCoord <= 145.0) {
            return maxCoord;
        }
        return RobotConfig.PP_SOURCE_FIELD_INCHES > 1.0
                ? RobotConfig.PP_SOURCE_FIELD_INCHES : RobotConfig.FIELD_SIZE_INCHES;
    }

    private static Path path(Pose start, Pose end, JSONObject line, double scale) throws JSONException {
        JSONArray controls = line.getJSONArray("controlPoints");
        Path path;
        if (controls.length() == 0) {
            path = new AtomicPath(new Line(start, end));
        } else {
            Pose[] points = new Pose[controls.length() + 2];
            points[0] = start;
            for (int i = 0; i < controls.length(); i++) points[i + 1] = point(controls.getJSONObject(i), scale);
            points[points.length - 1] = end;
            path = new AtomicPath(new BezierCurve(points));
        }
        JSONObject heading = line.getJSONObject("heading");
        switch (heading.getString("type")) {
            case "linear":
                return linearHeading(path, Math.toRadians(heading.getDouble("startDeg")),
                        Math.toRadians(heading.getDouble("endDeg")));
            case "constant":
                return path.constant(Math.toRadians(heading.getDouble("degrees")));
            case "tangential":
                return heading.optBoolean("reverse") ? path.reverseTangent() : path.tangent();
            case "piecewise":
                return piecewiseHeading(path, heading);
            default:
                throw new JSONException("不支持的航向模式：" + heading.getString("type"));
        }
    }

    private static Path piecewiseHeading(Path path, JSONObject heading) throws JSONException {
        JSONObject pwObj = heading.getJSONObject("piecewiseHeading");
        JSONArray segments = pwObj.getJSONArray("segments");
        if (segments.length() == 0) {
            throw new JSONException("piecewiseHeading.segments 不能为空");
        }
        PiecewiseInterpolator piecewise = Interpolator.piecewise();
        double prevEndRad = Math.toRadians(heading.optDouble("startDeg", 0.0));
        for (int i = 0; i < segments.length(); i++) {
            JSONObject seg = segments.getJSONObject(i);
            double endProgress = seg.getDouble("endProgress");
            String type = seg.optString("interpolationType", "linear");
            boolean reversed = seg.optBoolean("reversed", false);
            boolean continuePrev = seg.optBoolean("continueFromPrevious", false);
            JSONObject params = seg.optJSONObject("parameters");
            Interpolator interp;
            switch (type) {
                case "linear": {
                    double startDeg = params != null && params.has("startDeg")
                            ? params.getDouble("startDeg")
                            : heading.optDouble("startDeg", 0.0);
                    double endDeg = params != null && params.has("endDeg")
                            ? params.getDouble("endDeg")
                            : heading.optDouble("endDeg", 0.0);
                    double startRad = continuePrev ? prevEndRad : Math.toRadians(startDeg);
                    double endRad = Math.toRadians(endDeg);
                    interp = Interpolator.linear(startRad, endRad);
                    prevEndRad = endRad;
                    break;
                }
                case "constant": {
                    double deg = params != null && params.has("degrees")
                            ? params.getDouble("degrees")
                            : params != null && params.has("deg")
                            ? params.getDouble("deg")
                            : heading.optDouble("degrees", 0.0);
                    double rad = continuePrev ? prevEndRad : Math.toRadians(deg);
                    interp = Interpolator.constant(rad);
                    prevEndRad = rad;
                    break;
                }
                case "tangential":
                case "tangent":
                    interp = reversed ? Interpolator.tangent.reverse() : Interpolator.tangent;
                    break;
                default:
                    throw new JSONException("不支持的分段航向类型：" + type);
            }
            piecewise.until(endProgress, interp);
        }
        return path.heading(piecewise);
    }

    private static Pose point(JSONObject point, double scale) throws JSONException {
        return new Pose(point.getDouble("x") * scale, point.getDouble("y") * scale);
    }

    private static Path linearHeading(Path path, double start, double end) {
        double turn = Maths.wrap(end - start);
        return path.heading((curve, t) -> start + turn * (1 - curve.remainingDistance(t) / curve.length()));
    }

    public static final class Leg {
        public final Path path;
        public final String name;
        public final long waitBefore, waitAfter;

        Leg(Path path, String name, long waitBefore, long waitAfter) {
            this.path = path;
            this.name = name;
            this.waitBefore = waitBefore;
            this.waitAfter = waitAfter;
        }

        public Path fromMeasuredPose(Pose start, boolean preserveHeading) {
            Pose end = path.endPose();
            Curve curve;
            if (path.curve instanceof BezierCurve) {
                List<Vector2D> points = new ArrayList<>(((BezierCurve) path.curve).getControlPoints());
                points.set(0, start.toVector2D());
                curve = new BezierCurve(points);
            } else {
                curve = new Line(start, end);
            }
            Path rejoined = new AtomicPath(curve);
            if (preserveHeading) {
                // Preserve the exported heading profile, fading out any initial heading error.
                double initialOffset = Maths.wrap(start.heading() - path.heading(0));
                return rejoined.heading((ignored, progress) ->
                        path.heading(path.curve.parameter(progress)) + (1 - progress) * initialOffset);
            }
            return linearHeading(rejoined, start.heading(), end.heading());
        }
    }
}
