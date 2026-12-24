package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import android.content.res.AssetManager;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.json.JSONException;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * Multi-point TeleOp field-pose reset table loaded from {@code PP/resetPOINT.pp.json}
 * (auto-scaled to 144x144 in), snapped to exact CAD flush wall/prop contact coordinates
 * when within 2.0 in and 25 deg of a known physical landmark.
 */
public final class ResetPoints {
    private static final double PP_SCALE = RobotConfig.FIELD_SIZE_INCHES / 141.5;
    private static final double HALF_W_IN = RobotConfig.CENTER_FROM_LEFT_EDGE_MM / RobotConfig.MM_PER_INCH;
    private static final double REAR_IN = RobotConfig.CENTER_FROM_REAR_EDGE_MM / RobotConfig.MM_PER_INCH;
    private static final double CAD_SNAP_RADIUS_IN = 2.0;
    private static final double CAD_SNAP_HEADING_RAD = Math.toRadians(25.0);
    private static final double MATCH_HEADING_WINDOW_RAD = Math.toRadians(55.0);

    /** Immutable field landmark in unified 144x144 in Driver POV coordinates. */
    public static final class Point {
        public final String name;
        public final double forwardIn;
        public final double rightIn;
        public final double headingRad;
        public final double forwardMm;
        public final double rightMm;

        public Point(String name, double forwardIn, double rightIn, double headingRad) {
            this.name = name;
            this.forwardIn = forwardIn;
            this.rightIn = rightIn;
            this.headingRad = Maths.wrap(headingRad);
            this.forwardMm = forwardIn * RobotConfig.MM_PER_INCH;
            this.rightMm = rightIn * RobotConfig.MM_PER_INCH;
        }
    }

    /** Nearest-landmark lookup result for single-button Y calibration. */
    public static final class Match {
        public final Point point;
        public final double distanceIn;
        public final double headingDiffRad;
        public final boolean withinRadius;

        public Match(Point point, double distanceIn, double headingDiffRad, boolean withinRadius) {
            this.point = point;
            this.distanceIn = distanceIn;
            this.headingDiffRad = headingDiffRad;
            this.withinRadius = withinRadius;
        }
    }

    private final List<Point> points;

    public ResetPoints(List<Point> points) {
        List<Point> copy = (points == null || points.isEmpty()) ? cadDefaults() : new ArrayList<>(points);
        this.points = Collections.unmodifiableList(copy);
    }

    /** Exact physical CAD flush contact landmarks in unified 144x144 in Driver POV. */
    public static List<Point> cadDefaults() {
        return Arrays.asList(
                new Point("左后角",
                        REAR_IN,
                        HALF_W_IN,
                        0.0),
                new Point("右后角",
                        REAR_IN,
                        RobotConfig.FIELD_SIZE_INCHES - HALF_W_IN,
                        0.0),
                new Point("后墙道具左侧",
                        REAR_IN,
                        RobotConfig.FIELD_SIZE_INCHES - (50.35 * PP_SCALE + HALF_W_IN),
                        0.0),
                new Point("左墙道具后侧",
                        43.4 * PP_SCALE - HALF_W_IN,
                        REAR_IN,
                        -Math.PI / 2.0),
                new Point("中心HIVE边缘",
                        46.0 * PP_SCALE - HALF_W_IN,
                        RobotConfig.FIELD_SIZE_INCHES - (91.4 * PP_SCALE - REAR_IN),
                        -Math.PI / 2.0)
        );
    }

    public static ResetPoints defaults() {
        return new ResetPoints(cadDefaults());
    }

    /** Loads reset points from APK assets, automatically scaling to 144x144 in and snapping near CAD landmarks. */
    public static ResetPoints load(AssetManager assets) {
        try {
            PedroRoute route = PedroRoute.load(assets, PedroRoute.RESET_POINTS_ASSET);
            List<Point> raw = new ArrayList<>();
            raw.add(fromPose("校准点1", route.start));
            for (int i = 0; i < route.legs.size(); i++) {
                Pose end = route.legs.get(i).path.endPose();
                raw.add(fromPose("校准点" + (i + 2), end));
            }
            return new ResetPoints(refineWithCadLandmarks(raw));
        } catch (IOException | JSONException | RuntimeException failure) {
            RobotLog.ww("BioBuzzReset", "Using CAD default reset points: %s", failure.toString());
            return defaults();
        }
    }

    private static Point fromPose(String fallbackName, Pose pose) {
        double fwdIn = pose.x();
        double rightIn = RobotConfig.FIELD_SIZE_INCHES - pose.y();
        return new Point(fallbackName, fwdIn, rightIn, pose.heading());
    }

    /**
     * Pure-Java refinement step: snaps any scaled PP point within 2.0 in and 25 deg of a known
     * CAD landmark to exact physical flush coordinates, preserving custom extra points verbatim.
     */
    public static List<Point> refineWithCadLandmarks(List<Point> rawPoints) {
        if (rawPoints == null || rawPoints.isEmpty()) return cadDefaults();
        List<Point> cad = cadDefaults();
        List<Point> refined = new ArrayList<>();
        Set<String> usedCadNames = new HashSet<>();
        for (int i = 0; i < rawPoints.size(); i++) {
            Point raw = rawPoints.get(i);
            if (raw == null || !Maths.finite(raw.forwardIn, raw.rightIn, raw.headingRad)) continue;
            Point snapped = null;
            double bestDist = Double.POSITIVE_INFINITY;
            for (Point landmark : cad) {
                double dist = Math.hypot(raw.forwardIn - landmark.forwardIn, raw.rightIn - landmark.rightIn);
                double hDiff = Math.abs(Maths.wrap(raw.headingRad - landmark.headingRad));
                if (dist <= CAD_SNAP_RADIUS_IN && hDiff <= CAD_SNAP_HEADING_RAD && dist < bestDist) {
                    bestDist = dist;
                    snapped = landmark;
                }
            }
            if (snapped != null) {
                if (usedCadNames.add(snapped.name)) {
                    refined.add(snapped);
                }
            } else {
                String name = (raw.name == null || raw.name.isEmpty()) ? ("校准点" + (i + 1)) : raw.name;
                refined.add(new Point(name, raw.forwardIn, raw.rightIn, raw.headingRad));
            }
        }
        return refined.isEmpty() ? cadDefaults() : refined;
    }

    public List<Point> points() {
        return points;
    }

    public Point primaryCorner() {
        for (Point p : points) {
            if ("左后角".equals(p.name)) return p;
        }
        return points.get(0);
    }

    /**
     * Finds the nearest reset landmark to the robot's current pose.
     * Prefers points within {@code maxRadiusIn} whose heading also matches within 55 deg.
     */
    public Match findNearest(double forwardIn, double rightIn, double headingRad,
                             boolean headingUsable, double maxRadiusIn) {
        if (points.isEmpty() || !Maths.finite(forwardIn, rightIn)) return null;
        double radius = Math.max(1.0, Double.isFinite(maxRadiusIn) ? maxRadiusIn : 20.0);
        boolean checkHeading = headingUsable && Double.isFinite(headingRad);

        // Pass 1: within radius AND heading matches within 55 deg.
        Point bestHeadingPoint = null;
        double bestHeadingScore = Double.POSITIVE_INFINITY;
        double bestHeadingDist = Double.POSITIVE_INFINITY;
        double bestHeadingDiff = Double.NaN;

        // Pass 2: closest point within radius regardless of heading.
        Point bestRadiusPoint = null;
        double bestRadiusDist = Double.POSITIVE_INFINITY;
        double bestRadiusHDiff = Double.NaN;

        // Overall closest (for user guidance when outside radius).
        Point overallPoint = null;
        double overallDist = Double.POSITIVE_INFINITY;
        double overallHDiff = Double.NaN;

        for (Point p : points) {
            double dist = Math.hypot(forwardIn - p.forwardIn, rightIn - p.rightIn);
            double hDiff = checkHeading ? Math.abs(Maths.wrap(headingRad - p.headingRad)) : 0.0;
            if (dist < overallDist) {
                overallDist = dist;
                overallPoint = p;
                overallHDiff = checkHeading ? hDiff : Double.NaN;
            }
            if (dist <= radius) {
                if (dist < bestRadiusDist) {
                    bestRadiusDist = dist;
                    bestRadiusPoint = p;
                    bestRadiusHDiff = checkHeading ? hDiff : Double.NaN;
                }
                if (checkHeading && hDiff <= MATCH_HEADING_WINDOW_RAD) {
                    double score = dist + 2.0 * hDiff;
                    if (score < bestHeadingScore) {
                        bestHeadingScore = score;
                        bestHeadingPoint = p;
                        bestHeadingDist = dist;
                        bestHeadingDiff = hDiff;
                    }
                }
            }
        }

        if (bestHeadingPoint != null) {
            return new Match(bestHeadingPoint, bestHeadingDist, bestHeadingDiff, true);
        }
        if (bestRadiusPoint != null) {
            return new Match(bestRadiusPoint, bestRadiusDist, bestRadiusHDiff, true);
        }
        return new Match(overallPoint, overallDist, overallHDiff, false);
    }
}
