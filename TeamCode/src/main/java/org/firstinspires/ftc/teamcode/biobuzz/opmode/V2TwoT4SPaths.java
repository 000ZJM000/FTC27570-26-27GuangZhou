package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/** Java route exported by Pedro Pathing Visualizer from PP/V2-2T4S.pp.json. */
public final class V2TwoT4SPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56.2522, 7.1172, 180);
    private final Pose point1 = poseFactory.of(20.562, 7.1199, 180);
    private final Pose point22 = poseFactory.of(58.0513, 129.4668, 90);
    private final Pose point22Control1 = poseFactory.of(46.4385, 43.0206, 0);
    private final Pose point22Control2 = poseFactory.of(14.1138, 109.416, 0);
    private final Pose point22Segment1Start = poseFactory.of(58.0513, 129.4668, 180);
    private final Pose point22Segment1End = poseFactory.of(58.0513, 129.4668, 180);
    private final Pose point22Segment2Start = poseFactory.of(58.0513, 129.4668, 180);
    private final Pose point22Segment2End = poseFactory.of(58.0513, 129.4668, 90);
    private final Pose point31Start = poseFactory.of(58.0513, 129.4668, 90);
    private final Pose point31 = poseFactory.of(46.8269, 124.0148, 90);
    private final Pose point31Control1 = poseFactory.of(58.118, 113.6183, 0);
    private final Pose point31Control2 = poseFactory.of(44.3417, 107.7085, 0);
    private final Pose point42Start = poseFactory.of(46.8269, 124.0148, 90);
    private final Pose point42 = poseFactory.of(19.9236, 46.9163, 180);
    private final Pose point42Control1 = poseFactory.of(47.5101, 103.4254, 0);
    private final Pose point42Control2 = poseFactory.of(21.3391, 120.8967, 0);
    private final Pose point42Control3 = poseFactory.of(44.5721, 42.8829, 0);
    private final Pose point5Start = poseFactory.of(19.9236, 46.9163, 180);
    private final Pose point5 = poseFactory.of(58.0567, 128.8406, 180);
    private final Pose point5Control1 = poseFactory.of(34.5304, 42.3451, 0);
    private final Pose point5Control2 = poseFactory.of(30.0449, 64.9971, 0);
    private final Pose point5Control3 = poseFactory.of(30.195, 122.7632, 0);
    private final Pose park = poseFactory.of(8.4085, 123.5971, 0);
    private final Pose parkControl1 = poseFactory.of(8.8375, 129.9022, 0);
    private final Pose parkSegment1Start = poseFactory.of(8.4085, 123.5971, 180);
    private final Pose parkSegment1End = poseFactory.of(8.4085, 123.5971, 180);
    private final Pose parkSegment2Start = poseFactory.of(8.4085, 123.5971, 180);
    private final Pose parkSegment2End = poseFactory.of(8.4085, 123.5971, 0);

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path22() {
        return Paths.curve(point1, point22Control1, point22Control2, point22)
                .heading(Interpolator.piecewise()
                        .until(0.2, Interpolator.linear(point22Segment1Start, point22Segment1End))
                        .until(1, Interpolator.linear(point22Segment2Start, point22Segment2End)));
    }

    public Path path31() {
        return Paths.curve(point31Start, point31Control1, point31Control2, point31).linear(point31Start, point31);
    }

    public Path path42() {
        return Paths.curve(point42Start, point42Control1, point42Control2, point42Control3, point42).linear(point42Start, point42);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5Control2, point5Control3, point5).linear(point5Start, point5);
    }

    public Path park() {
        return Paths.curve(point5, parkControl1, park)
                .heading(Interpolator.piecewise()
                        .until(0.2, Interpolator.linear(parkSegment1Start, parkSegment1End))
                        .until(1, Interpolator.linear(parkSegment2Start, parkSegment2End)));
    }
}
