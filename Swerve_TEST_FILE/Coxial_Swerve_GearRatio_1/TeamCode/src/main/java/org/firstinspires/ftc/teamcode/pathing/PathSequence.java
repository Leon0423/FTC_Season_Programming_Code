package org.firstinspires.ftc.teamcode.pathing;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveMath;

/** Mutable builder and immutable-after-build view of a sequence of path segments. */
public class PathSequence {
    private final List<PathSegment> segments = new ArrayList<>();
    private final List<PathEvent> events = new ArrayList<>();
    private double[] cachedSegmentLengths;
    private double cachedTotalLength;

    public PathSequence line(Pose2d start, Pose2d end) {
        segments.add(new LinePathSegment(start, end));
        invalidateLengthCache();
        return this;
    }

    public PathSequence bezier(Pose2d p0, Pose2d p1, Pose2d p2, Pose2d p3) {
        segments.add(new BezierPathSegment(p0, p1, p2, p3));
        invalidateLengthCache();
        return this;
    }

    public PathSequence headingConstant(double heading) {
        lastSegment().setHeadingConstant(heading);
        return this;
    }

    public PathSequence headingLinear(double startHeading, double endHeading) {
        lastSegment().setHeadingLinear(startHeading, endHeading);
        return this;
    }

    public PathSequence headingTangent() {
        lastSegment().setHeadingTangent();
        return this;
    }

    public PathSequence headingReversedTangent() {
        lastSegment().setHeadingReversedTangent();
        return this;
    }

    public PathSequence maxVelocity(double metersPerSecond) {
        lastSegment().setMaxVelocity(metersPerSecond);
        return this;
    }

    public PathSequence endVelocity(double metersPerSecond) {
        lastSegment().setEndVelocity(metersPerSecond);
        return this;
    }

    public PathSequence event(String name, double distanceMeters) {
        events.add(new PathEvent(name, distanceMeters));
        return this;
    }

    public boolean isEmpty() {
        return segments.isEmpty();
    }

    public List<PathSegment> getSegments() {
        return Collections.unmodifiableList(segments);
    }

    public List<PathEvent> getEvents() {
        return Collections.unmodifiableList(events);
    }

    public Pose2d getStartPose() {
        if (segments.isEmpty()) {
            throw new IllegalStateException("Add a line or Bézier segment first");
        }
        // The segment's heading mode, rather than the control point's stored
        // heading field, defines the pose heading used by the follower.
        return segments.get(0).sample(0.0, 0.0).pose;
    }

    public Pose2d getEndPose() {
        ensureLengthCache();
        // A line/Bézier control point may carry a placeholder heading.  Sample
        // the endpoint so constant, linear and tangent heading modes are all
        // reflected in the completion and hold-end checks.
        return lastOrThrow().sample(1.0, cachedTotalLength).pose;
    }

    public double getTotalLengthMeters() {
        ensureLengthCache();
        return cachedTotalLength;
    }

    public PathSample sampleByDistance(double distanceMeters) {
        if (segments.isEmpty()) {
            throw new IllegalStateException("Cannot sample an empty path");
        }
        ensureLengthCache();
        double totalLength = getTotalLengthMeters();
        double remaining = SwerveMath.clamp(distanceMeters, 0.0, totalLength);
        double distanceBefore = 0.0;
        for (int index = 0; index < segments.size(); index++) {
            PathSegment segment = segments.get(index);
            double length = cachedSegmentLengths[index];
            if (remaining <= distanceBefore + length || index == segments.size() - 1) {
                double t = length < 1.0e-9 ? 0.0 : (remaining - distanceBefore) / length;
                return segment.sample(t, remaining);
            }
            distanceBefore += length;
        }
        return segments.get(segments.size() - 1).sample(1.0, totalLength);
    }

    /** Find the closest path point using coarse sampling and local refinement. */
    public PathSample closestSample(Pose2d pose) {
        if (segments.isEmpty()) {
            throw new IllegalStateException("Cannot search an empty path");
        }
        PathSample best = null;
        double bestDistance = Double.POSITIVE_INFINITY;
        ensureLengthCache();
        double distanceBefore = 0.0;
        for (int segmentIndex = 0; segmentIndex < segments.size(); segmentIndex++) {
            PathSegment segment = segments.get(segmentIndex);
            double length = cachedSegmentLengths[segmentIndex];
            double bestT = 0.0;
            for (int i = 0; i <= 60; i++) {
                double t = i / 60.0;
                double distance = pose.distanceTo(segment.positionAt(t));
                if (distance < bestDistance) {
                    bestDistance = distance;
                    bestT = t;
                    best = segment.sample(t, distanceBefore + length * t);
                }
            }
            double step = 1.0 / 60.0;
            for (int iteration = 0; iteration < 3; iteration++) {
                double left = SwerveMath.clamp(bestT - step, 0.0, 1.0);
                double right = SwerveMath.clamp(bestT + step, 0.0, 1.0);
                double leftDistance = pose.distanceTo(segment.positionAt(left));
                double rightDistance = pose.distanceTo(segment.positionAt(right));
                if (leftDistance < bestDistance) {
                    bestDistance = leftDistance;
                    bestT = left;
                    best = segment.sample(bestT, distanceBefore + length * bestT);
                } else if (rightDistance < bestDistance) {
                    bestDistance = rightDistance;
                    bestT = right;
                    best = segment.sample(bestT, distanceBefore + length * bestT);
                }
                step *= 0.5;
            }
            distanceBefore += length;
        }
        return best;
    }

    private PathSegment lastSegment() {
        if (segments.isEmpty()) {
            throw new IllegalStateException("Add a line or Bézier segment first");
        }
        return segments.get(segments.size() - 1);
    }

    private PathSegment lastOrThrow() {
        return lastSegment();
    }

    private void invalidateLengthCache() {
        cachedSegmentLengths = null;
        cachedTotalLength = 0.0;
    }

    private void ensureLengthCache() {
        if (cachedSegmentLengths != null) {
            return;
        }
        cachedSegmentLengths = new double[segments.size()];
        cachedTotalLength = 0.0;
        for (int i = 0; i < segments.size(); i++) {
            cachedSegmentLengths[i] = segments.get(i).approximateLength();
            cachedTotalLength += cachedSegmentLengths[i];
        }
    }
}
