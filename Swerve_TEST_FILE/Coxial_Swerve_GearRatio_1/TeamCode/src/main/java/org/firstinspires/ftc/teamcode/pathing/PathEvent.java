package org.firstinspires.ftc.teamcode.pathing;

/** Named mechanism event triggered after the follower passes a path distance. */
public final class PathEvent {
    private final String name;
    private final double distanceMeters;

    public PathEvent(String name, double distanceMeters) {
        if (name == null || name.trim().isEmpty()) {
            throw new IllegalArgumentException("Path event name is required");
        }
        if (!Double.isFinite(distanceMeters) || distanceMeters < 0.0) {
            throw new IllegalArgumentException("Path event distance must be finite and non-negative");
        }
        this.name = name.trim();
        this.distanceMeters = distanceMeters;
    }

    public String getName() {
        return name;
    }

    public double getDistanceMeters() {
        return distanceMeters;
    }
}
