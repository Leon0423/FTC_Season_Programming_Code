package org.firstinspires.ftc.teamcode.swerveutil;

public class Translation2d {
    private final double x;
    private final double y;

    public Translation2d() {
        this(0.0, 0.0);
    }

    public Translation2d(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }
}
