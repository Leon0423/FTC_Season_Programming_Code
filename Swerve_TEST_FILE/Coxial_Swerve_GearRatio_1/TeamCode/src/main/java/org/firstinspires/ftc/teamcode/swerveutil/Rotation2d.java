package org.firstinspires.ftc.teamcode.swerveutil;

public class Rotation2d {
    private final double radians;

    public Rotation2d() {
        this(0.0);
    }

    public Rotation2d(double radians) {
        this.radians = SwerveMath.normalizeRadians(radians);
    }

    public static Rotation2d fromRadians(double radians) {
        return new Rotation2d(radians);
    }

    public static Rotation2d fromDegrees(double degrees) {
        return new Rotation2d(Math.toRadians(degrees));
    }

    public double getRadians() {
        return radians;
    }

    public double getDegrees() {
        return Math.toDegrees(radians);
    }

    public double getCos() {
        return Math.cos(radians);
    }

    public double getSin() {
        return Math.sin(radians);
    }

    @Override
    public String toString() {
        return String.format("%.1f deg", getDegrees());
    }
}
