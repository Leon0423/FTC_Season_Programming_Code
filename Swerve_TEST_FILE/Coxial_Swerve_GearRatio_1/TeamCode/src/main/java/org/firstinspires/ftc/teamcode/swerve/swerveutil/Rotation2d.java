package org.firstinspires.ftc.teamcode.swerve.swerveutil;

public class Rotation2d {
    // 簡化版的 WPILib Rotation2d。
    // 這個專案內部角度一律用 radians 儲存，顯示 telemetry 時才轉成 degrees。
    private final double radians;

    public Rotation2d() {
        this(0.0);
    }

    public Rotation2d(double radians) {
        // 建立物件時就 normalize，避免角度越加越大造成比較困難。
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
        // kinematics 與 field-oriented 座標轉換會用到 cos/sin。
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
