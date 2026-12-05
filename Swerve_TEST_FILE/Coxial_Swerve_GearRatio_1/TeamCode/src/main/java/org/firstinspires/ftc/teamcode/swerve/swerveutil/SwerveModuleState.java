package org.firstinspires.ftc.teamcode.swerve.swerveutil;

public class SwerveModuleState {
    public double speedMetersPerSecond;
    public Rotation2d angle;

    public SwerveModuleState() {
        this(0.0, new Rotation2d());
    }

    public SwerveModuleState(double speedMetersPerSecond, Rotation2d angle) {
        this.speedMetersPerSecond = speedMetersPerSecond;
        this.angle = angle;
    }

    public static SwerveModuleState optimize(SwerveModuleState desiredState, Rotation2d currentAngle) {
        // 最短路徑最佳化：如果目標角度需要轉超過 90 度，就把輪角翻 180 度並反轉 drive。
        // 這樣 module 不用大幅度轉向，反應會快很多。
        double delta = SwerveMath.angleDifferenceRad(
                desiredState.angle.getRadians(), currentAngle.getRadians());
        if (Math.abs(delta) > Math.PI / 2.0) {
            return new SwerveModuleState(
                    -desiredState.speedMetersPerSecond,
                    Rotation2d.fromRadians(desiredState.angle.getRadians() + Math.PI)
            );
        }
        return new SwerveModuleState(desiredState.speedMetersPerSecond, desiredState.angle);
    }

    @Override
    public String toString() {
        return String.format("speed=%.3f mps angle=%s", speedMetersPerSecond, angle);
    }
}
