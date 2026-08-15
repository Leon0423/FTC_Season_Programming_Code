package org.firstinspires.ftc.teamcode.swerveutil;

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
