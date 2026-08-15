package org.firstinspires.ftc.teamcode.swerveutil;

public class SwerveDriveKinematics {
    private final Translation2d[] moduleLocations;

    public SwerveDriveKinematics(Translation2d... moduleLocations) {
        if (moduleLocations.length < 2) {
            throw new IllegalArgumentException("Swerve drive requires at least two modules");
        }
        this.moduleLocations = moduleLocations;
    }

    public SwerveModuleState[] toSwerveModuleStates(ChassisSpeeds chassisSpeeds) {
        SwerveModuleState[] states = new SwerveModuleState[moduleLocations.length];
        for (int i = 0; i < moduleLocations.length; i++) {
            Translation2d location = moduleLocations[i];
            double wheelVx = chassisSpeeds.vxMetersPerSecond
                    - chassisSpeeds.omegaRadiansPerSecond * location.getY();
            double wheelVy = chassisSpeeds.vyMetersPerSecond
                    + chassisSpeeds.omegaRadiansPerSecond * location.getX();
            states[i] = new SwerveModuleState(
                    Math.hypot(wheelVx, wheelVy),
                    Rotation2d.fromRadians(Math.atan2(wheelVy, wheelVx))
            );
        }
        return states;
    }

    public static void normalizeWheelSpeeds(SwerveModuleState[] moduleStates,
                                            double attainableMaxSpeedMetersPerSecond) {
        double realMax = 0.0;
        for (SwerveModuleState state : moduleStates) {
            realMax = Math.max(realMax, Math.abs(state.speedMetersPerSecond));
        }
        if (realMax > attainableMaxSpeedMetersPerSecond) {
            for (SwerveModuleState state : moduleStates) {
                state.speedMetersPerSecond =
                        state.speedMetersPerSecond / realMax * attainableMaxSpeedMetersPerSecond;
            }
        }
    }
}
