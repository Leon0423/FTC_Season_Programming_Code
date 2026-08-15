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
        // 反運動學：把底盤想要的 x/y 平移與旋轉速度，換成每顆輪子的速度與角度。
        // moduleLocations 的順序必須跟 SwerveSubsystem 的 FL, FR, BL, BR 完全一致。
        SwerveModuleState[] states = new SwerveModuleState[moduleLocations.length];
        for (int i = 0; i < moduleLocations.length; i++) {
            Translation2d location = moduleLocations[i];
            // 旋轉時，離中心越遠的輪子會得到不同方向的切線速度。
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
        // 如果混合平移+旋轉後有輪子超過最大速度，四顆一起等比例縮小，保持方向比例不變。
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
