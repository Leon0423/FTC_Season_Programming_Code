package org.firstinspires.ftc.teamcode.swerve.swerveutil;

public class SwerveDriveKinematics {
    private final Translation2d[] moduleLocations;

    public SwerveDriveKinematics(Translation2d... moduleLocations) {
        if (moduleLocations.length < 2) {
            throw new IllegalArgumentException("Swerve drive requires at least two modules");
        }
        this.moduleLocations = moduleLocations;
    }

    public SwerveModuleState[] toSwerveModuleStates(ChassisSpeeds chassisSpeeds) {
        if (chassisSpeeds == null
                || !Double.isFinite(chassisSpeeds.vxMetersPerSecond)
                || !Double.isFinite(chassisSpeeds.vyMetersPerSecond)
                || !Double.isFinite(chassisSpeeds.omegaRadiansPerSecond)) {
            throw new IllegalArgumentException("Chassis speeds must be finite");
        }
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

    /**
     * Reconstruct chassis velocity from measured module states.
     *
     * <p>This is useful for bench tests and future drive-encoder odometry.  It
     * uses the symmetric least-squares solution for the module locations and
     * does not mutate the supplied states.</p>
     */
    public ChassisSpeeds toChassisSpeeds(SwerveModuleState[] moduleStates) {
        if (moduleStates == null || moduleStates.length != moduleLocations.length) {
            throw new IllegalArgumentException("Module state count must match module locations");
        }
        double sumVx = 0.0;
        double sumVy = 0.0;
        double omegaNumerator = 0.0;
        double omegaDenominator = 0.0;
        for (int i = 0; i < moduleStates.length; i++) {
            SwerveModuleState state = moduleStates[i];
            if (state == null || state.angle == null
                    || !Double.isFinite(state.speedMetersPerSecond)
                    || !Double.isFinite(state.angle.getRadians())) {
                throw new IllegalArgumentException("Module state must be finite");
            }
            Translation2d location = moduleLocations[i];
            double wheelVx = state.speedMetersPerSecond * state.angle.getCos();
            double wheelVy = state.speedMetersPerSecond * state.angle.getSin();
            sumVx += wheelVx;
            sumVy += wheelVy;
            omegaNumerator += -location.getY() * wheelVx + location.getX() * wheelVy;
            omegaDenominator += location.getX() * location.getX()
                    + location.getY() * location.getY();
        }
        double omega = omegaDenominator > 1.0e-9
                ? omegaNumerator / omegaDenominator : 0.0;
        double vx = 0.0;
        double vy = 0.0;
        for (int i = 0; i < moduleStates.length; i++) {
            Translation2d location = moduleLocations[i];
            double wheelVx = moduleStates[i].speedMetersPerSecond
                    * moduleStates[i].angle.getCos();
            double wheelVy = moduleStates[i].speedMetersPerSecond
                    * moduleStates[i].angle.getSin();
            vx += wheelVx + omega * location.getY();
            vy += wheelVy - omega * location.getX();
        }
        return new ChassisSpeeds(vx / moduleStates.length, vy / moduleStates.length, omega);
    }

    public static void normalizeWheelSpeeds(SwerveModuleState[] moduleStates,
                                            double attainableMaxSpeedMetersPerSecond) {
        if (moduleStates == null || moduleStates.length == 0
                || !Double.isFinite(attainableMaxSpeedMetersPerSecond)
                || attainableMaxSpeedMetersPerSecond <= 0.0) {
            throw new IllegalArgumentException("Attainable wheel speed must be finite and positive");
        }
        // 如果混合平移+旋轉後有輪子超過最大速度，四顆一起等比例縮小，保持方向比例不變。
        double realMax = 0.0;
        for (SwerveModuleState state : moduleStates) {
            if (state == null || state.angle == null
                    || !Double.isFinite(state.speedMetersPerSecond)
                    || !Double.isFinite(state.angle.getRadians())) {
                throw new IllegalArgumentException("Module state must be finite");
            }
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
