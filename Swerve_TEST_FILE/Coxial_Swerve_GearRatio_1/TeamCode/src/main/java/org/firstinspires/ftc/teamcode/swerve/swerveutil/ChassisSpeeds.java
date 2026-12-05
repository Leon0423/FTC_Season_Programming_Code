package org.firstinspires.ftc.teamcode.swerve.swerveutil;

public class ChassisSpeeds {
    public final double vxMetersPerSecond;
    public final double vyMetersPerSecond;
    public final double omegaRadiansPerSecond;

    public ChassisSpeeds() {
        this(0.0, 0.0, 0.0);
    }

    public ChassisSpeeds(double vxMetersPerSecond, double vyMetersPerSecond,
                         double omegaRadiansPerSecond) {
        this.vxMetersPerSecond = vxMetersPerSecond;
        this.vyMetersPerSecond = vyMetersPerSecond;
        this.omegaRadiansPerSecond = omegaRadiansPerSecond;
    }

    public static ChassisSpeeds fromFieldRelativeSpeeds(double vxMetersPerSecond,
                                                        double vyMetersPerSecond,
                                                        double omegaRadiansPerSecond,
                                                        Rotation2d robotAngle) {
        // Field-oriented 轉換：搖桿方向以場地為基準，依 IMU heading 轉回機器人座標。
        // 如果按 A 歸零 heading 後方向仍不對，通常要檢查 IMU 安裝方向或搖桿軸正負號。
        double cosA = robotAngle.getCos();
        double sinA = robotAngle.getSin();
        return new ChassisSpeeds(
                vxMetersPerSecond * cosA + vyMetersPerSecond * sinA,
                -vxMetersPerSecond * sinA + vyMetersPerSecond * cosA,
                omegaRadiansPerSecond
        );
    }
}
