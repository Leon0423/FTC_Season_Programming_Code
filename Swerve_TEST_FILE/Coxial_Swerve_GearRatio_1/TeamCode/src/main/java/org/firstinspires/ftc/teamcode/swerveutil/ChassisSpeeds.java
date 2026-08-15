package org.firstinspires.ftc.teamcode.swerveutil;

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
        double cosA = robotAngle.getCos();
        double sinA = robotAngle.getSin();
        return new ChassisSpeeds(
                vxMetersPerSecond * cosA + vyMetersPerSecond * sinA,
                -vxMetersPerSecond * sinA + vyMetersPerSecond * cosA,
                omegaRadiansPerSecond
        );
    }
}
