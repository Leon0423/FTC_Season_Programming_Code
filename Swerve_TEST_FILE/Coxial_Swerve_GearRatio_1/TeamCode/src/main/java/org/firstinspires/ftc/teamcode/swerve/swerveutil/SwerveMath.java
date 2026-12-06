package org.firstinspires.ftc.teamcode.swerve.swerveutil;

public final class SwerveMath {
    private SwerveMath() {
    }

    /**
     * 百分比 -> 倍率：100% = 1.0、50% = 0.5。超出 0~100 會被夾住，NaN 視為 0（不出力）。
     * 所有「全速的幾 %」都只經過這一行換算。
     */
    public static double percentToScale(double percent) {
        return Double.isFinite(percent) ? clamp(percent, 0.0, 100.0) / 100.0 : 0.0;
    }

    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public static double applyDeadband(double value, double deadband) {
        // 搖桿或角度誤差小於死區時當作 0，避免雜訊造成機器人慢慢動。
        return Math.abs(value) > deadband ? value : 0.0;
    }

    public static double normalizeRadians(double angle) {
        // 將角度包回 [-pi, pi)，方便拿來表示「校正後輪角」。
        double wrapped = Math.IEEEremainder(angle, 2.0 * Math.PI);
        if (wrapped >= Math.PI) {
            wrapped -= 2.0 * Math.PI;
        }
        if (wrapped < -Math.PI) {
            wrapped += 2.0 * Math.PI;
        }
        return wrapped;
    }

    public static double normalizeRadiansZeroToTwoPi(double angle) {
        // 將角度包回 [0, 2pi)，方便表示「原始絕對編碼器角度」。
        double wrapped = angle % (2.0 * Math.PI);
        return wrapped < 0.0 ? wrapped + 2.0 * Math.PI : wrapped;
    }

    public static double angleDifferenceRad(double target, double current) {
        // wrap-aware 最短角度差：178 度到 -178 度會算成 4 度，不會誤判成 356 度。
        // PID 誤差與 analog spike rejection 都必須共用這個函式。
        return Math.atan2(Math.sin(target - current), Math.cos(target - current));
    }
}
