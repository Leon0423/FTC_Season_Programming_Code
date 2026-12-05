package org.firstinspires.ftc.teamcode.swerve.swerveutil;

public class Translation2d {
    // 表示一個 2D 位置。這裡主要用來描述每顆 module 相對於機器人中心的位置。
    // x：機器人前後方向，正值代表前方；y：機器人左右方向，正值代表左方。
    private final double x;
    private final double y;

    public Translation2d() {
        this(0.0, 0.0);
    }

    public Translation2d(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }
}
