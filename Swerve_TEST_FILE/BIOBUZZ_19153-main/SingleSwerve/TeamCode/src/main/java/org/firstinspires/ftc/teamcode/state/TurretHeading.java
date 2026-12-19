package org.firstinspires.ftc.teamcode.state;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

/**
 * 設定 Turret（砲塔）朝向 State：
 * - ROBOT_RELATIVE：相對於車身角度（0° = 車頭正前方，逆時針為正）
 * - FIELD_RELATIVE：相對於場地絕對方向（自動扣掉車身旋轉）
 * - AIM_POINT：持續瞄準場地上的指定座標點 (x, y)（含砲塔偏移補償）
 * - AUTO_AIM：恢復由 AimTarget 自動追蹤目標
 *
 * 預設下達目標後立即完成（非阻塞）；若需等待砲塔轉到位再進行下一步，可呼叫 .waitUntilReached(toleranceDeg)。
 */
public class TurretHeading extends StateObject {
    private static final double DEFAULT_TOLERANCE_DEG = 3.0;
    private static final double DEFAULT_WAIT_TIMEOUT_MS = 1500.0;

    private final Turret.TargetMode mode;
    private final double angleDeg;
    private final double targetPointX;
    private final double targetPointY;
    private boolean waitUntilReached = false;
    private double toleranceDeg = DEFAULT_TOLERANCE_DEG;

    /** 設定砲塔朝向（相對於車身角度，deg，立即完成） */
    public TurretHeading(double angleDeg) {
        this(Turret.TargetMode.ROBOT_RELATIVE, angleDeg, 0.0, 0.0);
    }

    /** 設定砲塔朝向（deg）；fieldRelative=true 為場地絕對朝向，false 為車身相對朝向 */
    public TurretHeading(double angleDeg, boolean fieldRelative) {
        this(fieldRelative ? Turret.TargetMode.FIELD_RELATIVE : Turret.TargetMode.ROBOT_RELATIVE, angleDeg, 0.0, 0.0);
    }

    /** 設定砲塔持續瞄準場地指定座標 (targetX, targetY)（單位：in） */
    public TurretHeading(double targetX, double targetY) {
        this(Turret.TargetMode.AIM_POINT, 0.0, targetX, targetY);
    }

    /** 設定砲塔持續瞄準指定 Pose 座標點 */
    public TurretHeading(Pose targetPoint) {
        this(Turret.TargetMode.AIM_POINT, 0.0,
                targetPoint != null ? targetPoint.x() : 0.0,
                targetPoint != null ? targetPoint.y() : 0.0);
    }

    /** 指定模式與角度（deg） */
    public TurretHeading(Turret.TargetMode mode, double angleDeg) {
        this(mode, angleDeg, 0.0, 0.0);
    }

    private TurretHeading(Turret.TargetMode mode, double angleDeg, double targetPointX, double targetPointY) {
        this.mode = (mode != null) ? mode : Turret.TargetMode.AUTO_AIM;
        this.angleDeg = angleDeg;
        this.targetPointX = targetPointX;
        this.targetPointY = targetPointY;
    }

    /** 恢復由 AimTarget 自動瞄準目標 */
    public static TurretHeading autoAim() {
        return new TurretHeading(Turret.TargetMode.AUTO_AIM, 0.0);
    }

    /** 設定車身相對朝向（deg，0° = 車頭正前方） */
    public static TurretHeading robotAngle(double angleDeg) {
        return new TurretHeading(Turret.TargetMode.ROBOT_RELATIVE, angleDeg);
    }

    /** 設定場地絕對朝向（deg，自動補償車身旋轉） */
    public static TurretHeading fieldAngle(double fieldAngleDeg) {
        return new TurretHeading(Turret.TargetMode.FIELD_RELATIVE, fieldAngleDeg);
    }

    /** 設定持續瞄準場地指定座標 (x, y)（單位：in） */
    public static TurretHeading aimPoint(double targetX, double targetY) {
        return new TurretHeading(targetX, targetY);
    }

    /** 設定持續瞄準指定 Pose 座標點 */
    public static TurretHeading aimPoint(Pose targetPoint) {
        return new TurretHeading(targetPoint);
    }

    /** 等待砲塔轉到誤差範圍內才結束此 State（預設逾時 1500 ms） */
    public TurretHeading waitUntilReached(double toleranceDeg) {
        return waitUntilReached(toleranceDeg, DEFAULT_WAIT_TIMEOUT_MS);
    }

    /** 等待砲塔轉到誤差範圍內才結束此 State，並自訂逾時時間（ms） */
    public TurretHeading waitUntilReached(double toleranceDeg, double timeoutMs) {
        this.waitUntilReached = true;
        this.toleranceDeg = Math.max(0.5, Math.abs(toleranceDeg));
        this.timeoutMsec = Math.max(100.0, timeoutMs);
        this.isNormalTimeout = true;
        return this;
    }

    @Override
    public void Init(double timestamp) {
        Turret turret = Turret.getInstance();
        if (mode == Turret.TargetMode.AUTO_AIM) {
            turret.setAutoAim();
        } else if (mode == Turret.TargetMode.AIM_POINT) {
            turret.setTargetPoint(targetPointX, targetPointY);
        } else {
            turret.setTargetMode(mode, angleDeg);
        }
    }

    @Override
    public void Loop(double timestamp, double deltaTime) {
    }

    @Override
    public boolean IsDone(double timestamp) {
        if (!waitUntilReached) {
            return true;
        }
        return timestamp > m_startTime && Turret.getInstance().isAtTarget(toleranceDeg);
    }
}
