package org.firstinspires.ftc.teamcode.state;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;

/**
 * 動態點對點移動 State：執行當下讀取機器人即時位置 follower.pose()，
 * 動態產生路徑前往目標點 pose，可自由選擇 0 / 1 / 2 個貝茲控制點與航向插值方式。
 *
 * 逾時：被擋住、一直走不到時，超過「2 秒 + 用 10 in/s 走完全程的時間」就停車，直接做下一步，
 * 不會讓整個自動卡在這裡；要自己指定時間就加 .timeout(ms)
 */
public class To extends StateObject {
    public enum HeadingMode {
        LINEAR,
        CONSTANT,
        TANGENT,
        REVERSE_TANGENT,
        FACING_POINT
    }

    // 預設逾時（鎖死，不調）：正常走完遠比這快，只有被擋住才會用到
    private static final double TIMEOUT_BASE_MS = 2000.0;
    private static final double TIMEOUT_MS_PER_INCH = 100.0; // = 10 in/s

    private Follower follower;
    private double customTimeoutMs = -1.0; // < 0 = 依路徑長度計算
    private double limitMs;
    private final Pose pose;
    private final Pose ctrl1;
    private final Pose ctrl2;

    private HeadingMode headingMode = HeadingMode.LINEAR;
    private Pose facingTarget = null;

    /** 從當下位置走直線到 pose（無控制點） */
    public To(Pose pose) {
        this.pose = pose;
        this.ctrl1 = null;
        this.ctrl2 = null;
    }

    /** 從當下位置經由 1 個控制點走二次貝茲曲線到 pose */
    public To(Pose ctrlP, Pose pose) {
        this.pose = pose;
        this.ctrl1 = ctrlP;
        this.ctrl2 = null;
    }

    /** 從當下位置經由 2 個控制點走三次貝茲曲線到 pose */
    public To(Pose ctrl1, Pose ctrl2, Pose pose) {
        this.pose = pose;
        this.ctrl1 = ctrl1;
        this.ctrl2 = ctrl2;
    }

    /** 自訂逾時（ms） */
    public To timeout(double timeoutMs) {
        this.customTimeoutMs = Math.max(100.0, timeoutMs);
        return this;
    }

    /** 航向線性插值到目標角度（預設） */
    public To linear() {
        this.headingMode = HeadingMode.LINEAR;
        return this;
    }

    /** 全程保持目標角度 */
    public To constant() {
        this.headingMode = HeadingMode.CONSTANT;
        return this;
    }

    /** 車頭朝向路徑切線方向 */
    public To tangent() {
        this.headingMode = HeadingMode.TANGENT;
        return this;
    }

    /** 車尾朝向路徑切線方向（倒退） */
    public To reverseTangent() {
        this.headingMode = HeadingMode.REVERSE_TANGENT;
        return this;
    }

    /** 全程朝向指定目標點 */
    public To facingPoint(Pose target) {
        this.headingMode = HeadingMode.FACING_POINT;
        this.facingTarget = target;
        return this;
    }

    /** 全程朝向 AimTarget 子系統動態計算的目標（自動依紅藍聯盟與上下側切換 Hive） */
    public To facingAimTarget() {
        this.headingMode = HeadingMode.FACING_POINT;
        this.facingTarget = null;
        return this;
    }

    @Override
    public void Init(double timestamp) {
        follower = Drivetrain.getInstance().getFollower();
        if (follower == null) {
            return;
        }
        Pose currentPose = follower.pose();
        Path path;
        if (ctrl1 == null) {
            path = line(currentPose, pose);
        } else if (ctrl2 == null) {
            path = curve(currentPose, ctrl1, pose);
        } else {
            path = curve(currentPose, ctrl1, ctrl2, pose);
        }

        switch (headingMode) {
            case CONSTANT:
                path = path.constant(pose.heading());
                break;
            case TANGENT:
                path = path.tangent();
                break;
            case REVERSE_TANGENT:
                path = path.reverseTangent();
                break;
            case FACING_POINT: {
                Pose target = (facingTarget != null) ? facingTarget : AimTarget.getInstance().getTargetPose();
                path = (target != null)
                        ? path.facingPoint(target)
                        : path.linear(currentPose.heading(), pose.heading());
                break;
            }
            case LINEAR:
            default:
                path = path.linear(currentPose.heading(), pose.heading());
                break;
        }
        limitMs = (customTimeoutMs >= 0.0)
                ? customTimeoutMs
                : TIMEOUT_BASE_MS + path.curve.length() * TIMEOUT_MS_PER_INCH;
        follower.follow(path);
    }

    @Override
    public void Loop(double timestamp, double deltaTime) {
    }

    @Override
    public boolean IsDone(double timestamp) {
        if (follower == null || !follower.isBusy()) {
            return true;
        }
        if (timestamp - m_startTime < limitMs) {
            return false;
        }
        // * 放棄這一段：先停車，下一步才不會一邊做動作一邊還在推
        // ! follower.stop() 要等下一次 update() 才會停馬達，所以底盤也要直接停
        follower.stop();
        follower.drivetrain.stop();
        return true;
    }
}
