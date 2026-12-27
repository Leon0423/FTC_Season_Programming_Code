package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.ServoRange;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;

/**
 * 砲台輸出（SERVO 型）：角度 → 位置型伺服的 position
 *
 * 由 Turret 建立與呼叫，不要自己 new；內部一律 rad，0 = 車頭正前方，逆時針為正
 *
 * * 正前方與左右兩端是量出來的三個點，中間用直線內插
 * * 目標在轉不到的地方：停在最近的一端等
 * ! 伺服不會回報角度：angleRad() 是用「轉完全程要幾秒」推算的，被卡住時看不出來
 * ! 兩端還沒量（NaN）或數字不合理時，完全不送指令
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 生命週期
 *   4. 輸出
 *   5. 內部計算
 */
final class ServoTurretDrive implements Turret.Drive {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 小參數（鎖死，不調）
    private static final double kPositionWriteTolerance = 0.001;       // 變化比這小就不重送指令
    private static final double kStayRad = Math.toRadians(10.0);       // 停在一端時，另一端要近這麼多才換過去

    // 1-2 換算好的常數（deg → rad 只在這裡做一次）
    private final TurretConfig config;
    private final ServoRange range;
    private final double leftRad, rightRad;       // 左端為正、右端為負
    private final double speedRadPerSec;

    // 1-3 狀態
    private Servo servo;                          // 找不到、或兩端還沒量時是 null
    private double writtenPosition = Double.NaN;  // NaN = 還沒寫過
    private double goalRad = Double.NaN;          // 上次寫進伺服的角度
    private double estimatedRad = Double.NaN;     // 推算現在轉到哪裡
    private long lastNanos;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    ServoTurretDrive(TurretConfig config) {
        this.config = config;
        range = config.servo;
        leftRad = Math.toRadians(range.leftDeg);
        rightRad = Math.toRadians(range.rightDeg);
        speedRadPerSec = (leftRad - rightRad) / range.sweepSec;
    }

    // =====================================================================
    // 3. 生命週期
    // =====================================================================

    @Override
    public void init(OpObject host) {
        // * 這裡只找硬體、不動作：INIT 時機器不能動
        writtenPosition = goalRad = estimatedRad = Double.NaN;
        servo = null;
        String problem = range.problem();
        if (!problem.isEmpty()) {
            host.reportHardwareWarning("Turret", config.name + "不會動：" + problem + "（見 TurretConstants 5-2）");
            return;
        }
        servo = host.hardwareMap.tryGet(Servo.class, config.servoName);
        if (servo == null) {
            host.reportHardwareWarning("Turret", "找不到伺服 \"" + config.servoName + "\"，已略過");
        }
    }

    @Override
    public void start() {
    }

    /** 位置型伺服沒有「停止出力」，停在最後的位置 */
    @Override
    public void stop() {
    }

    @Override
    public boolean isConnected() {
        return servo != null;
    }

    /** 推算的目前角度 (rad)；還沒下過命令時是 NaN */
    @Override
    public double angleRad() {
        return estimatedRad;
    }

    // =====================================================================
    // 4. 輸出
    // =====================================================================

    @Override
    public void loop(boolean hasTarget, double targetRad, double targetRateRadPerSec) {
        if (servo == null) return;

        // 4-1 推算轉到哪了：用固定速度往上次命令的角度靠近
        long now = SwerveModule.nanoClock.getAsLong();
        double stepRad = speedRadPerSec * (now - lastNanos) / 1e9;
        lastNanos = now;
        if (!Double.isNaN(goalRad)) {
            estimatedRad += SwerveMath.clamp(goalRad - estimatedRad, -stepRad, stepRad);
        }

        // 4-2 沒有目標 → 停在最後的位置；變化太小 → 不重送，省下通訊時間
        if (!hasTarget) return;
        double wantedRad = resolveGoal(targetRad);
        double position = toPosition(wantedRad);
        // * NaN（還沒寫過）比較結果是 false，所以第一次一定會寫
        if (Math.abs(position - writtenPosition) <= kPositionWriteTolerance) return;
        servo.setPosition(position);
        // * 第一次下命令時不知道砲台在哪：當作在最遠的一端，寧可多等也不要太早射
        if (Double.isNaN(goalRad)) estimatedRad = wantedRad - rightRad > leftRad - wantedRad ? rightRad : leftRad;
        writtenPosition = position;
        goalRad = wantedRad;
    }

    // =====================================================================
    // 5. 內部計算
    // =====================================================================

    /**
     * 目標角度 → 兩端之間真正要去的角度；同一個方向多轉一圈、少轉一圈也算到（-170° = 190°）
     *   有多個可以用 → 選離目前位置最近的，才不會在邊界來回跳
     *   都轉不到     → 停在最近的一端
     */
    private double resolveGoal(double targetRad) {
        double nowRad = Double.isNaN(goalRad) ? 0.0 : goalRad;
        double best = nowRad;
        double bestCost = Double.POSITIVE_INFINITY;
        for (int turn = -1; turn <= 1; turn++) {
            double angleRad = targetRad + turn * 2.0 * Math.PI;
            double clippedRad = SwerveMath.clamp(angleRad, rightRad, leftRad);
            double missRad = Math.abs(angleRad - clippedRad);
            // * 轉不到的加 1000，只有全部都轉不到時才會被選到
            double cost = missRad == 0.0 ? Math.abs(angleRad - nowRad) : 1000.0 + missRad;
            // * 目標剛好在兩端的正中間時，一點點雜訊就會換邊、整座來回甩：已經停著的那一端優先
            if (missRad > 0.0 && Math.abs(clippedRad - goalRad) < kStayRad) cost -= kStayRad;
            if (cost < bestCost) {
                bestCost = cost;
                best = clippedRad;
            }
        }
        return best;
    }

    /** 角度 (rad) → position：左半邊、右半邊各一條直線，都通過正前方 */
    private double toPosition(double angleRad) {
        return angleRad >= 0.0
                ? range.frontPosition + angleRad / leftRad * (range.leftPosition - range.frontPosition)
                : range.frontPosition + angleRad / rightRad * (range.rightPosition - range.frontPosition);
    }
}
