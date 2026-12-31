package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AimConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/** 飛輪：依目標距離查表決定轉速，也可以指定固定轉速 */
public class Flywheel extends OpBehavior {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private enum Mode {
        OFF, FIXED, BY_DISTANCE, OPEN_LOOP
    }

    private static final double kWriteToleranceRpm = 10.0;
    // 邊跑時目標一直變，飛輪又重：照目標變化的速度先多給（鎖死，不調）
    private static final double kLeadSec = 0.15;
    private static final double kRateFilterSec = 0.06;
    private static final double kMaxLeadRpm = 600.0;
    public static final int kSingle = 0, kPairA = 1, kPairB = 2;   // 用哪一份表

    private final AimTarget aim;                 // 知不知道距離
    private final AimTarget.TurretAim target;    // 這一座砲台射的球要飛多遠
    private final String motorName;
    private final DcMotorSimple.Direction direction;
    private DcMotorEx motor;           // 找不到時是 null
    private Mode mode = Mode.OFF;
    private double fixedRpm = 0.0;     // FIXED 模式的轉速
    private double targetRpm = 0.0;    // 這一圈的目標
    private double writtenRpm = 0.0;   // 上次寫進馬達的目標
    private double lastTargetRpm = 0.0, rateRpmPerSec = 0.0;   // 目標變化的速度
    private long lastLoopNanos;
    private PIDFCoefficients pidf = FlywheelConstants.pidf();
    private static double rpmOffset = FlywheelConstants.kRpmOffset;   // 單位 RPM
    // 距離 → 轉速，照 kSingle、kPairA、kPairB 排
    private static final double[][] tableInches = {FlywheelConstants.kDistanceInches, FlywheelConstants.kPairADistanceInches, FlywheelConstants.kSecondDistanceInches};
    private static final double[][] tableRpm = {FlywheelConstants.kRpm, FlywheelConstants.kPairARpm, FlywheelConstants.kSecondRpm};
    private static final double[][] angleTableRpm = {FlywheelConstants.kAngleRpm, FlywheelConstants.kPairAAngleRpm, FlywheelConstants.kSecondAngleRpm};
    private final int side;                       // 用哪一張表
    private double openLoopPower = 0.0;   // 範圍 0 ~ 1：OPEN_LOOP 模式的功率
    private boolean openLoop = false;     // true = 馬達現在是 RUN_WITHOUT_ENCODER
    private int shotCount = 0;            // 掉速過幾次
    private boolean shotDipping = false;  // true = 正在掉速，還沒回升
    private double shotEdgeRpm = 0.0;     // 掉速中是最低轉速，其他時候是最高轉速

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public Flywheel(Turret turret) {
        this(turret, FlywheelConstants.kMotorName, FlywheelConstants.kDirection, kSingle);
    }

    /** 雙砲台用：馬達名稱與方向自己填，side = kPairA 或 kPairB，PIDF 共用 */
    public Flywheel(Turret turret, String motorName, DcMotorSimple.Direction direction, int side) {
        this.side = side;
        aim = turret == null ? null : turret.getAim();
        target = turret == null ? null : turret.getTarget();
        if (target != null) target.table = side;
        this.motorName = motorName;
        this.direction = direction;
    }

    /** 每座砲台配一個飛輪，順序跟 Turret.createAll() 一樣 */
    public static List<Flywheel> createAll(List<Turret> turrets) {
        if (turrets.size() == 1) return Collections.singletonList(new Flywheel(turrets.get(0)));
        return Arrays.asList(new Flywheel(turrets.get(0), FlywheelConstants.kMotorName, FlywheelConstants.kDirection, kPairA),
                new Flywheel(turrets.get(1), FlywheelConstants.kSecondMotorName, FlywheelConstants.kSecondDirection, kPairB));
    }

    // =====================================================================
    // 3. 命令與狀態
    // =====================================================================

    /** 轉速跟著目標距離走 */
    public void spinByDistance() {
        mode = Mode.BY_DISTANCE;
    }

    /** 固定轉速 (RPM) */
    public void spinAt(double rpm) {
        mode = Mode.FIXED;
        fixedRpm = rpm;
    }

    /** 直接給功率，不管轉速（範圍 0 ~ 1） */
    public void runOpenLoop(double power) {
        mode = Mode.OPEN_LOOP;
        openLoopPower = power;
    }

    /** 換 P、F（單位見 FlywheelConstants 3-1） */
    public void setPidf(double kP, double kF) {
        pidf = new PIDFCoefficients(kP, FlywheelConstants.kI, FlywheelConstants.kD, kF);
        if (motor != null) motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    /** 依距離查到的轉速再加多少 (RPM)，見 FlywheelConstants.kRpmOffset */
    public static void setRpmOffset(double rpm) {
        rpmOffset = rpm;
    }

    public static double getRpmOffset() {
        return rpmOffset;
    }

    /** 換掉「距離 (in) → 轉速 (RPM)」的表，馬上生效 */
    public static void setTable(int side, double[] distanceInches, double[] rpm) {
        tableInches[side] = distanceInches.clone();
        tableRpm[side] = rpm.clone();
    }

    /** true = 現在用的就是這張表 */
    static boolean isTable(int side, double[] distanceInches, double[] rpm) {
        return Arrays.equals(tableInches[side], distanceInches) && Arrays.equals(tableRpm[side], rpm);
    }

    /** kSingle、kPairA 或 kPairB */
    int getSide() {
        return side;
    }

    /** true = 找得到馬達 */
    public boolean isConnected() {
        return motor != null;
    }

    /** 停下來（斷電慢慢滑行，不急煞） */
    public void stopWheel() {
        mode = Mode.OFF;
    }

    /** 目標轉速 (RPM) */
    public double getTargetRpm() {
        return targetRpm;
    }

    /** 實際轉速 (RPM) */
    public double getCurrentRpm() {
        return motor != null ? motor.getVelocity() * 60.0 / FlywheelConstants.kTicksPerRev : 0.0;
    }

    /**
     * true = 轉速到了，可以射球
     * ! 轉速可能一直到不了（電池低、卡球），等待時一定要加逾時；找不到馬達時固定回傳 true，不會讓自動卡住
     */
    public boolean isAtSpeed() {
        if (motor == null) return true;
        targetRpm = resolveTargetRpm();
        return targetRpm > 0.0 && Math.abs(getCurrentRpm() - targetRpm) <= FlywheelConstants.kReadyToleranceRpm;
    }

    /** 從 0 開始數射了幾顆（開始送球時呼叫） */
    public void resetShotCount() {
        shotCount = 0;
        shotDipping = false;
        shotEdgeRpm = 0.0;
    }

    /**
     * 數到幾顆
     * ! 兩顆球貼著出去只會算一顆，等待時一定要加逾時
     */
    public int getShotCount() {
        return shotCount;
    }

    // =====================================================================
    // 4. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        targetRpm = writtenRpm = 0.0;
        openLoop = false;
        motor = null;
        if (!FlywheelConstants.kInstalled) return;
        motor = m_object.hardwareMap.tryGet(DcMotorEx.class, motorName);
        if (motor == null) {
            m_object.reportHardwareWarning("Flywheel", "找不到馬達 \"" + motorName + "\"，已略過");
            return;
        }
        motor.setDirection(direction);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        coast();
    }

    @Override
    public void Start() {
    }

    @Override
    public void Loop() {
        // 4-1 這一圈的目標
        targetRpm = resolveTargetRpm();
        double leadRpm = targetRpm + leadRpm();
        if (motor == null) return;
        countShots();
        if (mode == Mode.OPEN_LOOP) {
            if (!openLoop) motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            openLoop = true;
            motor.setPower(openLoopPower);
            return;
        }
        if (openLoop) coast();

        // 4-2 輸出：目標沒變就不送指令，省下通訊時間
        if (targetRpm <= 0.0) {
            if (writtenRpm != 0.0) coast();
        } else if (writtenRpm == 0.0 || Math.abs(leadRpm - writtenRpm) > kWriteToleranceRpm) {
            motor.setVelocity(leadRpm / 60.0 * FlywheelConstants.kTicksPerRev);
            writtenRpm = leadRpm;
        }

        if (Debug.isLogCycle()) {
            Debug.Log(String.format("飛輪 %s %.0f / %.0f RPM", motorName, getCurrentRpm(), targetRpm));
        }
    }

    @Override
    public void Stop() {
        mode = Mode.OFF;
        targetRpm = 0.0;
        if (motor != null) coast();
    }

    // =====================================================================
    // 5. 內部計算
    // =====================================================================

    /** 轉速掉一次算一顆，回升後才數下一顆 */
    private void countShots() {
        double rpm = getCurrentRpm();
        if (shotDipping) {
            shotEdgeRpm = Math.min(shotEdgeRpm, rpm);
            if (rpm - shotEdgeRpm < FlywheelConstants.kShotRecoverRpm) return;
            shotDipping = false;
            shotEdgeRpm = rpm;
            return;
        }
        // ! 最高只算到目標轉速：加速衝過頭再降回來不是射球
        shotEdgeRpm = Math.min(Math.max(shotEdgeRpm, rpm), targetRpm);
        if (shotEdgeRpm - rpm < FlywheelConstants.kShotDropRpm) return;
        shotCount++;
        shotDipping = true;
        shotEdgeRpm = rpm;
    }

    private double resolveTargetRpm() {
        switch (mode) {
            case FIXED:
                return Math.max(0.0, fixedRpm);
            case BY_DISTANCE:
                return aim != null && aim.hasDistance() ? rpmForDistance(tableInches[side], tableRpm[side], target.getDistanceInches())
                        + angleRpm(side, target.getSeenDeg()) + rpmOffset : 0.0;
            default:
                return 0.0;
        }
    }

    /** 目標正在變時要先多給多少 (RPM)；固定轉速、剛開始轉時是 0 */
    private double leadRpm() {
        long now = SwerveModule.nanoClock.getAsLong();
        double dtSec = (now - lastLoopNanos) / 1e9;
        lastLoopNanos = now;
        boolean steady = mode != Mode.BY_DISTANCE || lastTargetRpm <= 0.0 || targetRpm <= 0.0 || dtSec <= 0.0 || dtSec > 0.2;
        double rate = steady ? 0.0 : (targetRpm - lastTargetRpm) / dtSec;
        lastTargetRpm = targetRpm;
        rateRpmPerSec = steady ? 0.0 : rateRpmPerSec + (rate - rateRpmPerSec) * Math.min(1.0, dtSec / kRateFilterSec);
        return SwerveMath.clamp(rateRpmPerSec * kLeadSec, -kMaxLeadRpm, kMaxLeadRpm);
    }

    /** 離這麼遠時，球飛行的時間是 kBallFlightInches 那裡的幾倍：時間跟「距離 ÷ 轉速」成正比 */
    static double flightRatio(int side, double distanceInches) {
        double sample = AimConstants.kBallFlightInches;
        // ! 超出表格的距離用頭尾的：轉速不會再加，照算的話飛行時間會越補越長
        distanceInches = SwerveMath.clamp(distanceInches, tableInches[side][0], tableInches[side][tableInches[side].length - 1]);
        return distanceInches / rpmForDistance(tableInches[side], tableRpm[side], distanceInches)
                * rpmForDistance(tableInches[side], tableRpm[side], sample) / sample;
    }

    /** 角度 (deg) → 要多加的轉速 (RPM)，超出範圍用頭尾的值 */
    static double angleRpm(int side, double seenDeg) {
        double[] deg = FlywheelConstants.kAngleDeg, rpm = angleTableRpm[side];
        if (seenDeg <= deg[0]) return rpm[0];
        for (int i = 1; i < deg.length; i++) {
            if (seenDeg <= deg[i]) return rpm[i - 1] + (rpm[i] - rpm[i - 1]) * (seenDeg - deg[i - 1]) / (deg[i] - deg[i - 1]);
        }
        return rpm[rpm.length - 1];
    }

    /**
     * 斷電，讓飛輪自己滑行停下
     * ! 只寫 setPower(0) 不夠：RUN_USING_ENCODER 下等於「目標轉速 0」，會全力反轉急煞
     */
    private void coast() {
        motor.setPower(0);
        if (openLoop) motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        openLoop = false;
        motor.setMotorDisable();
        writtenRpm = 0.0;
    }

    /**
     * 距離 (in) → 轉速 (RPM)：兩格中間照拋物線補，超出範圍用頭尾的值
     * 固定仰角的拋物線：(距離 / 轉速)² = a + b × 距離，所以這個比值才是直線，轉速不是
     */
    static double rpmForDistance(double[] dist, double[] rpm, double distanceInches) {
        if (distanceInches <= dist[0]) return rpm[0];
        for (int i = 1; i < dist.length; i++) {
            if (distanceInches > dist[i]) continue;
            double t = (distanceInches - dist[i - 1]) / (dist[i] - dist[i - 1]);
            double near = dist[i - 1] / rpm[i - 1], far = dist[i] / rpm[i];
            return distanceInches / Math.sqrt(near * near + t * (far * far - near * near));
        }
        return rpm[rpm.length - 1];
    }
}
