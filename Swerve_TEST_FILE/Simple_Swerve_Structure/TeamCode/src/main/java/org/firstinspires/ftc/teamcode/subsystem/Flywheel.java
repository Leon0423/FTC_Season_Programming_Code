package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;

import java.util.Arrays;

/** 飛輪：依目標距離查表決定轉速，也可以指定固定轉速 */
public class Flywheel extends OpBehavior {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private enum Mode {
        OFF, FIXED, BY_DISTANCE, OPEN_LOOP
    }

    private static final double kWriteToleranceRpm = 10.0;

    private final AimTarget aim;                 // 知不知道距離
    private final AimTarget.TurretAim target;    // 這一座砲台射的球要飛多遠
    private final String motorName;
    private final DcMotorSimple.Direction direction;
    private DcMotorEx motor;           // 找不到時是 null
    private Mode mode = Mode.OFF;
    private double fixedRpm = 0.0;     // FIXED 模式的轉速
    private double targetRpm = 0.0;    // 這一圈的目標
    private double writtenRpm = 0.0;   // 上次寫進馬達的目標
    private PIDFCoefficients pidf = FlywheelConstants.pidf();
    private static double rpmOffset = FlywheelConstants.kRpmOffset;   // 單位 RPM
    private static double[] tableInches = FlywheelConstants.kDistanceInches, tableRpm = FlywheelConstants.kRpm;   // 距離 → 轉速
    private double openLoopPower = 0.0;   // 範圍 0 ~ 1：OPEN_LOOP 模式的功率
    private boolean openLoop = false;     // true = 馬達現在是 RUN_WITHOUT_ENCODER

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public Flywheel(Turret turret) {
        this(turret, FlywheelConstants.kMotorName, FlywheelConstants.kDirection);
    }

    /** 第二個飛輪用：馬達名稱與方向自己填，其他設定（PIDF、距離表）共用 */
    public Flywheel(Turret turret, String motorName, DcMotorSimple.Direction direction) {
        aim = turret == null ? null : turret.getAim();
        target = turret == null ? null : turret.getTarget();
        this.motorName = motorName;
        this.direction = direction;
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
    public static void setTable(double[] distanceInches, double[] rpm) {
        tableInches = distanceInches.clone();
        tableRpm = rpm.clone();
    }

    /** true = 現在用的就是這張表 */
    static boolean isTable(double[] distanceInches, double[] rpm) {
        return Arrays.equals(tableInches, distanceInches) && Arrays.equals(tableRpm, rpm);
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

    // =====================================================================
    // 4. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        targetRpm = writtenRpm = 0.0;
        openLoop = false;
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
        if (motor == null) return;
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
        } else if (writtenRpm == 0.0 || Math.abs(targetRpm - writtenRpm) > kWriteToleranceRpm) {
            motor.setVelocity(targetRpm / 60.0 * FlywheelConstants.kTicksPerRev);
            writtenRpm = targetRpm;
        }

        if (Debug.isLogCycle()) {
            Debug.Log(String.format("飛輪 %.0f / %.0f RPM", getCurrentRpm(), targetRpm));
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

    private double resolveTargetRpm() {
        switch (mode) {
            case FIXED:
                return Math.max(0.0, fixedRpm);
            case BY_DISTANCE:
                return aim != null && aim.hasDistance() ? rpmForDistance(target.getDistanceInches()) + rpmOffset : 0.0;
            default:
                return 0.0;
        }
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

    /** 距離 (in) → 轉速 (RPM)：表格中間用直線內插，超出範圍用頭尾的值 */
    static double rpmForDistance(double distanceInches) {
        double[] dist = tableInches;
        double[] rpm = tableRpm;
        if (distanceInches <= dist[0]) return rpm[0];
        for (int i = 1; i < dist.length; i++) {
            if (distanceInches <= dist[i]) {
                double t = (distanceInches - dist[i - 1]) / (dist[i] - dist[i - 1]);
                return rpm[i - 1] + t * (rpm[i] - rpm[i - 1]);
            }
        }
        return rpm[rpm.length - 1];
    }
}
