package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;

/**
 * 飛輪：依目標距離查表決定轉速，也可以指定固定轉速
 *
 * 用法：RegisterBehavior(flywheel) 之後呼叫 spinByDistance() 或 spinAt(rpm)；預設停著，不會自己轉
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 命令與狀態
 *   4. 生命週期
 *   5. 內部計算
 */
public class Flywheel extends OpBehavior {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private enum Mode {
        OFF, FIXED, BY_DISTANCE, OPEN_LOOP
    }

    private static final double kWriteToleranceRpm = 10.0;   // 單位 RPM：目標變化比這個小就不重送（鎖死，不調）

    private final AimTarget aim;
    private DcMotorEx motor;           // 找不到時是 null
    private Mode mode = Mode.OFF;
    private double fixedRpm = 0.0;     // 單位 RPM：FIXED 模式的轉速
    private double targetRpm = 0.0;    // 單位 RPM：這一圈的目標；0 = 停
    private double writtenRpm = 0.0;   // 單位 RPM：上次寫進馬達的目標；0 = 停
    private PIDFCoefficients pidf = FlywheelConstants.pidf();
    private double openLoopPower = 0.0;   // 範圍 0 ~ 1：OPEN_LOOP 模式的功率
    private boolean openLoop = false;     // true = 馬達現在是 RUN_WITHOUT_ENCODER

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /** @param aim 距離從這裡來；只用 spinAt() 的話可以傳 null */
    public Flywheel(AimTarget aim) {
        this.aim = aim;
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

    /** 直接給功率，不管轉速（範圍 0 ~ 1）；只有調參用 */
    public void runOpenLoop(double power) {
        mode = Mode.OPEN_LOOP;
        openLoopPower = power;
    }

    /** 換 P、F（單位見 FlywheelConstants 3-1）；只有調參用，比賽用 FlywheelConstants 的值 */
    public void setPidf(double kP, double kF) {
        pidf = new PIDFCoefficients(kP, FlywheelConstants.kI, FlywheelConstants.kD, kF);
        if (motor != null) motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    /** true = 找得到馬達 */
    public boolean isConnected() {
        return motor != null;
    }

    /** 停下來（斷電慢慢滑行，不急煞） */
    public void stopWheel() {
        mode = Mode.OFF;
    }

    /** 目標轉速 (RPM)；0 = 停 */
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
        targetRpm = resolveTargetRpm();   // * 同一圈剛換轉速時，不能拿舊的目標來比
        return targetRpm > 0.0 && Math.abs(getCurrentRpm() - targetRpm) <= FlywheelConstants.kReadyToleranceRpm;
    }

    // =====================================================================
    // 4. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        targetRpm = writtenRpm = 0.0;
        openLoop = false;
        motor = m_object.hardwareMap.tryGet(DcMotorEx.class, FlywheelConstants.kMotorName);
        if (motor == null) {
            m_object.reportHardwareWarning("Flywheel", "找不到馬達 \"" + FlywheelConstants.kMotorName + "\"，已略過");
            return;
        }
        motor.setDirection(FlywheelConstants.kDirection);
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
                // * 目標座標還沒填就不轉，不要拿錯的距離去查表；算過之後 Pinpoint 斷線就沿用最後的距離
                return aim != null && aim.hasDistance() ? rpmForDistance(aim.getDistanceInches()) : 0.0;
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
        if (openLoop) motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);   // 要在斷電之前：換模式會重新通電
        openLoop = false;
        motor.setMotorDisable();   // 下一次 setVelocity() 會自動重新啟用
        writtenRpm = 0.0;
    }

    /** 距離 (in) → 轉速 (RPM)：表格中間用直線內插，超出範圍用頭尾的值 */
    static double rpmForDistance(double distanceInches) {
        double[] dist = FlywheelConstants.kDistanceInches;
        double[] rpm = FlywheelConstants.kRpm;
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
