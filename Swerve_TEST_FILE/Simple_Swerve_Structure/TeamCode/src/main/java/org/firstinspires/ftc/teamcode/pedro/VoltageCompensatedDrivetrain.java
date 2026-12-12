package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Map;

/**
 * 電壓補償包裝：每次 drive() 只讀一次電池電壓，再交給 Pedro 的 Swerve
 *
 *   Pedro 的 Swerve.applyDrive() 開啟 voltageCompensation 時，每顆 pod 都讀一次電壓（每圈 4 次），
 *   而電壓讀取沒有 bulk 快取，每次都是獨立的 Hub 命令，會拖慢 loop。
 *   這裡改成：讀一次 → 算補償倍率 → 把 DrivePowers 三個分量都乘上倍率 → 交給 Swerve（Swerve 內建補償要關掉）。
 *
 * * Swerve 的 pod 向量 = 平移 + 旋轉，對 DrivePowers 是線性的，所以「先乘輸入」與 Pedro「乘 pod 向量」結果相同；
 * * 唯一差別：平移已飽和（長度 > 1 被 clip）又同時旋轉時，旋轉比例會略高，只在低電量全速邊走邊轉時出現
 * ! 包住的 Swerve 必須設 voltageCompensation = false，否則會補償兩次
 * ! 補償公式照 Pedro revhub 3.0.2 的 Swerve.getVoltageNormalized() 寫，升級 Pedro 後要核對一次
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 控制輸出（drive / stop）
 *   4. 轉交給 Swerve 的方法
 *   5. 內部計算
 */
public class VoltageCompensatedDrivetrain implements Drivetrain {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private final Drivetrain swerve;          // Pedro 的 Swerve（內建補償已關）
    private final SwerveConfig config;        // 讀 nominalVoltage / staticFrictionCoefficient，不另外抄數字
    private final VoltageSensor voltageSensor;

    private double lastVolts = Double.NaN;    // 單位 V：最近一次讀到的電池電壓（debug 用）
    private double lastScale = 1.0;           // 最近一次的補償倍率（debug 用）

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /**
     * @param hardwareMap 取電壓感測器（跟 Pedro 一樣取第一個）
     * @param swerve      Pedro 的 Swerve
     * @param config      建立 swerve 用的同一份 SwerveConfig
     */
    public VoltageCompensatedDrivetrain(HardwareMap hardwareMap, Drivetrain swerve, SwerveConfig config) {
        // ! 設定錯了直接報錯，避免補償兩次讓車子暴衝
        if (config.voltageCompensation.get()) {
            throw new IllegalArgumentException(
                    "VoltageCompensatedDrivetrain：SwerveConfig.voltageCompensation 必須是 false（否則會補償兩次）");
        }
        this.swerve = swerve;
        this.config = config;
        this.voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    // =====================================================================
    // 3. 控制輸出
    // =====================================================================

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        // 3-1 每次 drive() 只讀一次電壓
        lastVolts = voltageSensor.getVoltage();
        lastScale = voltageScale(lastVolts);

        // 3-2 三個分量一起乘上倍率，再交給 Swerve（Swerve 內部會再做 pod 正規化）
        swerve.drive(new DrivePowers(
                powers.forward() * lastScale,
                powers.strafe() * lastScale,
                powers.turn() * lastScale), manual);
    }

    @Override
    public void stop() {
        swerve.stop();
    }

    @Override
    public void stop(boolean brake) {
        swerve.stop(brake);
    }

    // =====================================================================
    // 4. 轉交給 Swerve 的方法（行為不變）
    // =====================================================================

    // * Pedro 原本的 maxScaling 也不含電壓補償，直接轉交，語意相同
    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        return swerve.maxScaling(current, delta);
    }

    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        return swerve.interpolateVelocity(xRadius, yRadius, theta);
    }

    @Override
    public double interpolateAcceleration(double xRadius, double yRadius, double theta) {
        return swerve.interpolateAcceleration(xRadius, yRadius, theta);
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = swerve.debug();
        map.put("batteryVolts", lastVolts);
        map.put("voltageScale", lastScale);
        return map;
    }

    // =====================================================================
    // 5. 內部計算
    // =====================================================================

    /**
     * 補償倍率（照 Pedro Swerve.getVoltageNormalized()）：
     *   (V0 − V0·k) / (V − V0²/V · k)，V0 = nominalVoltage，k = staticFrictionCoefficient
     * ! 電壓讀不到（≤ 0、NaN）或分母 ≤ 0（電壓極低）時回傳 1，不補償，避免除以 0 或倍率變負
     *
     * @param volts 單位 V：電池電壓
     */
    private double voltageScale(double volts) {
        // 5-1 電壓無效 → 不補償
        if (!(volts > 0.0) || Double.isInfinite(volts)) return 1.0;

        // 5-2 套公式
        double nominalVolts = config.nominalVoltage.get();
        double friction = config.staticFrictionCoefficient.get();
        double numerator = nominalVolts - nominalVolts * friction;
        double denominator = volts - (nominalVolts * nominalVolts / volts) * friction;

        // 5-3 分母異常 → 不補償
        if (!(denominator > 0.0)) return 1.0;
        double scale = numerator / denominator;
        return (Double.isNaN(scale) || Double.isInfinite(scale)) ? 1.0 : scale;
    }
}
