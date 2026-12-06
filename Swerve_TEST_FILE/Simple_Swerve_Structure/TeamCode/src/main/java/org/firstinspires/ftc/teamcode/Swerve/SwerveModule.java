package org.firstinspires.ftc.teamcode.Swerve;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
// import com.qualcomm.robotcore.util.ElapsedTime; // [原自寫] 只有自寫 PID 用到，已改用 SolversLib PIDController

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.controller.PIDController;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveModuleState;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.util.MathUtils;

import java.util.HashMap;
import java.util.Map;

/**
 * FTC 版 Swerve 模組
 *
 *   驅動：DcMotorEx
 *   轉向：CRServo（例如 Axon）+ AnalogInput 絕對編碼器
 *   轉向 PID、模組狀態、角度工具改用 SolversLib：
 *     PIDController / SwerveModuleState / Rotation2d / MathUtils
 *   參考 SolversLib CoaxialSwerveModule / MotorEx / CRServoEx 加入：
 *     - 驅動功率 × cos(角度誤差)：輪子還沒轉到位時自動降速，減少打滑
 *     - 硬體快取：功率變化太小就不寫入硬體，減少 loop 時間
 *   原本自寫的版本以註解保留在原位置，標示 [原自寫]。
 *
 * 檔案分區：
 *   1. 欄位：硬體
 *   2. 欄位：設定
 *   3. 欄位：轉向 PID 狀態
 *   4. 欄位：硬體快取
 *   5. 建構子
 *   6. 感測器讀取
 *   7. 控制輸出
 *   8. Telemetry 顯示
 *   9. 轉向 PID 計算
 *  10. 硬體寫入（含快取）
 *  11. 數學工具
 *  12. ModuleState（[原自寫]，已改用 SwerveModuleState）
 */
public class SwerveModule {

    // =====================================================================
    // 1. 欄位：硬體
    // =====================================================================

    private final DcMotorEx driveMotor;   // 驅動馬達
    private final CRServo turnServo;      // 轉向伺服
    private final AnalogInput turnEncoder; // 轉向絕對編碼器

    // =====================================================================
    // 2. 欄位：設定
    // =====================================================================

    private final String name;                       // 模組名稱（telemetry 用）
    private final boolean absoluteEncoderReversed;   // 編碼器方向是否反轉
    private final double absoluteEncoderOffsetRad;   // 編碼器零點偏移 (rad)

    // =====================================================================
    // 3. 欄位：轉向 PID 狀態
    // =====================================================================

    /** SolversLib PID（取代 WPILib PIDController） */
    private final PIDController turningPidController = new PIDController(
            ModuleConstants.kPTurning, ModuleConstants.kITurning, ModuleConstants.kDTurning);

    // [原自寫] 自己算 PID 用的狀態，已改用上面的 turningPidController
    // private final ElapsedTime pidTimer = new ElapsedTime();
    // private double integral = 0.0;
    // private double lastError = 0.0;
    // private ModuleState lastState = new ModuleState(0, 0);

    private SwerveModuleState lastState = new SwerveModuleState(0, new Rotation2d(0)); // 最後一次的目標狀態

    // =====================================================================
    // 4. 欄位：硬體快取（最後一次實際寫入硬體的功率）
    // =====================================================================

    private double lastDrivePower = 0.0;
    private double lastTurnPower = 0.0;

    // =====================================================================
    // 5. SwerveModule 建構子
    // =====================================================================

    public SwerveModule(HardwareMap hardwareMap,
                        String driveMotorName, String turnServoName, String turnEncoderName,
                        boolean driveMotorReversed, boolean turnServoReversed,
                        boolean absoluteEncoderReversed, double absoluteEncoderOffsetRad) {

        // 5-1 儲存設定
        this.name = driveMotorName;
        this.absoluteEncoderReversed = absoluteEncoderReversed;
        this.absoluteEncoderOffsetRad = absoluteEncoderOffsetRad;

        // 5-2 取得硬體
        driveMotor = hardwareMap.get(DcMotorEx.class, driveMotorName);
        turnServo = hardwareMap.get(CRServo.class, turnServoName);
        turnEncoder = hardwareMap.get(AnalogInput.class, turnEncoderName);

        // 5-3 設定方向
        driveMotor.setDirection(driveMotorReversed
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turnServo.setDirection(turnServoReversed
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // 5-4 其他設定
        driveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        resetDriveEncoder();
        resetTurnPID();
    }

    // =====================================================================
    // 6. 感測器讀取
    // =====================================================================

    /** 驅動輪累積行走距離 (m) */
    public double getDrivePositionMeters() {
        return driveMotor.getCurrentPosition() * ModuleConstants.kDriveTicks2Meter;
    }

    /** 驅動輪速度 (m/s) */
    public double getDriveVelocityMetersPerSecond() {
        return driveMotor.getVelocity() * ModuleConstants.kDriveTicks2Meter;
    }

    /** 驅動 encoder 歸零（歸零後仍用 setPower 開迴路控制） */
    public void resetDriveEncoder() {
        driveMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        driveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** 轉向角度 (rad, -π ~ π)，直接讀絕對編碼器 */
    public double getTurningPosition() {
        return getAbsoluteEncoderRad();
    }

    /** 目前模組實際狀態（速度 + 角度），給 SwerveDriveOdometry 用 */
    /* public SwerveModuleState getState() {
        return new SwerveModuleState(getDriveVelocityMetersPerSecond(), new Rotation2d(getTurningPosition()));
    }

     */

    /** 絕對編碼器角度：電壓 → 0~2π → 扣偏移 → 方向 → 包到 -π~π */
    public double getAbsoluteEncoderRad() {
        double angle = turnEncoder.getVoltage() / turnEncoder.getMaxVoltage(); // 0 ~ 1
        angle *= 2.0 * Math.PI;
        angle -= absoluteEncoderOffsetRad;
        angle *= (absoluteEncoderReversed ? -1.0 : 1.0);
        return angleWrap(angle);
    }

    // =====================================================================
    // 7. 控制輸出
    // =====================================================================

    /** 設定模組目標：速度 (m/s) + 角度（TeleOp / SwerveSubsystem 用） */
    public void setDesiredState(SwerveModuleState state) {
        // 7-1 速度太小就停止，避免輪子亂轉
        if (Math.abs(state.speedMetersPerSecond) < 0.001) {
            stop();
            return;
        }

        // 7-2 速度 (m/s) 換成功率比例，交給共用的輸出流程
        applyState(state.speedMetersPerSecond / DriveConstants.kPhysicalMaxSpeedMetersPerSecond,
                state.angle.getRadians(), false);
    }

    /**
     * 以功率設定模組目標（Pedro Pathing 的 SwervePod 用）
     *
     * @param angleRad    目標輪向 (rad，0 = 正前方，逆時針為正)
     * @param power       驅動功率 (-1 ~ 1)
     * @param ignoreAngle true = 轉向伺服不出力（停車時保持目前輪向）
     */
    public void setDesiredPower(double angleRad, double power, boolean ignoreAngle) {
        applyState(power, angleRad, ignoreAngle);
    }

    /** 停止驅動與轉向 */
    public void stop() {
        setDrivePower(0);
        setTurnPower(0);
        resetTurnPID();
    }

    /** 設定驅動馬達的零功率行為（BRAKE / FLOAT） */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        driveMotor.setZeroPowerBehavior(behavior);
    }

    /** 共用輸出流程：最佳化 → 驅動功率 × cos(角度誤差) → 轉向 PID */
    private void applyState(double power, double angleRad, boolean ignoreAngle) {
        // 7-3 最佳化：轉向最多只轉 90°（SolversLib SwerveModuleState.optimize）
        //     power 暫時借放在 speedMetersPerSecond 欄位，optimize 只會翻轉正負號
        double current = getTurningPosition();
        // [原自寫] state = ModuleState.optimize(state, current);
        SwerveModuleState state = SwerveModuleState.optimize(
                new SwerveModuleState(power, new Rotation2d(angleRad)), new Rotation2d(current));
        lastState = state;

        // 7-4 驅動馬達輸出：功率 × cos(角度誤差)（參考 CoaxialSwerveModule）
        //   最佳化後誤差一定在 ±90° 內，cos ≥ 0：
        //   輪子對準時 cos = 1 全速；差 90° 時 cos = 0 不推，避免輪子歪著出力
        double angleError = angleWrap(state.angle.getRadians() - current);
        double drivePower = state.speedMetersPerSecond * Math.cos(angleError);
        setDrivePower(clamp(drivePower, -1.0, 1.0));

        // 7-5 轉向伺服輸出
        if (ignoreAngle) {
            setTurnPower(0);
            resetTurnPID();
        } else {
            setTurnPower(calculateTurn(current, state.angle.getRadians()));
        }
    }

    // =====================================================================
    // 8. Telemetry 顯示
    // =====================================================================

    /** 模組名稱（驅動馬達的硬體名稱） */
    public String getName() {
        return name;
    }

    /** 除錯資料（給 Pedro 的 debug() 用） */
    public Map<String, Object> getDebugMap() {
        Map<String, Object> map = new HashMap<>();
        map.put("angleDeg", Math.toDegrees(getTurningPosition()));
        map.put("encoderVoltage", turnEncoder.getVoltage());
        map.put("targetDeg", lastState.angle.getDegrees());
        map.put("drivePower", lastDrivePower);
        map.put("turnPower", lastTurnPower);
        return map;
    }

    /** 取代 SmartDashboard：在 OpMode 的 loop 裡呼叫，再 telemetry.update() */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Swerve[" + name + "] state", lastState.toString());
        telemetry.addData("Swerve[" + name + "] angle", "%.1f°", Math.toDegrees(getTurningPosition()));
        telemetry.addData("Swerve[" + name + "] voltage", "%.3f V", turnEncoder.getVoltage());
        telemetry.addData("Swerve[" + name + "] power", "drive=%.3f, turn=%.3f", lastDrivePower, lastTurnPower);
    }

    // =====================================================================
    // 9. 轉向 PID 計算
    // =====================================================================

    /** 連續輸入 (-π ~ π) 的 PID，回傳伺服功率 -1 ~ 1 */
    private double calculateTurn(double currentRad, double targetRad) {
        // 9-1 誤差先包到 -π ~ π（處理連續輸入，SolversLib PID 沒有 enableContinuousInput）
        double error = angleWrap(targetRad - currentRad);

        // 9-2 死區：誤差夠小就不動
        if (Math.abs(error) < ModuleConstants.kTurningDeadbandRad) {
            turningPidController.reset();
            return 0.0;
        }

        // 9-3 SolversLib PID：量測值 0、目標值 = 包好的誤差 → 內部誤差就是 error
        double output = turningPidController.calculate(0.0, error);
        return clamp(output, -1.0, 1.0);

        // [原自寫] 自己算的 PID
        // double dt = pidTimer.seconds();
        // pidTimer.reset();
        // if (Math.abs(error) < ModuleConstants.kTurningDeadbandRad) {
        //     integral = 0.0;
        //     lastError = error;
        //     return 0.0;
        // }
        // double derivative = 0.0;
        // if (dt > 1e-4 && dt < 0.5) {
        //     integral += error * dt;
        //     derivative = (error - lastError) / dt;
        // }
        // lastError = error;
        // double output = ModuleConstants.kPTurning * error
        //         + ModuleConstants.kITurning * integral
        //         + ModuleConstants.kDTurning * derivative;
        // return clamp(output, -1.0, 1.0);
    }

    /** 清除 PID 累積值 */
    private void resetTurnPID() {
        turningPidController.reset();

        // [原自寫]
        // integral = 0.0;
        // lastError = 0.0;
        // pidTimer.reset();
    }

    // =====================================================================
    // 10. 硬體寫入（含快取，參考 SolversLib MotorEx / CRServoEx 的 setPower）
    //     規則：跟上次寫入的差距超過容許值才寫；要改成 0 時一定寫（確保能停下來）
    // =====================================================================

    private void setDrivePower(double power) {
        if (shouldWrite(power, lastDrivePower, ModuleConstants.kDriveCachingTolerance)) {
            driveMotor.setPower(power);
            lastDrivePower = power;
        }
    }

    private void setTurnPower(double power) {
        if (shouldWrite(power, lastTurnPower, ModuleConstants.kTurnCachingTolerance)) {
            turnServo.setPower(power);
            lastTurnPower = power;
        }
    }

    private static boolean shouldWrite(double power, double lastPower, double tolerance) {
        return Math.abs(power - lastPower) > tolerance || (power == 0 && lastPower != 0);
    }

    // =====================================================================
    // 11. 數學工具（改接 SolversLib MathUtils）
    // =====================================================================

    /** 把角度包到 -π ~ π */
    public static double angleWrap(double rad) {
        return MathUtils.normalizeRadians(rad, false);

        // [原自寫]
        // while (rad > Math.PI) rad -= 2.0 * Math.PI;
        // while (rad < -Math.PI) rad += 2.0 * Math.PI;
        // return rad;
    }

    /** 把數值限制在 min ~ max */
    private static double clamp(double v, double min, double max) {
        return MathUtils.clamp(v, min, max);

        // [原自寫]
        // return Math.max(min, Math.min(max, v));
    }

    // =====================================================================
    // 12. ModuleState
    //     [原自寫] 取代 WPILib 的 SwerveModuleState，
    //     已改用 SolversLib 的 SwerveModuleState（angle 是 Rotation2d）。
    // =====================================================================

    // public static class ModuleState {
    //     public double speedMetersPerSecond;
    //     public double angleRad;
    //
    //     public ModuleState(double speedMetersPerSecond, double angleRad) {
    //         this.speedMetersPerSecond = speedMetersPerSecond;
    //         this.angleRad = angleRad;
    //     }
    //
    //     /** 若目標角度與目前角度差超過 90°，反轉輪速並把角度轉 180°，讓轉向最多只轉 90° */
    //     public static ModuleState optimize(ModuleState desired, double currentAngleRad) {
    //         double delta = angleWrap(desired.angleRad - currentAngleRad);
    //         if (Math.abs(delta) > Math.PI / 2.0) {
    //             return new ModuleState(-desired.speedMetersPerSecond,
    //                     angleWrap(desired.angleRad + Math.PI));
    //         }
    //         return new ModuleState(desired.speedMetersPerSecond, desired.angleRad);
    //     }
    //
    //     @Override
    //     public String toString() {
    //         return String.format("v=%.2f m/s, a=%.1f°", speedMetersPerSecond, Math.toDegrees(angleRad));
    //     }
    // }
}
