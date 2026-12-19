package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.controllers.Controller;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.config.util.MotorConfig;
import org.firstinspires.ftc.teamcode.config.util.ServoConfig;
import org.firstinspires.ftc.teamcode.config.util.TurretConfig;

/**
 * 整機子系統設定（依調適順序排列，完整流程見 tests/TUNING_GUIDE.md）
 */
@Configurable
public class Config {
    /** 底盤模式：選擇使用 Swerve 或 Mecanum（Pedro Pathing 自動同步切換） */
    public enum DrivetrainType {
        SWERVE,
        MECANUM
    }

    /** 砲台模式：選擇使用位置型 Servo 或連續旋轉 CR Servo（搭配類比編碼器） */
    public enum TurretType {
        SERVO,
        CR
    }

    // =============================================
    // [階段 0] 機器人構型選擇（單一入口切換底盤與砲台）
    // =============================================
    public static DrivetrainType drivetrainType = DrivetrainType.SWERVE;
    public static TurretType turretType         = TurretType.CR;

    /** 取得目前生效的砲台模式（以 Config.turretType 為單一準則） */
    public static TurretConfig.Mode getTurretMode() {
        if (turretType != null) {
            return (turretType == TurretType.CR) ? TurretConfig.Mode.CR : TurretConfig.Mode.SERVO;
        }
        return (turretConfig != null && turretConfig.MODE != null)
                ? turretConfig.MODE
                : TurretConfig.Mode.SERVO;
    }

    // =============================================
    // [階段 0] 子系統總開關（分階段調適時可單獨關閉其他機構）
    // =============================================
    public static boolean isDrivetrainEnable = true;
    public static boolean isTurretEnable     = true;
    public static boolean isFlywheelEnable   = true;
    public static boolean isIntakeEnable     = true;
    public static boolean isLimelightEnable  = true;

    // =============================================
    // [階段 0] 機構硬體名稱與馬達方向（對照 Robot Configuration）
    // =============================================
    public static ServoConfig turret   = new ServoConfig("turn");
    public static MotorConfig flywheel = new MotorConfig("shooter", DcMotorSimple.Direction.REVERSE);
    public static MotorConfig intake1  = new MotorConfig("intake 1", DcMotorSimple.Direction.FORWARD);
    public static MotorConfig intake2  = new MotorConfig("intake 2", DcMotorSimple.Direction.FORWARD);
    public static String limelightName = "limelight";

    // =============================================
    // [階段 6] Turret 砲台參數（Test_5_Turret_Tuner，由上往下依序調適）
    // =============================================
    public static TurretConfig turretConfig = new TurretConfig()
            .MODE(TurretConfig.Mode.CR)
            .TURRET_OFFSET_X(-1.5)
            .TURRET_OFFSET_Y(0.0)
            .MIN_AIM_DISTANCE(1.0)
            .DIRECTION(-1.0)
            // Servo Mode
            .GEAR_RATIO(10.0 / 11.0)
            .SERVO_RANGE_DEG(350.0)
            .TURRET_CENTER(0.87)
            .MIN_POSITION(0.0)
            .MAX_POSITION(1.0)
            // CR Mode
            .ENCODER_NAME("turnEncoder")
            .ANALOG_MIN_VOLTS(0.000)
            .ANALOG_MAX_VOLTS(3.300)
            .ENCODER_DIRECTION(1.0)
            .ENCODER_OFFSET_DEG(0.0)
            .CR_DEADBAND_DEG(1.5)
            .CR_MAX_POWER(1.0)
            .CR_KP(0.020)
            .CR_KI(0.000)
            .CR_KD(0.000)
            .CR_KF(0.000);

    // =============================================
    // [階段 7] Flywheel 飛輪參數（Test_6_Flywheel_PIDF）
    // =============================================
    public static PIDFCoefficients flywheelPIDF = new PIDFCoefficients(130.0, 0.00, 0.00, 12.88);
    public static double targetRPM = 0; // 0 = 依距離查表；非 0 = 固定轉速測試模式

    // =============================================
    // [階段 9] TeleOp 航向鎖定 PD
    // =============================================
    public static Controller teleopHeadingPID = Controller.pid(1.2, 0.0, 0.025);
}
