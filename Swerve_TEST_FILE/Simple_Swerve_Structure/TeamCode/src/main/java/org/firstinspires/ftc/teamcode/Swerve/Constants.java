package org.firstinspires.ftc.teamcode.Swerve;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Translation2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.Swerve.config.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.config.PodConfig;

/**
 * Swerve 常數
 *
 * 檔案分區：
 *   1. ModuleConstants：單一模組（輪徑 / 齒輪比、轉向死區、寫入快取）
 *   2. DriveConstants：底盤（尺寸 / 速度上限、驅動前饋 / 電壓補償、四顆 pod 設定）
 *   3. GyroConstants：Pinpoint（定位 + 朝向）
 *   4. AutoConstants：自寫 Auto（速度 / 加減速、平移、朝向、到點判定、曲線）
 *   5. OIConstants：TeleOp 操作（搖桿、加速度上限、dpad 調速、heading hold）
 *   6. TeleOpStartConstants：TeleOp 起始位置、Auto 位置交接、駕駛視角
 *
 * 座標系：+x 往前、+y 往左、逆時針為正。
 * 角度單位：給人抄寫的角度用 deg（結尾 Deg），其他一律 rad（結尾 Rad / Radians）。
 */
public class Constants {

    // =====================================================================
    // 1. ModuleConstants：單一模組
    // =====================================================================

    public static final class ModuleConstants {
        // 1-1 驅動輪
        // TODO: 換機器要重新確認輪徑與齒輪比
        public static final double kWheelDiameterMeters = 0.050;          // 單位 m
        public static final double kDriveGearRatio = 1.0 / 7.5;           // 輪子轉數 / 馬達轉數
        // ! 驅動馬達沒有裝 encoder，輪徑與齒輪比只用來算理論最高速度（DriveConstants）
        // * 目標輪速低於這個值就停止（鎖死，不調）；SwerveSubsystem 算平均 cos 時也用它判斷哪幾顆會出力
        public static final double kMinDriveSpeedMps = 0.001;              // 單位 m/s

        // 1-2 轉向（PIDF 每顆 pod 各一組，見 DriveConstants 2-6）
        public static final double kTurningDeadbandRad = Math.toRadians(1.0); // 單位 rad（= 1°）
        public static final double kAnalogInputMaxVolts = 3.3;                // 單位 V，Control Hub 類比輸入上限

        // 1-3 硬體寫入快取：新功率與上次差距小於此值就不寫入，省 loop 時間（鎖死，不調）
        public static final double kPowerCachingTolerance = 0.005;
    }

    // =====================================================================
    // 2. DriveConstants：底盤
    // =====================================================================

    public static final class DriveConstants {
        // 2-1 速度上限：馬達空轉 RPM / 60 × 齒輪比 × π × 輪徑（6000 RPM ≈ 2.09 m/s）
        public static final double kMotorFreeSpeedRpm = 6000.0;            // TODO: 換馬達要確認空轉轉速
        public static final double kPhysicalMaxSpeedMetersPerSecond =
                kMotorFreeSpeedRpm / 60.0 * ModuleConstants.kDriveGearRatio
                        * Math.PI * ModuleConstants.kWheelDiameterMeters;

        // 2-2 底盤尺寸（輪子中心到輪子中心）
        // TODO: 換機器要重新量測
        public static final double kTrackWidthMeters = 0.1310 * 2;         // 左右輪距，單位 m
        public static final double kWheelBaseMeters = 0.1125 * 2;          // 前後輪距，單位 m

        // 2-2-1 各模組相對中心的位置（順序：FL, FR, BL, BR）
        public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
                new Translation2d(+kWheelBaseMeters / 2, +kTrackWidthMeters / 2),  // FL
                new Translation2d(+kWheelBaseMeters / 2, -kTrackWidthMeters / 2),  // FR
                new Translation2d(-kWheelBaseMeters / 2, +kTrackWidthMeters / 2),  // BL
                new Translation2d(-kWheelBaseMeters / 2, -kTrackWidthMeters / 2)); // BR

        // 2-2-2 最大旋轉角速度 = 線速度 / 輪子到中心距離
        public static final double kDriveBaseRadiusMeters =
                Math.hypot(kWheelBaseMeters / 2, kTrackWidthMeters / 2);
        public static final double kPhysicalMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxSpeedMetersPerSecond / kDriveBaseRadiusMeters;

        // 2-3 驅動前饋（12 V 下）：功率 = kS × sign(v) + kV × v
        // 用 tests/_6_DriveFeedforwardTest 回歸求出後抄回來
        // ! kS 沒量之前維持 0：Auto 最後幾公分的小速度可能推不動車
        public static final double kDriveKsPower = 0.0;                     // TODO: 前饋測試結果，單位 power，範圍 0 ~ 1
        public static final double kDriveKvPowerPerMps =
                1.0 / kPhysicalMaxSpeedMetersPerSecond;                     // TODO: 前饋測試結果，單位 power / (m/s)
        public static final double kMaxAchievableSpeedMps = (1.0 - kDriveKsPower) / kDriveKvPowerPerMps; // 12 V 全功率可達速度
        public static final double kMinAchievableSpeedMps = 0.1;            // 單位 m/s，低電壓時可達速度的下限，避免除以 0

        // 2-4 電壓補償（只補驅動馬達；Pedro 的補償在 pedro.VoltageCompensatedDrivetrain）
        // TeleOp 關：全推 = 功率 1.0；Auto 開：同樣速度命令跑出同樣速度
        public static final boolean kTeleOpVoltageCompensation = false;
        public static final boolean kAutoVoltageCompensation = true;
        public static final double kNominalVoltageVolts = 12.0;             // 單位 V

        // 2-5 Saved Preferences 檔名（各 pod 的 key 寫在 2-6）
        // ! 改了檔名或 key，Control Hub 上的舊存檔就讀不到，會退回 fallbackOffsetDeg
        public static final String kOffsetPrefsName = "SimpleSwerveOffsets";

        // 2-6 四顆 pod 的設定（順序 FL, FR, BL, BR，跟 kDriveKinematics 一致）
        //   驅動反轉：Test_2_AutoSetOffset 往後滾的那顆就反過來
        //   轉向反轉：從上往下看逆時針為正角度；絕對編碼器方向自動跟著轉向伺服
        //   電壓範圍：單位 V，用 Test_1_ServoDirection_Voltage 轉一圈以上抄 minV / maxV
        //   fallbackOffsetDeg：單位 deg，範圍 0 ~ 360，抄 Test_2_AutoSetOffset 顯示的值（Saved Preferences 沒有存檔時才用）
        //   轉向 PIDF：new PidfGains(P, I, D, F)，誤差以 rad 計；輪子在目標附近來回抖 → 先降 P，或加一點 D
        // TODO: 換機器要重新量測電壓範圍、校正方向與 offset、重新調轉向 PIDF
        public static final PodConfig kFrontLeftPod = new PodConfig("FL",
                "lf", "lfTurn", "lfTurnEncoder",

                true,true,

                0.004, 3.197,

                134.7, "front_left_offset_rad",

                new PidfGains(0.27, 0.0, 0.02, 0.5));

        public static final PodConfig kFrontRightPod = new PodConfig("FR",
                "rf", "rfTurn", "rfTurnEncoder",
                /* 驅動反轉 */ false, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.002, 3.185,
                /* fallbackOffsetDeg */ 178.2, "front_right_offset_rad",
                new PidfGains(0.27, 0.0, 0.02, 0.5));

        public static final PodConfig kBackLeftPod = new PodConfig("BL",
                "lb", "lbTurn", "lbTurnEncoder",
                /* 驅動反轉 */ true, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.006, 3.184,
                /* fallbackOffsetDeg */ 148.1, "back_left_offset_rad",
                new PidfGains(0.27, 0.0, 0.02, 0.5));

        public static final PodConfig kBackRightPod = new PodConfig("BR",
                "rb", "rbTurn", "rbTurnEncoder",
                /* 驅動反轉 */ false, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.001, 3.192,
                /* fallbackOffsetDeg */ 244.0, "back_right_offset_rad",
                new PidfGains(0.27, 0.0, 0.02, 0.5));

        // 順序固定 FL, FR, BL, BR（跟 kDriveKinematics 一致）
        public static final PodConfig[] kAllPods = {
                kFrontLeftPod, kFrontRightPod, kBackLeftPod, kBackRightPod};
    }

    // =====================================================================
    // 3. GyroConstants：Pinpoint（定位 + 朝向）
    // =====================================================================

    public static final class GyroConstants {
        // 3-1 硬體名稱
        public static final String kPinpointName = "pinpoint";

        // 3-2 Pinpoint 設定（SwerveSubsystem 與 pedro/Constants 共用）
        // TODO: 換機器要重新確認輪型、offset、方向
        public static final GoBildaPinpointDriver.GoBildaOdometryPods kPinpointPodType =
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
        // pod offset 單位 mm，相對機器人中心；X pod 左正右負，Y pod 前正後負
        // ! Pedro Pinpoint Tuner 的結果單位是 in，填到這裡要 × 25.4
        public static final double kPinpointXPodOffsetMm = 62.6;
        public static final double kPinpointYPodOffsetMm = -46.0;
        // 方向：用 Pedro Pinpoint Tuner 確認（推前 / 推左位移是負的就改 REVERSED）
        public static final GoBildaPinpointDriver.EncoderDirection kPinpointXPodDirection =
                GoBildaPinpointDriver.EncoderDirection.FORWARD;
        public static final GoBildaPinpointDriver.EncoderDirection kPinpointYPodDirection =
                GoBildaPinpointDriver.EncoderDirection.FORWARD;
    }

    // =====================================================================
    // 4. AutoConstants：自動模式
    // =====================================================================

    public static final class AutoConstants {
        // 4-1 速度上限（PathBuilder 不帶速度時用這個預設值）
        // ! Swerve_PoseAuto 的路徑有自己寫明速度，改這裡不影響那些段
        public static final double kDefaultSegmentSpeedMps =
                DriveConstants.kMaxAchievableSpeedMps * 0.7;                   // 單位 m/s（≈ 1.47）
        public static final double kMaxAngularSpeedRadiansPerSecond =
                DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond * 0.5; // 單位 rad/s（≈ 6）

        // 4-2 加速度 / 減速度上限
        // 煞車點頭或打滑 → 降 kMaxDecel；起步打滑 → 降 kMaxAcceleration
        public static final double kMaxAccelerationMetersPerSecondSquared = 2.5;        // 單位 m/s²
        public static final double kMaxDecelMetersPerSecondSquared = 2.0;               // 單位 m/s²，通常比加速度小
        public static final double kMaxAngularAccelerationRadiansPerSecondSquared = 2.0 * Math.PI; // 單位 rad/s²

        // 4-3 平移 P：目標速度 = kP × 剩餘距離，只在最後幾公分起作用
        // ! kP 大時 kS 要先量，不然最後幾公分的小速度推不動車
        public static final double kPTranslation = 6.0;                    // 單位 (m/s) / m

        // 4-4 朝向：梯形 profile + P 追 setpoint，F 推過靜摩擦（死區內不加）
        public static final double kPThetaController = 3.0;                // 單位 (rad/s) / rad
        public static final double kFThetaRadPerSec = 0.0;                 // 單位 rad/s，範圍 0 ~ 1，太大會在目標附近抖

        // 4-5 到點判定：誤差在容許內並維持 kSettleTimeSec 才算到點
        public static final double kPositionToleranceMeters = 0.02;        // 單位 m
        public static final double kHeadingToleranceRad = Math.toRadians(2.0); // 單位 rad（= 2°）
        public static final double kSettleTimeSec = 0.15;                  // 單位 s

        // 4-5-1 輸出死區：誤差小於此值才把輸出歸 0
        // ! 死區一定要小於 4-5 的容許值，不然永遠不算到點
        public static final double kPositionDeadbandMeters = 0.005;        // 單位 m
        public static final double kHeadingDeadbandRad = Math.toRadians(0.5); // 單位 rad（= 0.5°）

        // 4-5-2 逾時
        // 尾端逾時：進入容許範圍且朝向 profile 走完後，最多再等這麼久就換下一段
        public static final double kPathEndTimeoutSec = 0.5;               // 單位 s
        // 段逾時（被擋住保護）：超過「預估時間 × 倍數 + 額外秒數」強制換下一段
        public static final double kSegmentTimeoutScale = 2.0;             // 無單位，≥ 1
        public static final double kSegmentTimeoutExtraSec = 1.0;          // 單位 s

        // 4-6 曲線（距離參數化 Bézier 跟隨）
        public static final double kPCrossTrack = 3.0;                     // 單位 (m/s) / m，偏離曲線拉回的力道
        public static final double kMaxLateralAccelMps2 = 2.0;             // 單位 m/s²，越小彎道越慢
        public static final double kCurveHandoffMeters = 0.10;             // 單位 m，剩多少距離交給 DriveToPose 停穩
        public static final int kCurveSampleCount = 100;                   // 曲線取樣點數
        public static final double kClosestSearchWindowMeters = 0.3;       // 單位 m，findClosest 往前找的範圍

        // 4-7 控制迴圈
        public static final double kMaxControlDtSec = 0.05;                // 單位 s，dt 上限，避免卡頓時一口氣跳太多
    }

    // =====================================================================
    // 5. OIConstants：TeleOp 操作
    // =====================================================================

    public static final class OIConstants {
        // 5-1 搖桿死區：絕對值小於此值視為 0
        public static final double kDeadband = 0.08;

        // 5-2 平移加速度限制（單位「搖桿值 / 秒」，0 到全速時間 = 1 / 此值）
        // * 只限制起步加速；放開搖桿、反向、轉彎都立刻生效（見 JoystickDrive）
        // * 旋轉不限制：搖桿推多少就轉多快
        // * 8.0 = 0 → 全速 0.125 s（約 16.7 m/s²，已超過地墊抓地力，實際由輪胎限制）
        // ! 實車起步空轉、翹車頭、Control Hub 斷電重開 → 降回 6.0 或 4.0
        public static final double kTeleDriveMaxAccelerationUnitsPerSecond = 8.0;         // 平移，建議 4.0 ~ 8.0

        // 5-3 dpad 調速：速度 = 搖桿 × (百分比 / 100) × 物理最高速度（DriveConstants 2-1、2-2-2）
        // dpad 上 / 下：平移 ± 一格；dpad 右 / 左：旋轉 ± 一格
        public static final double kDriveSpeedStartPercent = 100.0;  // 平移開場百分比
        public static final double kTurnSpeedStartPercent = 100.0;   // 旋轉開場百分比
        public static final double kSpeedStepPercent = 10.0;         // 每按一下加減幾 %
        public static final double kSpeedMinPercent = 10.0;          // 最低 %
        public static final double kSpeedMaxPercent = 100.0;         // 最高 %

        // 5-4 Heading hold：放開旋轉搖桿後鎖住當下車頭方向（Swerve_PIDF_LiveTuner 可自動搜尋 kP）
        // 車頭左右擺 → 降 kP；被撞歪拉不回來 → 升 kP
        // * 只調 kP；最大角速度、容許誤差、延遲鎖死
        public static final boolean kHeadingHoldEnabledDefault = false;      // 開場預設關閉，按 B 開啟
        public static final double kHeadingHoldP = 3.0;                      // 單位 (rad/s) / rad
        public static final double kHeadingHoldMaxAngularSpeedRadiansPerSecond = Math.PI; // 單位 rad/s
        public static final double kHeadingHoldToleranceDeg = 1.5;           // 單位 deg，誤差小於此值不修正
        public static final double kHeadingHoldToleranceRad = Math.toRadians(kHeadingHoldToleranceDeg); // deg → rad 只在這裡換算
        public static final double kHeadingHoldDelaySec = 0.15;              // 單位 s，旋轉減速到 0 後再等多久才鎖

    }

    // =====================================================================
    // 6. TeleOpStartConstants：TeleOp 起始位置
    // =====================================================================

    public static final class TeleOpStartConstants {
        // 6-1 起始位置（Pedro 座標，單位 in / deg；SwerveSubsystem 建構子換算一次）
        // TODO: 自動階段停車點固定後，填入自動結束時的位置
        public static final double kStartXInches = 0.0;
        public static final double kStartYInches = 0.0;
        public static final double kStartHeadingDeg = 0.0;  // 單位 deg，範圍 -180 ~ 180

        // 6-2 Auto → TeleOp 位置交接（PoseStorage）：存值沒過期就用它，否則用 6-1
        public static final boolean kUseAutoEndPose = true;
        public static final double kAutoPoseValidSec = 120.0;  // 單位 s

        // 6-3 駕駛視角：搖桿往前對應的場地朝向；TeleOp 按 A 時朝向設成此值
        // ? 紅 / 藍聯盟駕駛站位置不同時，要分成兩個值，還是在 TeleOp init 時用按鍵選？
        public static final double kDriverForwardHeadingDeg = 0.0;  // TODO: 依駕駛站位置設定，單位 deg，範圍 -180 ~ 180
        public static final double kDriverForwardHeadingRad = Math.toRadians(kDriverForwardHeadingDeg); // deg → rad 只在這裡換算
    }
}
