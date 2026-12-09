package org.firstinspires.ftc.teamcode.Swerve;

import java.util.function.Supplier;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.command.CommandBase;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.gamepad.SlewRateLimiter;

/**
 * FTC 版 Swerve 搖桿駕駛
 *
 *   從 FRC 的 SwerveJoystickCmd（Command-based）移植過來，
 *   改接 SolversLib 的 CommandBase 與 SlewRateLimiter。
 *   原本自寫的版本以註解保留在原位置，標示 [原自寫]。
 *
 * 按鍵配置（跟 Swerve_TeleOp 一致）：
 *   A          重設陀螺儀（swerve.zeroHeading()）
 *   B          開 / 關 heading hold（toggleHeadingHold()）
 *   LB         切換 Field-centric / Robot-centric（切換 fieldRelative 欄位）
 *   dpad ↑ / ↓ 平移速度 ± 一格（changeDriveSpeedPercent）
 *   dpad → / ← 旋轉速度 ± 一格（changeTurnSpeedPercent）
 *
 * 用法一：一般 LinearOpMode（Swerve_TeleOp 目前的寫法）
 * <pre>
 *   private boolean fieldRelative = true;   // 預設 field-centric
 *
 *   joystickCmd = new SwerveJoystickCmd(swerve,
 *           () -> (double) -gamepad1.left_stick_y,   // 往前（FTC 搖桿往前推是負值）
 *           () -> (double) -gamepad1.left_stick_x,   // 往左（FTC 搖桿往右推是正值）
 *           () -> (double) -gamepad1.right_stick_x,  // 逆時針（FTC 搖桿往右推是正值）
 *           () -> fieldRelative);                    // LB 切換
 *
 *   waitForStart();
 *   joystickCmd.initialize();
 *   while (opModeIsActive()) {
 *       swerve.periodic();                                          // 先更新編碼器 / 陀螺儀 / 里程計
 *       if (gamepad1.aWasPressed()) {                               // A：重設陀螺儀
 *           swerve.zeroHeading();
 *           joystickCmd.resetHeadingHold();                         // ! 一定要一起重設，不然會轉回舊目標
 *       }
 *       if (gamepad1.bWasPressed()) joystickCmd.toggleHeadingHold(); // B：heading hold 開 / 關
 *       if (gamepad1.leftBumperWasPressed()) fieldRelative = !fieldRelative; // LB：切換模式
 *       if (gamepad1.dpadUpWasPressed()) joystickCmd.changeDriveSpeedPercent(+OIConstants.kSpeedStepPercent);
 *       joystickCmd.execute();
 *       telemetry.update();
 *   }
 *   joystickCmd.end(false);
 * </pre>
 *
 * 用法二：CommandOpMode（交給 CommandScheduler，按鍵處理同上）
 * <pre>
 *   swerve.setDefaultCommand(joystickCmd);
 *   // CommandOpMode 會自動呼叫 swerve.periodic() 和這個 Command
 * </pre>
 *
 * 檔案分區：
 *   1. 欄位：底盤與輸入
 *   2. 欄位：加速度限制器、速度百分比、heading hold 狀態
 *   3. 建構子
 *   4. 生命週期（initialize / execute / end / isFinished）
 *   5. 速度百分比（dpad 調速）
 *   5-1 工具方法
 *   6. SlewRateLimiter（[原自寫]，已改用 SolversLib 版本）
 *   7. Heading hold（放開旋轉搖桿後鎖住車頭方向）
 */
public class SwerveJoystickCmd extends CommandBase {

    // =====================================================================
    // 1. 欄位：底盤與輸入
    // =====================================================================

    private final SwerveSubsystem swerveSubsystem;
    private final Supplier<Double> xSpdFunction, ySpdFunction, turningSpdFunction;
    private final Supplier<Boolean> fieldOrientedFunction;

    // =====================================================================
    // 2. 欄位：加速度限制器（SolversLib SlewRateLimiter）
    //    SolversLib 版本沒有 reset()，所以不設 final，在 initialize() 重新建立
    // =====================================================================

    private SlewRateLimiter xLimiter, yLimiter, turningLimiter;

    // 2-1 速度百分比（全速 = 100%），TeleOp 用 dpad 調整
    private double driveSpeedPercent = OIConstants.kDriveSpeedStartPercent; // 平移
    private double turnSpeedPercent = OIConstants.kTurnSpeedStartPercent;   // 旋轉

    // 2-2 Heading hold 狀態
    // * deg → rad 只在這裡換算一次
    private static final double kHeadingHoldToleranceRad = Math.toRadians(OIConstants.kHeadingHoldToleranceDeg);
    private boolean headingHoldEnabled = OIConstants.kHeadingHoldEnabledDefault; // B 鍵切換
    private boolean holdingHeading = false;    // true = 目前正在鎖方向
    private double holdTargetRad = 0.0;        // 單位 rad：要鎖住的車頭方向
    private final ElapsedTime releaseTimer = new ElapsedTime(); // 放開旋轉搖桿（且限制器歸零）後經過的時間

    // =====================================================================
    // 3. SwerveJoystickCmd 建構子
    // =====================================================================

    /**
     * @param xSpdFunction          往前輸入 (-1 ~ 1)
     * @param ySpdFunction          往左輸入 (-1 ~ 1)
     * @param turningSpdFunction    逆時針旋轉輸入 (-1 ~ 1)
     * @param fieldOrientedFunction true = 以場地為準（field-centric）
     */
    public SwerveJoystickCmd(SwerveSubsystem swerveSubsystem,
                             Supplier<Double> xSpdFunction, Supplier<Double> ySpdFunction,
                             Supplier<Double> turningSpdFunction,
                             Supplier<Boolean> fieldOrientedFunction) {
        this.swerveSubsystem = swerveSubsystem;
        this.xSpdFunction = xSpdFunction;
        this.ySpdFunction = ySpdFunction;
        this.turningSpdFunction = turningSpdFunction;
        this.fieldOrientedFunction = fieldOrientedFunction;
        createLimiters();

        // 告訴 CommandScheduler 這個 Command 佔用底盤，避免兩個 Command 同時控制
        addRequirements(swerveSubsystem);

        // [原自寫] FTC 沒有 Scheduler 時不需要 addRequirements，現在改用 SolversLib CommandBase 已接上
    }

    // =====================================================================
    // 4. 生命週期（CommandBase 的方法，CommandScheduler 會自動呼叫；也可手動呼叫）
    // =====================================================================

    /** Command 開始時呼叫：把限制器歸零，避免一開始就暴衝 */
    @Override
    public void initialize() {
        createLimiters();
        resetHeadingHold();

        // [原自寫]
        // xLimiter.reset(0.0);
        // yLimiter.reset(0.0);
        // turningLimiter.reset(0.0);
    }

    /** 每個 loop 呼叫一次（一般 OpMode 記得先呼叫 swerveSubsystem.periodic()） */
    @Override
    public void execute() {
        // 4-1 讀取即時搖桿輸入
        double xSpeed = xSpdFunction.get();
        double ySpeed = ySpdFunction.get();
        double turningSpeed = turningSpdFunction.get();

        // 4-2 死區
        xSpeed = applyDeadband(xSpeed);
        ySpeed = applyDeadband(ySpeed);
        turningSpeed = applyDeadband(turningSpeed);
        boolean rawTurningIsZero = (turningSpeed == 0.0);

        // 4-3 限制加速度讓駕駛更平順，再換算成實際速度（× 速度百分比）
        // * 百分比乘在限制器之後：dpad 調速會立刻生效，不會被加速度限制拖慢
        double driveScale = driveSpeedPercent / 100.0;
        double turnScale = turnSpeedPercent / 100.0;
        xSpeed = xLimiter.calculate(xSpeed) * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond * driveScale;
        ySpeed = yLimiter.calculate(ySpeed) * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond * driveScale;
        turningSpeed = turningLimiter.calculate(turningSpeed)
                * DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond * turnScale;

        // 4-4 Heading hold：旋轉搖桿在死區內 → 自動修正車頭方向
        turningSpeed = applyHeadingHold(turningSpeed, rawTurningIsZero);

        // 4-5 輸出到底盤
        //   SwerveSubsystem.drive() 內部已改用 SolversLib：
        //     ChassisSpeeds.fromFieldRelativeSpeeds(..., getRotation2d())
        //     → kDriveKinematics.toSwerveModuleStates(chassisSpeeds)
        //     → setModuleStates(moduleStates)
        swerveSubsystem.drive(xSpeed, ySpeed, turningSpeed, fieldOrientedFunction.get());
    }

    /** Command 結束（或被中斷）時呼叫 */
    @Override
    public void end(boolean interrupted) {
        swerveSubsystem.stopModules();
    }

    /** 搖桿駕駛永遠不結束 */
    @Override
    public boolean isFinished() {
        return false;
    }

    // =====================================================================
    // 5. 速度百分比（dpad 調速）
    // =====================================================================

    /** 平移速度百分比 ± delta（限制在 kSpeedMinPercent ~ kSpeedMaxPercent） */
    public void changeDriveSpeedPercent(double deltaPercent) {
        driveSpeedPercent = clampSpeedPercent(driveSpeedPercent + deltaPercent);
    }

    /** 旋轉速度百分比 ± delta（限制在 kSpeedMinPercent ~ kSpeedMaxPercent） */
    public void changeTurnSpeedPercent(double deltaPercent) {
        turnSpeedPercent = clampSpeedPercent(turnSpeedPercent + deltaPercent);
    }

    public double getDriveSpeedPercent() {
        return driveSpeedPercent;
    }

    public double getTurnSpeedPercent() {
        return turnSpeedPercent;
    }

    // =====================================================================
    // 5-1 工具方法
    // =====================================================================

    /** 速度百分比限制在最低 ~ 最高之間 */
    private static double clampSpeedPercent(double percent) {
        return Math.max(OIConstants.kSpeedMinPercent, Math.min(OIConstants.kSpeedMaxPercent, percent));
    }

    /** 絕對值小於死區就當作 0 */
    private static double applyDeadband(double value) {
        return Math.abs(value) > OIConstants.kDeadband ? value : 0.0;
    }

    /** 建立（重設）三個加速度限制器，起始值為 0 */
    private void createLimiters() {
        xLimiter = new SlewRateLimiter(DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
        yLimiter = new SlewRateLimiter(DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
        turningLimiter = new SlewRateLimiter(DriveConstants.kTeleDriveMaxAngularAccelerationUnitsPerSecond);
    }

    // =====================================================================
    // 6. SlewRateLimiter
    //    [原自寫] FTC SDK 沒有 WPILib 的 SlewRateLimiter 時自己實作的，
    //    已改用 SolversLib 的 gamepad.SlewRateLimiter。
    // =====================================================================

    // public static class SlewRateLimiter {
    //     private final double rateLimit;
    //     private double prevValue = 0.0;
    //     private long prevTimeNanos = System.nanoTime();
    //
    //     public SlewRateLimiter(double rateLimitPerSecond) {
    //         this.rateLimit = rateLimitPerSecond;
    //     }
    //
    //     /** 6-1 依經過時間，讓輸出往 input 靠近，但不超過允許變化量 */
    //     public double calculate(double input) {
    //         long now = System.nanoTime();
    //         double dt = (now - prevTimeNanos) / 1e9;
    //         prevTimeNanos = now;
    //
    //         double maxChange = rateLimit * dt;
    //         double change = Math.max(-maxChange, Math.min(maxChange, input - prevValue));
    //         prevValue += change;
    //         return prevValue;
    //     }
    //
    //     /** 6-2 重設輸出值與計時 */
    //     public void reset(double value) {
    //         prevValue = value;
    //         prevTimeNanos = System.nanoTime();
    //     }
    // }

    // =====================================================================
    // 7. Heading hold
    //    放開旋轉搖桿後，用 P 控制鎖住當下的車頭方向（被撞、輪子打滑時會自動拉回）
    // =====================================================================

    /** 開 / 關 heading hold（B 鍵） */
    public void toggleHeadingHold() {
        headingHoldEnabled = !headingHoldEnabled;
        resetHeadingHold();
    }

    /**
     * 清掉目前鎖住的方向，等下一次放開搖桿時重新抓目標。
     * ! 呼叫 swerve.zeroHeading() / resetOdometry() 之後一定要呼叫，
     * ! 否則舊目標是舊座標系的角度，車子會突然轉向。
     */
    public void resetHeadingHold() {
        holdingHeading = false;
        releaseTimer.reset();
    }

    public boolean isHeadingHoldEnabled() {
        return headingHoldEnabled;
    }

    /** true = 正在鎖方向（不是等待中） */
    public boolean isHoldingHeading() {
        return holdingHeading;
    }

    /** 鎖住的目標方向（deg），給 telemetry 看 */
    public double getHeadingHoldTargetDeg() {
        return Math.toDegrees(holdTargetRad);
    }

    /**
     * 依搖桿狀態決定旋轉速度
     *
     * @param turningSpeedRadPerSec 搖桿算出來的旋轉速度（已過限制器、乘百分比），單位 rad/s
     * @param turnStickReleased     旋轉搖桿是否在死區內
     * @return 最後要送給底盤的旋轉速度，單位 rad/s
     */
    private double applyHeadingHold(double turningSpeedRadPerSec, boolean turnStickReleased) {
        double headingRad = swerveSubsystem.getHeading();

        // 7-1 關閉，或駕駛正在轉：不鎖，照搖桿輸出
        if (!headingHoldEnabled || !turnStickReleased) {
            holdingHeading = false;
            holdTargetRad = headingRad;
            releaseTimer.reset();
            return turningSpeedRadPerSec;
        }

        // 7-2 剛放開：等限制器減速到 0，再等延遲時間，期間目標一直跟著目前朝向
        // * 這樣車子靠慣性多轉的角度會被接受，不會被拉回放開搖桿那一刻的方向
        if (!holdingHeading) {
            holdTargetRad = headingRad;
            if (turningSpeedRadPerSec != 0.0) releaseTimer.reset(); // 限制器還在減速
            if (releaseTimer.seconds() < OIConstants.kHeadingHoldDelaySec) return turningSpeedRadPerSec;
            holdingHeading = true;
        }

        // 7-3 鎖住：P 控制（誤差 > 0 代表要逆時針轉，omega 也是逆時針為正）
        double errorRad = SwerveModule.angleWrap(holdTargetRad - headingRad);
        // * 誤差很小就不修正：避免車子停著時輪子一直被轉到旋轉方向、來回抖
        if (Math.abs(errorRad) < kHeadingHoldToleranceRad) return 0.0;

        double maxOmega = OIConstants.kHeadingHoldMaxAngularSpeedRadiansPerSecond;
        double omegaRadPerSec = OIConstants.kHeadingHoldP * errorRad;
        return Math.max(-maxOmega, Math.min(maxOmega, omegaRadPerSec));
    }
}
