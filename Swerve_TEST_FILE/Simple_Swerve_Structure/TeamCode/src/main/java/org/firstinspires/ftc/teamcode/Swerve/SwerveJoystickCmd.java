package org.firstinspires.ftc.teamcode.Swerve;

import java.util.function.Supplier;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.command.CommandBase;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.gamepad.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.Swerve.auto.AutoMath;

/**
 * FTC 版 Swerve 搖桿駕駛
 *
 *   從 FRC 的 SwerveJoystickCmd（Command-based）移植過來，
 *   改接 SolversLib 的 CommandBase；旋轉用 SolversLib SlewRateLimiter，
 *   平移改用 VectorSlewRateLimiter（2D 向量限制，加減速時方向不變）。
 *   原本自寫的版本以註解保留在原位置，標示 [原自寫]。
 *
 * 按鍵配置（跟 Swerve_TeleOp 一致）：
 *   A          重設駕駛視角（swerve.resetDriverForward()：車頭現在朝駕駛手的前方）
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
 *       if (gamepad1.aWasPressed()) {                               // A：重設駕駛視角
 *           swerve.resetDriverForward();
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
 * 駕駛視角（field-centric 才有作用，見 4-5）：
 *   搖桿的 (往前, 往左) 向量先轉 +kDriverForwardHeadingDeg，變成場地座標，再交給底盤
 *   kDriverForwardHeadingDeg = 0 時不轉，跟舊版完全相同；robot-centric 不受影響
 *
 * 檔案分區：
 *   1. 欄位：底盤與輸入、駕駛視角
 *   2. 欄位：加速度限制器、loop 計時、速度百分比、heading hold 狀態
 *   3. 建構子
 *   4. 生命週期（initialize / execute / end / isFinished）
 *   5. 速度百分比（dpad 調速）、駕駛視角 getter
 *   5-1 工具方法
 *   6. SlewRateLimiter（[原自寫]，已改用 SolversLib 版本）
 *   7. Heading hold（放開旋轉搖桿後鎖住車頭方向）
 *   7-1 Heading hold 調參介面（PidfLiveTuner 用）
 */
public class SwerveJoystickCmd extends CommandBase {

    // =====================================================================
    // 1. 欄位：底盤與輸入
    // =====================================================================

    private final SwerveSubsystem swerveSubsystem;
    private final Supplier<Double> xSpdFunction, ySpdFunction, turningSpdFunction;
    private final Supplier<Boolean> fieldOrientedFunction;

    // 1-1 駕駛視角：駕駛手「搖桿往前」對應的場地朝向 (rad)
    // * 由 SwerveSubsystem 換算（deg → rad 只在那裡換算一次），建構子讀一次
    private final double driverForwardRad;
    private final double driverForwardCos;
    private final double driverForwardSin;

    // =====================================================================
    // 2. 欄位：加速度限制器
    //    平移：VectorSlewRateLimiter（x、y 一起限制，方向不會在加減速途中改變）
    //    旋轉：SolversLib SlewRateLimiter（沒有 reset()，所以不設 final，在 initialize() 重新建立）
    // =====================================================================

    private final VectorSlewRateLimiter translationLimiter =
            new VectorSlewRateLimiter(DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
    private SlewRateLimiter turningLimiter;

    // [原版] x、y 各自限制：斜向起步 / 煞車時方向會變，輪子邊加減速邊轉向
    // private SlewRateLimiter xLimiter, yLimiter;

    // 2-0-1 起步對齊門檻（deg → rad 只在這裡換算一次，見 Constants OIConstants 5-5）
    private static final double kDriveAlignToleranceRad = Math.toRadians(OIConstants.kDriveAlignToleranceDeg);

    // 2-0 loop 計時：給平移限制器的 dt，也給 drive() 做邊轉邊走補償
    private final ElapsedTime loopTimer = new ElapsedTime();

    // 2-1 速度百分比（全速 = 100%），TeleOp 用 dpad 調整
    private double driveSpeedPercent = OIConstants.kDriveSpeedStartPercent; // 平移
    private double turnSpeedPercent = OIConstants.kTurnSpeedStartPercent;   // 旋轉

    // 2-2 Heading hold 狀態
    // * 調參值放在 HeadingHoldGains（deg → rad 只在 HeadingHoldGains.defaults() 換算一次）
    // * TeleOp 用 OIConstants 的預設值；PidfLiveTuner 會傳自己的一份，執行中修改
    private final HeadingHoldGains holdGains;
    private boolean headingHoldEnabled = OIConstants.kHeadingHoldEnabledDefault; // B 鍵切換
    private boolean holdingHeading = false;    // true = 目前正在鎖方向
    private double holdTargetRad = 0.0;        // 單位 rad：要鎖住的車頭方向
    private final ElapsedTime releaseTimer = new ElapsedTime(); // 放開旋轉搖桿（且限制器歸零）後經過的時間
    private double lastTurnOutputRadPerSec = 0.0;  // 單位 rad/s：上一圈送給底盤的旋轉速度（調參記錄用）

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
        this(swerveSubsystem, xSpdFunction, ySpdFunction, turningSpdFunction, fieldOrientedFunction,
                HeadingHoldGains.defaults());
    }

    /**
     * 指定 heading hold 調參值（PidfLiveTuner 用，執行中改 holdGains 下一圈就生效）
     */
    public SwerveJoystickCmd(SwerveSubsystem swerveSubsystem,
                             Supplier<Double> xSpdFunction, Supplier<Double> ySpdFunction,
                             Supplier<Double> turningSpdFunction,
                             Supplier<Boolean> fieldOrientedFunction,
                             HeadingHoldGains holdGains) {
        this.holdGains = holdGains;
        this.swerveSubsystem = swerveSubsystem;
        this.xSpdFunction = xSpdFunction;
        this.ySpdFunction = ySpdFunction;
        this.turningSpdFunction = turningSpdFunction;
        this.fieldOrientedFunction = fieldOrientedFunction;
        this.driverForwardRad = swerveSubsystem.getDriverForwardHeadingRad();
        this.driverForwardCos = Math.cos(driverForwardRad);
        this.driverForwardSin = Math.sin(driverForwardRad);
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
        loopTimer.reset();

        // [原自寫]
        // xLimiter.reset(0.0);
        // yLimiter.reset(0.0);
        // turningLimiter.reset(0.0);
    }

    /** 每個 loop 呼叫一次（一般 OpMode 記得先呼叫 swerveSubsystem.periodic()） */
    @Override
    public void execute() {
        // 4-0 這一圈的時間（上一次 execute → 這一次）
        double dtSec = loopTimer.seconds();
        loopTimer.reset();

        // 4-1 讀取即時搖桿輸入
        double xSpeed = xSpdFunction.get();
        double ySpeed = ySpdFunction.get();
        double turningSpeed = turningSpdFunction.get();

        // 4-2 死區
        xSpeed = applyDeadband(xSpeed);
        ySpeed = applyDeadband(ySpeed);
        turningSpeed = applyDeadband(turningSpeed);
        boolean rawTurningIsZero = (turningSpeed == 0.0);

        // 4-2-1 平移向量長度限制在 1（手把斜推會超過 1，低速檔斜走會比直走快）
        double[] clamped = VectorSlewRateLimiter.clampToUnitCircle(xSpeed, ySpeed);
        xSpeed = clamped[0];
        ySpeed = clamped[1];

        // 4-3 限制加速度讓駕駛更平順，再換算成實際速度（× 速度百分比）
        // * 百分比乘在限制器之後：dpad 調速會立刻生效，不會被加速度限制拖慢
        // * 平移用 2D 向量限制：斜向起步 / 煞車都沿直線，輪子不用中途轉向
        double driveScale = driveSpeedPercent / 100.0;
        double turnScale = turnSpeedPercent / 100.0;
        // * 起步對齊：輪子還沒轉到位（任一顆誤差 > 門檻）時速度不再變大，避免邊轉邊推走成圓弧
        // * OIConstants.kDriveAlignEnabled = false 時不檢查，跟原本行為完全相同
        boolean wheelsMisaligned = OIConstants.kDriveAlignEnabled
                && swerveSubsystem.getMaxModuleAngleErrorRad() > kDriveAlignToleranceRad;
        translationLimiter.calculate(xSpeed, ySpeed, dtSec, wheelsMisaligned);
        xSpeed = translationLimiter.getX() * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond * driveScale;
        ySpeed = translationLimiter.getY() * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond * driveScale;
        // [原版] xSpeed = xLimiter.calculate(xSpeed) * ...；ySpeed = yLimiter.calculate(ySpeed) * ...
        turningSpeed = turningLimiter.calculate(turningSpeed)
                * DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond * turnScale;

        // 4-4 Heading hold：旋轉搖桿在死區內 → 自動修正車頭方向
        turningSpeed = applyHeadingHold(turningSpeed, rawTurningIsZero);
        lastTurnOutputRadPerSec = turningSpeed;

        // 4-5 Field-centric：搖桿向量轉 +駕駛視角，變成場地座標（robot-centric 不轉）
        // * 例：駕駛視角 90° 時，搖桿往前 (1, 0) → 場地 +y (0, 1)
        boolean fieldRelative = fieldOrientedFunction.get();
        if (fieldRelative) {
            double fieldXSpeed = xSpeed * driverForwardCos - ySpeed * driverForwardSin;
            double fieldYSpeed = xSpeed * driverForwardSin + ySpeed * driverForwardCos;
            xSpeed = fieldXSpeed;
            ySpeed = fieldYSpeed;
        }

        // 4-6 輸出到底盤（含邊轉邊走補償：用這一圈中間的朝向做場地 → 機器人座標轉換）
        //   SwerveSubsystem.drive() 內部已改用 SolversLib：
        //     ChassisSpeeds.fromFieldRelativeSpeeds(..., 中間朝向)
        //     → kDriveKinematics.toSwerveModuleStates(chassisSpeeds)
        //     → setModuleStates(moduleStates)
        // * dt 跟 Auto 一樣 clamp 到 kMaxControlDtSec，避免第一圈或卡頓的一圈補償過頭
        // ! 只補償 loop 的延遲，補不到 CRServo 轉向的延遲，所以邊轉邊走仍可能微偏
        swerveSubsystem.drive(xSpeed, ySpeed, turningSpeed, fieldRelative, AutoMath.clampDtSec(dtSec));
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

    /** 駕駛視角 (deg)：駕駛手「搖桿往前」對應的場地朝向，給 telemetry 看 */
    public double getDriverForwardDeg() {
        return Math.toDegrees(driverForwardRad);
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

    /** 重設平移 / 旋轉加速度限制器，起始值為 0 */
    private void createLimiters() {
        translationLimiter.reset();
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
     * ! 呼叫 swerve.resetDriverForward() / zeroHeading() / resetOdometry() 之後一定要呼叫，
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
            if (releaseTimer.seconds() < holdGains.delaySec) return turningSpeedRadPerSec;
            holdingHeading = true;
        }

        // 7-3 鎖住：P 控制（誤差 > 0 代表要逆時針轉，omega 也是逆時針為正）
        double errorRad = SwerveModule.angleWrap(holdTargetRad - headingRad);
        // * 誤差很小就不修正：避免車子停著時輪子一直被轉到旋轉方向、來回抖
        if (Math.abs(errorRad) < holdGains.toleranceRad) return 0.0;

        double maxOmega = holdGains.maxOmegaRadPerSec;
        double omegaRadPerSec = holdGains.kP * errorRad;
        return Math.max(-maxOmega, Math.min(maxOmega, omegaRadPerSec));
    }

    // =====================================================================
    // 7-1 Heading hold 調參介面（PidfLiveTuner 用，TeleOp 不需要）
    // =====================================================================

    /** 直接開 / 關 heading hold（不像 toggle 會反轉） */
    public void setHeadingHoldEnabled(boolean enabled) {
        headingHoldEnabled = enabled;
        resetHeadingHold();
    }

    /**
     * 立刻鎖住指定方向（跳過放開搖桿後的等待），用來做「目標步階」測試。
     * ! 旋轉搖桿要在死區內，否則下一圈 7-1 會把鎖定取消。
     *
     * @param targetRad 要鎖住的車頭方向，單位 rad
     */
    public void holdHeadingAt(double targetRad) {
        headingHoldEnabled = true;
        holdingHeading = true;
        holdTargetRad = SwerveModule.angleWrap(targetRad);
    }

    /** 這份 command 正在用的調參值（回傳同一個物件，改了下一圈生效） */
    public HeadingHoldGains getHeadingHoldGains() {
        return holdGains;
    }

    /** 鎖住的目標方向（rad） */
    public double getHeadingHoldTargetRad() {
        return holdTargetRad;
    }

    /** 上一圈送給底盤的旋轉速度（rad/s），含 heading hold 修正 */
    public double getLastTurnOutputRadPerSec() {
        return lastTurnOutputRadPerSec;
    }
}
