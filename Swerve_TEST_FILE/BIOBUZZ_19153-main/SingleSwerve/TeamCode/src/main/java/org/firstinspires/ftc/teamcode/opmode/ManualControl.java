package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveModuleState;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.state.WaitForShooter;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystem.Intake;

import java.util.Locale;

/**
 * 手動模式（field-centric + 航向鎖定）
 *
 *   左搖桿：平移        右搖桿 X：旋轉        A：目前車頭設為「前方」
 *   LT：吸球  RT：射球  LB：吐球              dpad ↓：重設速度紀錄
 *   INIT 時：X 選藍方、B 選紅方（跑過自動就沿用自動的聯盟）
 *
 *   RT 會先等飛輪到速、砲台瞄準才送球，最多等 0.7 秒；開始射之後不會中斷，直到放開
 *
 * 檔案分區：
 *   1. 常數
 *   2. 欄位
 *   3. 生命週期
 *   4. 搖桿輸入
 *   5. 航向控制
 *   6. 底盤輸出：6-A 共用 / 6-B Swerve 直驅 / 6-C Mecanum
 *   7. Telemetry
 *   8. 工具方法
 *   9. 內部類別：SpeedStats
 */
@TeleOp(name = "TeleOp")
public class ManualControl extends OpObject {

    // =====================================================================
    // 1. 常數
    // =====================================================================

    private static final double INCH_TO_METER = 0.0254;
    private static final double TRANSLATION_DEADBAND = 0.05;
    private static final double TURN_DEADBAND = 0.08;
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final long SHOOT_MAX_WAIT_NANOS = 700_000_000L; // 等不到準備好就直接射
    private static final double MAX_SPEED_MPS = DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
    private static final double MAX_OMEGA_RAD_PER_SEC = DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond;
    // * deg → rad 只在這裡換算一次
    private static final double HEADING_HOLD_TOLERANCE_RAD = Math.toRadians(OIConstants.kHeadingHoldToleranceDeg);

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private SwerveModule[] modules;          // 四顆模組（FL, FR, BL, BR）；Mecanum 或底盤停用時為 null
    private TelemetryManager panelsTelemetry;
    private boolean started = false;
    private long lastLoopNanos = 0L;

    // 射球
    private long shootPressedNanos = 0L;     // 按下 RT 的時間；0 = 沒按
    private boolean feeding = false;         // 這次按下 RT 之後是否已開始送球

    // 搖桿目標與加減速後的目前指令（-1 ~ 1，駕駛座標：前、左、逆時針為正）
    private double targetFwd, targetStr, targetTurn;
    private double curFwd, curStr, curTurn;

    // 航向
    private double headingOffsetRad;         // 駕駛「往前推」對應的場地方向
    private double targetHeadingRad;
    private boolean wasTurning = false;      // 上一圈旋轉指令是否還沒歸零

    // Swerve 輪向
    private double moveDirFwd, moveDirStr;   // 最後一次平移指令的方向（單位向量，駕駛座標）
    private final double[] wheelAnglesRad = new double[4];
    private final double[] wheelPowers = new double[4];

    private final SpeedStats speedStats = new SpeedStats();

    // =====================================================================
    // 3. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        started = false;
        feeding = false;
        shootPressedNanos = 0L;
    }

    @Override
    public void InitLoop() {
        // ! START + B 是 Driver Station 指定手把的組合鍵，不能當成選紅方
        if (gamepad1.x) OpModeStorage.team = OpModeStorage.Team.Blue;
        if (gamepad1.b && !gamepad1.start) OpModeStorage.team = OpModeStorage.Team.Red;
        telemetry.clear();
        telemetry.addData("聯盟", OpModeStorage.team == OpModeStorage.Team.Blue ? "藍（按 B 改紅）" : "紅（按 X 改藍）");
        telemetry.addData("起始位置", "(%.0f, %.0f) in，%.0f°", OpModeStorage.lastPose.x(), OpModeStorage.lastPose.y(),
                Math.toDegrees(OpModeStorage.lastPose.heading()));
    }

    @Override
    public void Start() {
        Follower follower = Drivetrain.getInstance().getFollower();
        if (follower == null) {
            return;
        }
        // 3-1 從上一個 OpMode 結束的位置接續
        follower.setPose(OpModeStorage.lastPose);
        follower.update();

        // 3-2 指令歸零
        targetFwd = targetStr = targetTurn = 0.0;
        curFwd = curStr = curTurn = 0.0;
        moveDirFwd = moveDirStr = 0.0;
        wasTurning = false;
        headingOffsetRad = OpModeStorage.driverForwardRad();
        // ! 不可用 follower.pose()：剛 setPose() 時 Pinpoint 可能還回傳舊朝向，開場車子會自己轉
        targetHeadingRad = SwerveModule.angleWrap(OpModeStorage.lastPose.heading());

        // 3-3 Swerve：改由這個 OpMode 直接輸出模組
        modules = Constants.getSwerveModules();
        if (modules != null) {
            Drivetrain.getInstance().setDirectDriveMode(true);
            for (int i = 0; i < 4; i++) {
                modules[i].update();
                wheelAnglesRad[i] = modules[i].getTurningPosition();
                // ! Pedro 的 Swerve 建構與 stop() 都會設成 FLOAT，直驅模式要自己改回 BRAKE，
                // ! 否則放開搖桿、功率歸零後車子會一直滑行
                modules[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
        }
        lastLoopNanos = System.nanoTime();
        resetSpeedStats();
        started = true;
    }

    @Override
    public void Loop() {
        Follower follower = Drivetrain.getInstance().getFollower();
        long now = System.nanoTime();
        double dt = Math.min(0.1, (now - lastLoopNanos) * 1e-9);
        lastLoopNanos = now;

        updateIntake();
        if (follower == null) {
            logDrivetrainMissing();
            return;
        }

        // * 先更新定位：座標轉換與航向控制都用這一圈的朝向，不會慢一圈
        Drivetrain.getInstance().updateLocalizerForDirectDrive();
        double currentHeadingRad = follower.pose().heading();
        readDriveSticks(currentHeadingRad);
        speedStats.update(Math.hypot(follower.velocity().vx, follower.velocity().vy),
                targetFwd != 0.0 || targetStr != 0.0);
        logDrive(follower.pose());
        drive(follower, currentHeadingRad, dt);
    }

    @Override
    public void Stop() {
        Follower follower = Drivetrain.getInstance().getFollower();
        // * 存下位置，中途重開 TeleOp 時才不會跳回自動結束的位置
        if (started && follower != null) {
            OpModeStorage.lastPose = follower.pose();
        }
        started = false;
        modules = null; // 馬達由 Drivetrain.Stop() 統一停止
    }

    // =====================================================================
    // 4. 搖桿輸入
    // =====================================================================

    private void readDriveSticks(double currentHeadingRad) {
        if (gamepad1.aWasPressed()) {
            headingOffsetRad = currentHeadingRad;
            targetHeadingRad = SwerveModule.angleWrap(currentHeadingRad);
            curTurn = 0.0;
            wasTurning = false;
        }
        if (gamepad1.dpadDownWasPressed()) {
            resetSpeedStats();
        }
        // 搖桿往前 / 往左是負值，所以取負號
        targetFwd = deadband(-gamepad1.left_stick_y, TRANSLATION_DEADBAND);
        targetStr = deadband(-gamepad1.left_stick_x, TRANSLATION_DEADBAND);
        targetTurn = deadband(-gamepad1.right_stick_x, TURN_DEADBAND);
    }

    private void updateIntake() {
        boolean shooting = gamepad1.right_trigger > TRIGGER_THRESHOLD && gamepad1.left_trigger <= TRIGGER_THRESHOLD;
        if (!shooting) {
            shootPressedNanos = 0L;
            feeding = false;
        }
        if (gamepad1.left_trigger > TRIGGER_THRESHOLD) {
            Intake.setMode(Intake.Mode.INTAKE);
        } else if (shooting) {
            Intake.setMode(readyToFeed() ? Intake.Mode.SHOOT : Intake.Mode.IDLE);
        } else if (gamepad1.left_bumper) {
            Intake.setMode(Intake.Mode.OUT);
        } else {
            Intake.setMode(Intake.Mode.IDLE);
        }
    }

    /** 按住 RT 時每圈呼叫：準備好或等太久就開始送球 */
    private boolean readyToFeed() {
        long now = System.nanoTime();
        if (shootPressedNanos == 0L) shootPressedNanos = now;
        // * 開始送球後就不再檢查：每射一球飛輪都會掉速，一直檢查會送一下停一下
        if (!feeding) feeding = WaitForShooter.isReady() || now - shootPressedNanos > SHOOT_MAX_WAIT_NANOS;
        return feeding;
    }

    // =====================================================================
    // 5. 航向控制
    // =====================================================================

    /** 依旋轉指令推進目標航向；旋轉指令剛歸零時改成鎖定「自然停下的位置」 */
    private void updateTargetHeading(double currentHeadingRad, double omegaRadPerSec, double dt) {
        boolean turning = curTurn != 0.0;
        if (turning) {
            double leadRad = SwerveModule.angleWrap(
                    targetHeadingRad + curTurn * OIConstants.kMaxTurnRateRadPerSec * dt - currentHeadingRad);
            leadRad = clamp(leadRad, OIConstants.kMaxHeadingLeadRad);
            targetHeadingRad = SwerveModule.angleWrap(currentHeadingRad + leadRad);
        } else if (wasTurning) {
            // * 照目前轉速自然停下的位置，不去追之前累積的超前角度
            targetHeadingRad = SwerveModule.angleWrap(
                    currentHeadingRad + omegaRadPerSec * OIConstants.kHeadingLookaheadSec);
        }
        wasTurning = turning;
    }

    /** 航向控制：前饋 + PD，回傳旋轉功率 -1 ~ 1 */
    private double calculateHeadingTurn(double currentHeadingRad, double omegaRadPerSec) {
        double targetRateRad = curTurn * OIConstants.kMaxTurnRateRadPerSec; // 鎖航向時為 0

        // 5-1 誤差扣掉「角速度落差 × 前瞻時間」
        // ! 前瞻與 D 項都要用（實際 − 目標）轉速。用實際轉速的話，正常旋轉也會被當成超速煞住，
        // ! 誤差得堆到很大才轉得動，放開搖桿後車子還會再轉這一大段
        double errorRad = SwerveModule.angleWrap(targetHeadingRad - currentHeadingRad);
        double excessRateRad = omegaRadPerSec - targetRateRad;
        double effectiveErrorRad = SwerveModule.angleWrap(errorRad - excessRateRad * OIConstants.kHeadingLookaheadSec);

        // 5-2 停在原地且誤差很小 → 不修正
        // ! 不加死區的話，雜訊等級的誤差就會讓四輪一停車就轉去旋轉方向
        boolean stationary = targetFwd == 0.0 && targetStr == 0.0 && curFwd == 0.0 && curStr == 0.0;
        if (stationary && targetRateRad == 0.0
                && Math.abs(errorRad) < HEADING_HOLD_TOLERANCE_RAD
                && Math.abs(effectiveErrorRad) < HEADING_HOLD_TOLERANCE_RAD) {
            return 0.0;
        }

        // 5-3 前饋（目標轉速 / 全速自轉轉速）+ PD
        // ! 一定要限制在 ±1：超過的部分物理上做不到，只會在正規化時把平移壓掉
        return clamp(targetRateRad / MAX_OMEGA_RAD_PER_SEC
                + Config.teleopHeadingPID.calculate(targetHeadingRad, effectiveErrorRad, excessRateRad), 1.0);
    }

    // =====================================================================
    // 6-A. 底盤輸出：共用（加減速限制 → 目標航向 → 依底盤輸出）
    // =====================================================================

    private void drive(Follower follower, double currentHeadingRad, double dt) {
        curFwd = stepToward(curFwd, targetFwd, dt);
        curStr = stepToward(curStr, targetStr, dt);
        curTurn = stepToward(curTurn, targetTurn, dt);

        double omegaRadPerSec = follower.velocity().omega;
        updateTargetHeading(currentHeadingRad, omegaRadPerSec, dt);

        if (modules != null) {
            driveSwerve(currentHeadingRad - headingOffsetRad,
                    calculateHeadingTurn(currentHeadingRad, omegaRadPerSec));
        } else {
            driveMecanum(follower, currentHeadingRad, omegaRadPerSec);
        }
    }

    // =====================================================================
    // 6-B. 底盤輸出：Swerve 直驅
    // =====================================================================

    private void driveSwerve(double relativeHeadingRad, double headingTurn) {
        // 6-1 輪向：看搖桿「指令方向」，不等加減速
        // * 放開平移搖桿、馬力還沒降到 0 時，保持原本的行進方向，輪子才能順著車子的動量減速
        double dirFwd = targetFwd;
        double dirStr = targetStr;
        double targetMagnitude = Math.hypot(targetFwd, targetStr);
        if (targetMagnitude > 0.0) {
            moveDirFwd = targetFwd / targetMagnitude;
            moveDirStr = targetStr / targetMagnitude;
        } else {
            double curMagnitude = Math.hypot(curFwd, curStr);
            dirFwd = moveDirFwd * curMagnitude;
            dirStr = moveDirStr * curMagnitude;
        }
        SwerveModuleState[] steerStates = toWheelStates(dirFwd, dirStr, headingTurn, relativeHeadingRad);
        for (int i = 0; i < 4; i++) {
            // ! 輪速太小時不更新輪向：減速到最後一步時剩餘平移跟朝向雜訊差不多大，算出來的方向是隨機的
            if (Math.abs(steerStates[i].speedMetersPerSecond) > OIConstants.kMinSteerSpeedRatio * MAX_SPEED_MPS) {
                wheelAnglesRad[i] = steerStates[i].angle.getRadians();
            }
        }

        // 6-2 馬力：加減速後的指令投影到輪向，再四輪一起正規化
        // * 電壓補償在正規化之前乘，四輪比例才不會變。
        // * 只補低電壓（倍率最小 1.0）：滿電時不降功率，推到底就是全速
        double voltageScale = Math.max(1.0, Constants.getVoltageScale());
        SwerveModuleState[] powerStates = toWheelStates(curFwd, curStr, headingTurn, relativeHeadingRad);
        double maxAbsPower = 1.0;
        for (int i = 0; i < 4; i++) {
            wheelPowers[i] = voltageScale * powerStates[i].speedMetersPerSecond / MAX_SPEED_MPS
                    * Math.cos(powerStates[i].angle.getRadians() - wheelAnglesRad[i]);
            maxAbsPower = Math.max(maxAbsPower, Math.abs(wheelPowers[i]));
        }

        // 6-3 輸出：輪子還沒轉到位時，四輪一起降功率
        double outputScale = updateAlignScale() / maxAbsPower;
        for (int i = 0; i < 4; i++) {
            modules[i].setDesiredPower(wheelAnglesRad[i], wheelPowers[i] * outputScale, false);
        }
    }

    /** 駕駛座標指令（-1 ~ 1）→ 四輪速度與方向；relativeHeadingRad = 車頭相對駕駛前方的角度 */
    private static SwerveModuleState[] toWheelStates(double fwd, double str, double turn, double relativeHeadingRad) {
        double cos = Math.cos(relativeHeadingRad);
        double sin = Math.sin(relativeHeadingRad);
        return DriveConstants.kDriveKinematics.toSwerveModuleStates(new ChassisSpeeds(
                (fwd * cos + str * sin) * MAX_SPEED_MPS,
                (-fwd * sin + str * cos) * MAX_SPEED_MPS,
                turn * MAX_OMEGA_RAD_PER_SEC));
    }

    /** 讀四顆轉向編碼器，回傳驅動倍率：最大輪向誤差 0° → 1.0，90° → kMinAlignDriveScale（線性） */
    private double updateAlignScale() {
        double maxErrorRad = 0.0;
        for (int i = 0; i < 4; i++) {
            modules[i].update();
            // * 編碼器 FAULT 或轉向卡住的模組自己會停，角度也不可信，不能讓它拖慢其他三輪
            if (!modules[i].isEncoderHealthy() || modules[i].isTurnStalled()) continue;
            double errorRad = Math.abs(SwerveModule.angleWrap(wheelAnglesRad[i] - modules[i].getTurningPosition()));
            // 差超過 90° 時模組會反轉驅動，只需要轉補角
            maxErrorRad = Math.max(maxErrorRad, Math.min(errorRad, Math.PI - errorRad));
        }
        return 1.0 - (1.0 - OIConstants.kMinAlignDriveScale) * maxErrorRad / (Math.PI / 2.0);
    }

    // =====================================================================
    // 6-C. 底盤輸出：Mecanum（交給 Pedro）
    // =====================================================================

    private void driveMecanum(Follower follower, double currentHeadingRad, double omegaRadPerSec) {
        double lookaheadTargetRad = SwerveModule.angleWrap(
                targetHeadingRad - omegaRadPerSec * OIConstants.kHeadingLookaheadSec);
        DrivePowers powers = ManualDrive.fieldCentric(curFwd, curStr, 0.0, currentHeadingRad - headingOffsetRad);
        powers = ManualDrive.headingLock(follower, Config.teleopHeadingPID, powers, lookaheadTargetRad);
        ManualDrive.driveOrHold(follower, powers);
    }

    // =====================================================================
    // 7. Telemetry（10 Hz）
    // =====================================================================

    private void logDrive(Pose pose) {
        if (!Debug.isLogCycle()) {
            return;
        }
        // 7-1 Driver Station
        SpeedStats s = speedStats;
        Pose targetPose = AimTarget.getInstance().getTargetPose();
        if (modules != null) {
            for (SwerveModule module : modules) {
                if (module.isTurnStalled() || !module.isEncoderHealthy()) {
                    Debug.Log("! 輪子", module.getName(), "轉向異常：檢查編碼器線、伺服線、齒輪");
                }
            }
        }
        Debug.Log("pose:(", Math.round(pose.x()), ",", Math.round(pose.y()), ")");
        Debug.Log("targetPose:(", Math.round(targetPose.x()), ",", Math.round(targetPose.y()), ")");
        Debug.Log(String.format(Locale.US, "speed: %.1f in/s (%.2f m/s)", s.speed, s.speed * INCH_TO_METER));
        Debug.Log(String.format(Locale.US, "maxSpeed: %.1f in/s (%.2f m/s) | 0->max: %.2f s",
                s.maxSpeed, s.maxSpeed * INCH_TO_METER, s.timeToMaxSec));
        Debug.Log(String.format(Locale.US, "lastAccel: %.1f in/s in %.2f s (dpad_down 重設)",
                s.runPeakSpeed, s.runTimeToPeakSec));

        // 7-2 Panels
        if (panelsTelemetry == null) {
            return;
        }
        logLoopTiming();
        addPanels("speed_in_s", "%.1f", s.speed);
        addPanels("speed_m_s", "%.2f", s.speed * INCH_TO_METER);
        addPanels("maxSpeed_in_s", "%.1f", s.maxSpeed);
        addPanels("maxSpeed_m_s", "%.2f", s.maxSpeed * INCH_TO_METER);
        addPanels("timeToMaxSec", "%.2f", s.timeToMaxSec);
        addPanels("lastAccelPeak_in_s", "%.1f", s.runPeakSpeed);
        addPanels("lastAccelSec", "%.2f", s.runTimeToPeakSec);
        addPanels("batteryVolts", "%.2f", Constants.getBatteryVolts());
        addPanels("poseX", "%.2f", pose.x());
        addPanels("poseY", "%.2f", pose.y());
        panelsTelemetry.update();
    }

    private void logDrivetrainMissing() {
        if (!Debug.isLogCycle() || panelsTelemetry == null) {
            return;
        }
        logLoopTiming();
        panelsTelemetry.addData("drivetrain", Config.isDrivetrainEnable ? "MISSING" : "DISABLED");
        panelsTelemetry.update();
    }

    private void logLoopTiming() {
        addPanels("loopMs", "%.2f", getLoopMs());
        addPanels("avgLoopMs", "%.2f", getAvgLoopMs());
        addPanels("maxLoopMs", "%.2f", getMaxLoopMs());
        addPanels("loopHz", "%.0f", getLoopHz());
    }

    private void addPanels(String key, String format, double value) {
        panelsTelemetry.addData(key, String.format(Locale.US, format, value));
    }

    private void resetSpeedStats() {
        speedStats.reset();
        resetMaxLoopMs();
    }

    // =====================================================================
    // 8. 工具方法
    // =====================================================================

    private static double deadband(double value, double threshold) {
        return Math.abs(value) > threshold ? value : 0.0;
    }

    private static double clamp(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }

    /** 讓 now 往 target 靠近：遠離 0 用加速上限，靠近 0 用減速上限 */
    private static double stepToward(double now, double target, double dt) {
        double maxDecelStep = OIConstants.kDecelLimitPerSec * dt;
        // * 反向推桿：先減速到 0（減速上限），下一圈才往反方向加速
        if (now * target < 0.0) {
            return (Math.abs(now) <= maxDecelStep) ? 0.0 : now - Math.signum(now) * maxDecelStep;
        }
        double maxStep = (Math.abs(target) < Math.abs(now)) ? maxDecelStep : OIConstants.kAccelLimitPerSec * dt;
        return now + clamp(target - now, maxStep);
    }

    // =====================================================================
    // 9. 內部類別
    // =====================================================================

    /** 速度紀錄與「靜止 → 最大速度」計時（速度單位 in/s） */
    private static final class SpeedStats {
        double speed;
        double maxSpeed;
        double timeToMaxSec;
        double runPeakSpeed;      // 最近一次起步的最高速
        double runTimeToPeakSec;
        private boolean wasStationary;
        private boolean timing;   // 是否正在計時一次起步
        private long startNanos;

        void reset() {
            speed = maxSpeed = timeToMaxSec = runPeakSpeed = runTimeToPeakSec = 0.0;
            wasStationary = true;
            timing = false;
            startNanos = 0L;
        }

        void update(double newSpeed, boolean stickMoved) {
            speed = newSpeed;
            boolean stationary = speed < OIConstants.kStopSpeedInPerSec;
            // 9-1 靜止時推桿，或靜止後被推動 → 開始計時；靜止且沒推桿 → 取消
            if (!timing && (stationary ? stickMoved : wasStationary)) {
                timing = true;
                startNanos = System.nanoTime();
                runPeakSpeed = speed;
                runTimeToPeakSec = 0.0;
            } else if (stationary && !stickMoved) {
                timing = false;
            }
            wasStationary = stationary;
            if (stationary) {
                return;
            }
            // 9-2 更新最高速
            double elapsedSec = (System.nanoTime() - startNanos) * 1e-9;
            if (timing && speed > runPeakSpeed) {
                runPeakSpeed = speed;
                runTimeToPeakSec = elapsedSec;
            }
            if (speed > maxSpeed) {
                maxSpeed = speed;
                if (timing) timeToMaxSec = elapsedSec;
            }
        }
    }
}
