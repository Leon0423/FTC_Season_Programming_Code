package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

import java.util.Arrays;
import java.util.Locale;

/**
 * 飛輪與砲台的測試
 * ! 砲台要先量「正中間」與「兩端」（Rig.mark）才能測：角度都從正中間算，而且只在兩端之間轉，才不會把線扯斷
 */
final class MechanismTests {

    // ! 網頁看到「相反」兩個字，就會出現「改好它」的按鈕，改字要一起改
    private static final String kBackwards = "砲台轉的方向跟角度相反：到「量正中間與兩端」按「往左 3°」，再按「改好它」";

    private MechanismTests() {
    }

    // =====================================================================
    // 1. Rig：找硬體、記參數
    // =====================================================================

    /** 機構只能掛在 OpObject 上，調參程式不是 OpObject，所以用這個空的代替 */
    private static final class Host extends OpObject {
        @Override
        public void Init() {
        }

        @Override
        public void Start() {
        }

        @Override
        public void Loop() {
        }

        @Override
        public void Stop() {
        }
    }

    static final class Rig {

        // 1-1 找不到、或不能調的是 null，網頁會跳過那一章
        final Flywheel flywheel;
        final Turret turret;
        final Intake intake = new Intake();     // 送球用

        // 1-2 目前的參數，單位見 SubsystemConstants
        double flywheelP = FlywheelConstants.kP, flywheelF = FlywheelConstants.kF;
        double turretP = TurretConstants.kP, turretD = TurretConstants.kD;
        double turretF = TurretConstants.kF, turretV = TurretConstants.kV;
        double turretDeadbandDeg = TurretConstants.kDeadbandDeg, turretMaxPower = TurretConstants.kMaxPower;

        // 1-3 砲台的零點與兩端極限，單位 deg，見 TurretConstants 6-3
        double turretOffsetDeg = TurretConstants.kEncoderOffsetDeg;
        double turretMinDeg = TurretConstants.kMinAngleDeg, turretMaxDeg = TurretConstants.kMaxAngleDeg;
        private double turretStartPower = 0.15;                   // 推得動的功率

        // 1-4 量正中間與兩端：[0] = 正中間，[1]、[2] = 兩端（哪個先量都可以）
        private static final double kMinSideDeg = 30.0;           // 兩端離正中間至少要這麼遠
        private static final double kMaxSpanDeg = 355.0;          // 再大就快要轉一整圈
        private static final double kJumpRad = Math.toRadians(60.0);
        private final double[] markDeg = {Double.NaN, Double.NaN, Double.NaN};
        private final double[] markRawDeg = new double[3], markVolts = new double[3];
        private String markProblem = "";                          // 兩端都記了但不能用的原因
        private double lastRawRad = Double.NaN, sweepRad = 0.0;
        private double steadySweepRad = 0.0;
        private double minSweepRad = 0.0, maxSweepRad = 0.0;      // 單位 rad：OpMode 開始後轉過的範圍
        private boolean jumped = false;

        Rig(HardwareMap hardwareMap, boolean simulated) {
            if (simulated) {
                turretMinDeg = -180.0;
                turretMaxDeg = 180.0;
            }
            Host host = new Host();
            host.hardwareMap = hardwareMap;
            Flywheel wheel = null;
            if (hardwareMap.tryGet(DcMotorEx.class, FlywheelConstants.kMotorName) != null) {
                wheel = new Flywheel(null);
                host.RegisterBehavior(wheel);
                host.RegisterBehavior(intake);
                wheel.Init();
                intake.Init();
            }
            flywheel = wheel;
            Turret turning = null;
            if (TurretConstants.kType == TurretConstants.Type.CR
                    && hardwareMap.tryGet(CRServo.class, TurretConstants.kServoName) != null) {
                turning = new Turret(null, TurretConstants.kMain);
                host.RegisterBehavior(turning);
                turning.Init();
            }
            turret = turning != null && turning.canTune() ? turning : null;
            applyGains();
        }

        void applyGains() {
            if (flywheel != null) flywheel.setPidf(flywheelP, flywheelF);
            if (turret == null) return;
            turret.setGains(turretP, turretD, turretF, turretV);
            turret.setLimits(turretDeadbandDeg, turretMaxPower);
            turret.setRange(turretOffsetDeg, turretMinDeg, turretMaxDeg);
        }

        // ── 量正中間與兩端 ──────────────────────────────────────────────

        /** 每圈都要呼叫（測試中也要）：連續累計砲台轉了多少 */
        void trackTurret() {
            if (turret == null) return;
            double rawRad = Math.toRadians(turret.getRawDeg());
            if (Double.isNaN(lastRawRad)) lastRawRad = rawRad;
            double movedRad = SwerveMath.angleWrapRad(rawRad - lastRawRad);
            jumped = !jumped && Math.abs(movedRad) > kJumpRad;
            if (jumped) return;
            lastRawRad = rawRad;
            sweepRad += movedRad * TurretConstants.kEncoderDirection / TurretConstants.kEncoderGearRatio;
            steadySweepRad += (sweepRad - steadySweepRad) * 0.08;
            minSweepRad = Math.min(minSweepRad, sweepRad);
            maxSweepRad = Math.max(maxSweepRad, sweepRad);
        }

        /** 記下現在的位置 */
        void mark(int point) {
            double rawRad = lastRawRad + (steadySweepRad - sweepRad) * TurretConstants.kEncoderDirection * TurretConstants.kEncoderGearRatio;
            if (point == 0) {
                markDeg[1] = markDeg[2] = Double.NaN;
                maxSweepRad -= steadySweepRad;
                minSweepRad -= steadySweepRad;
                sweepRad -= steadySweepRad;
                steadySweepRad = 0.0;
            }
            markDeg[point] = Math.toDegrees(steadySweepRad);
            markRawDeg[point] = (Math.toDegrees(rawRad) + 360.0) % 360.0;
            markVolts[point] = turret.getEncoderVolts();
            markProblem = "";
            if (Double.isNaN(markDeg[1]) || Double.isNaN(markDeg[2])) return;
            double min = round1(Math.min(markDeg[1], markDeg[2])), max = round1(Math.max(markDeg[1], markDeg[2]));
            markProblem = rangeProblem(min, max);
            if (!markProblem.isEmpty()) return;
            turretOffsetDeg = round1(markRawDeg[0]) % 360.0;
            turretMinDeg = min;
            turretMaxDeg = max;
            applyGains();
        }

        boolean hasCenterMark() {
            return !Double.isNaN(markDeg[0]);
        }

        boolean hasTurretRange() {
            return turretMaxDeg - turretMinDeg < 360.0;
        }

        /** 這組極限不能用的原因 */
        static String rangeProblem(double minDeg, double maxDeg) {
            if (minDeg > -kMinSideDeg || maxDeg < kMinSideDeg) {
                return String.format(Locale.US, "兩端要在正中間的不同邊，而且都離正中間 %.0f° 以上", kMinSideDeg);
            }
            return maxDeg - minDeg <= kMaxSpanDeg ? ""
                    : String.format(Locale.US, "兩端相差 %.0f°，最多 %.0f°：從正中間重新量一次", maxDeg - minDeg, kMaxSpanDeg);
        }

        private static double round1(double value) {
            return Math.round(value * 10.0) / 10.0;
        }

        /** 測試時離這一端留多少（單位 deg）：衝過頭才不會撞到底 */
        private static double marginDeg(double endDeg) {
            return Math.min(20.0, Math.abs(endDeg) / 4.0);
        }

        double turretLowDeg() {
            return turretMinDeg + marginDeg(turretMinDeg);
        }

        double turretHighDeg() {
            return turretMaxDeg - marginDeg(turretMaxDeg);
        }

        /** 給網頁的 JSON 欄位：量正中間與兩端的進度 */
        String marksText() {
            StringBuilder sb = new StringBuilder(String.format(Locale.US, "\"turretLowDeg\":%.1f,\"turretHighDeg\":%.1f,"
                    + "\"turretMarkProblem\":%s,\"turretMarks\":[", turretLowDeg(), turretHighDeg(), TunerHttpServer.quote(markProblem)));
            for (int i = 0; i < 3; i++) {
                sb.append(i == 0 ? "" : ",").append(Double.isNaN(markDeg[i]) ? "null" : String.format(Locale.US,
                        "{\"deg\":%.1f,\"rawDeg\":%.1f,\"volts\":%.3f}", markDeg[i], markRawDeg[i], markVolts[i]));
            }
            return sb.append(']').toString();
        }

        /** 全部停下來 */
        void stop() {
            if (flywheel != null) {
                flywheel.Stop();
                intake.Stop();
            }
            if (turret != null) turret.Stop();
        }

        /** 給網頁的 JSON 欄位 */
        static String gainsText(double flywheelP, double flywheelF, double turretP, double turretD,
                                double turretF, double turretV, double deadbandDeg, double maxPower, double offsetDeg, double minDeg, double maxDeg) {
            return String.format(Locale.US, "\"flywheelP\":%.1f,\"flywheelF\":%.3f,\"turretP\":%.3f,"
                            + "\"turretD\":%.4f,\"turretF\":%.3f,\"turretV\":%.4f,\"turretDeadbandDeg\":%.2f,\"turretMaxPower\":%.2f,"
                            + "\"turretOffsetDeg\":%.1f,\"turretMinDeg\":%.1f,\"turretMaxDeg\":%.1f",
                    flywheelP, flywheelF, turretP, turretD, turretF, turretV, deadbandDeg, maxPower, offsetDeg, minDeg, maxDeg);
        }

        String gainsText() {
            return gainsText(flywheelP, flywheelF, turretP, turretD, turretF, turretV, turretDeadbandDeg, turretMaxPower,
                    turretOffsetDeg, turretMinDeg, turretMaxDeg);
        }

        static String constantsText() {
            double[] rpm = FlywheelConstants.kRpm;
            double min = rpm[0], max = rpm[0];
            for (double value : rpm) {
                min = Math.min(min, value);
                max = Math.max(max, value);
            }
            return gainsText(FlywheelConstants.kP, FlywheelConstants.kF, TurretConstants.kP, TurretConstants.kD,
                    TurretConstants.kF, TurretConstants.kV, TurretConstants.kDeadbandDeg, TurretConstants.kMaxPower, TurretConstants.kEncoderOffsetDeg,
                    TurretConstants.kMinAngleDeg, TurretConstants.kMaxAngleDeg) + String.format(Locale.US,
                    ",\"turretDirection\":%.1f,\"turretEncoderDirection\":%.1f,\"flywheelMinRpm\":%.0f,\"flywheelMaxRpm\":%.0f,\"flywheelTicksPerRev\":%.2f,\"flywheelReadyRpm\":%.0f"
                            + ",\"turretReadyDeg\":%.1f,\"flywheelTableIn\":%s,\"flywheelTableRpm\":%s",
                    TurretConstants.kDirection, TurretConstants.kEncoderDirection, min, max, FlywheelConstants.kTicksPerRev, FlywheelConstants.kReadyToleranceRpm,
                    TurretConstants.kReadyToleranceDeg, Arrays.toString(FlywheelConstants.kDistanceInches),
                    Arrays.toString(FlywheelConstants.kRpm));
        }
    }

    /** 兩種機構共同的部分：檢查硬體、結束時停下來、結果記的是機構的參數 */
    private abstract static class MechanismTest extends TunerTest {
        final Rig rig;
        private String usedGains = "{}";

        MechanismTest(SwerveTuner host, String kind, boolean found, String name, JSONObject params, String columns) {
            super(host, kind, false, params, columns);
            if (!found) throw new IllegalArgumentException("找不到" + name + "：檢查 Robot Configuration 的名稱與 SubsystemConstants");
            rig = host.rig;
        }

        @Override
        void begin() {
            usedGains = "{" + rig.gainsText() + "}";
            host.swerve.stopModules();
        }

        @Override
        void end() {
            rig.stop();
        }

        @Override
        String gainsJson() {
            return usedGains;
        }
    }

    // =====================================================================
    // 2. FlywheelPower：每一階功率等轉速穩定，記下（功率, RPM）
    // =====================================================================

    static final double kMaxRpm = 7000.0;                         // 目標轉速最高可以填多少
    private static final double kStuckRpm = 100.0;                // 比這慢就當作沒在轉
    private static final double kStuckSec = 2.0;                  // 一直沒在轉
    private static final String kStuckText = "飛輪沒有轉：檢查馬達線、編碼器線、有沒有卡住";

    static final class FlywheelPower extends MechanismTest {

        // 2-1 鎖死的小參數（不調）
        private static final double kPowerStep = 0.15;            // 單位 power
        private static final double kWindowSec = 0.4;             // 每段的平均轉速跟上一段比
        private static final double kMaxLevelSec = 6.0;           // 重的飛輪
        private static final double kSettledRatio = 0.01;         // 兩段差不到 1% = 穩定
        private static final double kStuckPower = 0.45;           // 給到這麼大一定會轉

        private final double targetRpm;
        private final StringBuilder levels = new StringBuilder();
        private double power = kPowerStep;
        private double levelStartSec = 0.0, windowStartSec = 0.0;
        private double windowSum = 0.0, lastMeanRpm = Double.NaN;
        private int windowCount = 0;
        private boolean done = false;

        FlywheelPower(SwerveTuner host, JSONObject json) {
            super(host, "flywheel-power", host.rig.flywheel != null, "飛輪", json, "tSec,power,rpm");
            targetRpm = readRange(json, "targetRpm", 500.0, kMaxRpm, null);
            totalSec = 45.0;
        }

        @Override
        String step(double tSec) {
            // 2-2 輸出、記錄
            rig.flywheel.runOpenLoop(power);
            rig.flywheel.Loop();
            double rpm = rig.flywheel.getCurrentRpm();
            addRow(tSec, power, rpm);
            windowSum += rpm;
            windowCount++;
            if (tSec - windowStartSec < kWindowSec) return null;

            // 2-3 一段滿了：跟上一段差不多 = 穩定
            double meanRpm = windowSum / windowCount;
            boolean settled = Math.abs(meanRpm - lastMeanRpm) < Math.max(10.0, kSettledRatio * Math.abs(meanRpm));
            lastMeanRpm = meanRpm;
            windowStartSec = tSec;
            windowSum = windowCount = 0;
            if (meanRpm < -kStuckRpm) return "轉速是負的：飛輪的馬達線或編碼器線接反";
            if (!settled && tSec - levelStartSec < kMaxLevelSec) return null;

            // 2-4 記下這一階
            if (power >= kStuckPower - 1e-6 && meanRpm < kStuckRpm) {
                return String.format(Locale.US, "功率 %.2f 飛輪還是沒轉：檢查馬達線、編碼器線、有沒有卡住", power);
            }
            if (meanRpm >= kStuckRpm) {
                levels.append(levels.length() == 0 ? "" : ",").append(String.format(Locale.US, "[%.3f,%.1f]", power, meanRpm));
            }
            done = meanRpm > targetRpm || power >= 1.0;
            power = Math.min(1.0, power + kPowerStep);
            levelStartSec = tSec;
            lastMeanRpm = Double.NaN;
            return null;
        }

        @Override
        boolean isDone() {
            return done;
        }

        @Override
        String extraJson() {
            return ",\"levels\":[" + levels + "]";
        }
    }

    // =====================================================================
    // 3. FlywheelSpeed：照順序切換轉速
    // =====================================================================

    static final class FlywheelSpeed extends MechanismTest {

        private final double[] stepRpm, stepEndSec;
        private double turningSec = 0.0;                          // 上一次確定有在轉

        FlywheelSpeed(SwerveTuner host, JSONObject json) throws JSONException {
            super(host, "flywheel", host.rig.flywheel != null, "飛輪", json, "tSec,targetRpm,rpm");
            JSONArray steps = json.getJSONArray("steps");
            stepRpm = new double[steps.length()];
            stepEndSec = new double[steps.length()];
            if (stepRpm.length == 0) throw new IllegalArgumentException("steps 不能是空的");
            for (int i = 0; i < stepRpm.length; i++) {
                stepRpm[i] = steps.getJSONArray(i).getDouble(0);
                double sec = steps.getJSONArray(i).getDouble(1);
                if (!(stepRpm[i] >= 0.0 && stepRpm[i] <= kMaxRpm && sec >= 0.2 && sec <= 10.0)) {
                    throw new IllegalArgumentException("steps 第 " + (i + 1) + " 步：0 ~ " + (int) kMaxRpm + " RPM、0.2 ~ 10 秒");
                }
                totalSec += sec;
                stepEndSec[i] = totalSec;
            }
            checkTotalSec();
        }

        @Override
        String step(double tSec) {
            // 3-1 這一步的轉速
            Flywheel flywheel = rig.flywheel;
            int index = 0;
            while (index < stepRpm.length - 1 && tSec >= stepEndSec[index]) index++;
            flywheel.spinAt(stepRpm[index]);
            flywheel.Loop();

            // 3-2 記錄
            double rpm = flywheel.getCurrentRpm();
            addRow(tSec, stepRpm[index], rpm);
            if (rpm > kStuckRpm || stepRpm[index] <= 0.0) turningSec = tSec;
            return tSec - turningSec > kStuckSec ? kStuckText : null;
        }
    }

    /** 轉速跟著網頁的拉桿走，直到按停、斷線或時間到 */
    static final class FlywheelLive extends MechanismTest {

        // 3-3 鎖死的小參數（不調）
        private static final double kMinLiveRpm = 500.0;
        private static final double kMaxLiveSec = 600.0;          // 一次最久轉多久
        private static final double kFeedSec = 0.6;               // 按一下送球輪轉多久
        private static final double kHoldTimeoutSec = 0.5;        // 按住連射時
        private static final double kRowSec = 0.04;               // 多久記一筆

        final DriveTests.Live chassis;
        private volatile double rpm;                              // 單位 RPM，拉桿現在的位置
        private volatile boolean feedAsked = false;               // 網頁剛按了「送一顆球」
        private volatile boolean holdAsked = false;               // 網頁正按著「按住連射」
        private volatile long holdNanos;                          // 最後一次收到「還按著」的時間
        private int lastSeq = 0;
        private boolean streaming = false;                        // true = 連射已經開始送球
        private double feedEndSec = 0.0, turningSec = 0.0, rowSec = 0.0;

        FlywheelLive(SwerveTuner host, JSONObject json) {
            super(host, "flywheel-live", host.rig.flywheel != null, "飛輪", json, "tSec,targetRpm,rpm,feeding");
            rpm = readRange(json, "rpm", kMinLiveRpm, kMaxRpm, null);
            chassis = new DriveTests.Live(host, json);
            totalSec = kMaxLiveSec;
        }

        @Override
        String launchJson() {
            return ",\"hasFeeder\":" + rig.intake.hasFeeder();
        }

        @Override
        void begin() {
            super.begin();
            chassis.begin();
        }

        /** HTTP 執行緒：換轉速、送球 */
        synchronized void set(JSONObject json) {
            double next = readRange(json, "rpm", kMinLiveRpm, kMaxRpm, null);
            int seq = json.optInt("seq", 0);
            if (seq <= lastSeq) return;
            lastSeq = seq;
            rpm = next;
            boolean late = chassis.isLate(json);
            if (!late && json.optBoolean("feed", false)) feedAsked = true;
            holdNanos = SwerveModule.nanoClock.getAsLong();       // ! 要在 holdAsked 之前寫，主迴圈才不會拿到舊的時間
            holdAsked = !late && json.optBoolean("hold", false);
        }

        @Override
        String step(double tSec) {
            // 3-4 底盤
            if (host.swerve.isPoseLost()) {
                host.drive.reset();
                host.swerve.stopModules();
            } else {
                chassis.step(tSec);
            }

            // 3-5 飛輪
            Flywheel flywheel = rig.flywheel;
            double targetRpm = rpm;
            flywheel.spinAt(targetRpm);
            flywheel.Loop();

            // 3-6 送一顆：轉速到了才送，還沒到就不理這一次，不會過一陣子才突然射出去
            boolean asked = feedAsked;
            feedAsked = false;
            if (asked && flywheel.isAtSpeed()) feedEndSec = tSec + kFeedSec;

            // 3-7 按住連射：跟手動的 RT 一樣，轉速到了才開始，之後掉速也不停，放開才停
            // ! 放開的那個封包可能掉了：太久沒收到「還按著」就停
            boolean held = holdAsked && SwerveTuner.secondsSince(holdNanos) < kHoldTimeoutSec;
            streaming = held && (streaming || flywheel.isAtSpeed());
            boolean feeding = streaming || tSec < feedEndSec;
            rig.intake.setMode(feeding ? Intake.Mode.SHOOT : Intake.Mode.OFF);
            rig.intake.Loop();

            // 3-8 記錄
            double nowRpm = flywheel.getCurrentRpm();
            if (tSec >= rowSec) {
                addRow(tSec, targetRpm, nowRpm, feeding ? 1.0 : 0.0);
                rowSec = tSec + kRowSec;
            }
            if (nowRpm > kStuckRpm) turningSec = tSec;
            return tSec - turningSec > kStuckSec ? kStuckText : null;
        }
    }

    // =====================================================================
    // 4. 砲台測試的共同部分：角度從正中間算，超出兩端就停
    // =====================================================================

    private abstract static class TurretTest extends MechanismTest {

        private static final double kOutsideRad = Math.toRadians(8.0);   // 超出兩端這麼多 = 失控
        private static final double kNearRad = Math.toRadians(10.0);     // 離起點這麼近就不用先轉過去
        private static final double kHomedRad = Math.toRadians(3.0);     // 轉到這麼近就開始測
        private static final double kMaxHomeSec = 3.0;                   // P 太小轉不到時

        // ! 斷訊保護：角度沒變的時候，「比推得動多出來的功率 × 時間」累計到這麼多就停
        // ! 比賽用的保護對小功率要等 2 秒；這裡會試很小的 P，編碼器中途斷訊的話，2 秒可以轉好幾圈
        private static final double kMaxBlindPowerSec = 0.1;
        private static final double kBlindTopPower = 0.5;         // 再大也不會轉更快多少
        private static final double kSeenRad = Math.toRadians(2.0);

        private double seenRad = 0.0, blindPowerSec = 0.0;
        private long blindNanos;
        private double lastRad;                                   // 編碼器讀到的角度
        double travelRad = 0.0;                                   // 離正中間多遠
        double minRad, maxRad;                                    // 兩端極限
        private int farCount = 0, lostCount = 0;
        private boolean homing = false;                           // true = 還在轉到起點
        private double homeSec = 0.0;

        TurretTest(SwerveTuner host, String kind, JSONObject params, boolean needsRange) {
            super(host, kind, host.rig.turret != null,
                    TurretConstants.kType == TurretConstants.Type.CR ? "砲台的伺服或編碼器" : "可以調的砲台（SERVO 型沒有 PID）",
                    params, "tSec,targetDeg,angleDeg,power");
            if (needsRange && !rig.hasTurretRange()) throw new IllegalArgumentException("先做「量正中間與兩端」，才知道砲台可以轉到哪裡");
            minRad = Math.toRadians(rig.turretMinDeg);
            maxRad = Math.toRadians(rig.turretMaxDeg);
        }

        /** 單位 rad：從哪裡開始測 */
        double startRad() {
            return 0.0;
        }

        /** 每圈一次，跟 step() 一樣，但時間從轉到起點之後才開始算 */
        abstract String run(double tSec);

        @Override
        void begin() {
            super.begin();
            travelRad = seenRad = lastRad = Math.toRadians(rig.turret.getAngleDeg());
            blindNanos = SwerveModule.nanoClock.getAsLong();
            homing = Math.abs(travelRad - startRad()) > kNearRad;
            rig.turret.resetStall();
            rig.turret.Start();
        }

        @Override
        final String step(double tSec) {
            if (!homing) return run(tSec - homeSec);
            String fault = turnTo(tSec, startRad(), 0.0, false);
            if (Math.abs(travelRad - startRad()) < kHomedRad || tSec > kMaxHomeSec) {
                homing = false;
                homeSec = tSec;
                totalSec += tSec;
            }
            return fault;
        }

        /** 不用 P、D 轉到起點 */
        void skipHoming() {
            homing = false;
        }

        /** 每圈最前面呼叫：更新 travelRad */
        String readTravel() {
            double nowRad = Math.toRadians(rig.turret.getAngleDeg());
            travelRad += SwerveMath.angleWrapRad(nowRad - lastRad);
            lastRad = nowRad;
            lostCount = rig.turret.isEncoderLost() ? lostCount + 1 : 0;
            if (lostCount >= 3) return "角度突然跳掉，已停止：檢查編碼器線有沒有鬆，或被砲台扯到";
            farCount = travelRad > maxRad + kOutsideRad || travelRad < minRad - kOutsideRad ? farCount + 1 : 0;
            return farCount >= 3 ? "砲台超出兩端，已停止：重新量兩端；剛量過的話，是方向反了，到「量正中間與兩端」按「往左 3°」檢查" : null;
        }

        /** 用比賽的控制程式轉到離正中間 targetRad 的地方 */
        String turnTo(double tSec, double targetRad, double rateRadPerSec, boolean record) {
            String fault = readTravel();
            if (fault != null) return fault;
            rig.turret.turnToRobotAngle(Math.toDegrees(targetRad), Math.toDegrees(rateRadPerSec));
            rig.turret.Loop();
            if (record) addRow(tSec, Math.toDegrees(targetRad), Math.toDegrees(travelRad), rig.turret.getPower());
            return rig.turret.isBlocked() || isBlind(kMaxBlindPowerSec) ? "給了功率，角度卻沒有變：檢查編碼器線、伺服線、有沒有卡住" : null;
        }

        /** true = 出力累計超過 maxPowerSec，角度都沒變 */
        boolean isBlind(double maxPowerSec) {
            double overPower = Math.min(Math.abs(rig.turret.getPower()), kBlindTopPower) - rig.turretStartPower;
            if (Math.abs(travelRad - seenRad) > kSeenRad) {
                seenRad = travelRad;
                blindPowerSec = 0.0;
            } else {
                blindPowerSec += Math.max(0.0, overPower) * SwerveTuner.secondsSince(blindNanos);
            }
            blindNanos = SwerveModule.nanoClock.getAsLong();
            return blindPowerSec > maxPowerSec;
        }
    }

    // =====================================================================
    // 5. TurretJog：往一邊慢慢轉一點點就停，這時還不知道兩端在哪裡
    // =====================================================================

    static final class TurretJog extends TurretTest {

        private static final double kJogRadPerSec = Math.toRadians(40.0);   // 慢慢轉
        private static final double kPowerPerSec = 0.25;          // 太慢就慢慢加大
        private static final double kMaxJogPower = 0.5;
        private static final double kSpeedSec = 0.05;             // 轉速取多久的平均
        private static final double kReverseRad = Math.toRadians(3.0);
        private static final double kSeenTravelRad = Math.toRadians(5.0);    // 手轉過這麼多
        // ! 比其他測試嚴：只是按一下 3°，編碼器剛好斷訊時不能轉掉半圈；砲台太緊推不動，就用手拉
        private static final double kMaxJogBlindPowerSec = 0.01;

        private final double deltaRad;                            // 要轉多少
        private double fromRad = Double.NaN, movedRad = 0.0, speed = 0.0, power, lastSec = 0.0;

        TurretJog(SwerveTuner host, JSONObject json) {
            super(host, "turret-jog", json, false);
            deltaRad = Math.toRadians(readRange(json, "deltaDeg", -30.0, 30.0, null));
            // ! 編碼器沒訊號時，程式不知道已經轉了多遠：先看過數字會變才能用程式轉
            if (rig.maxSweepRad - rig.minSweepRad < kSeenTravelRad) {
                throw new IllegalArgumentException("先用手轉一下砲台，看到角度跟著變，才能用按鈕轉");
            }
            minRad = Double.NEGATIVE_INFINITY;                    // 正在量兩端，舊的極限不能用
            maxRad = Double.POSITIVE_INFINITY;
            power = rig.turretStartPower * 0.6;
            totalSec = 4.0;
        }

        @Override
        void begin() {
            super.begin();
            skipHoming();
        }

        @Override
        String run(double tSec) {
            String fault = readTravel();
            if (fault != null) return fault;
            double before = movedRad, dt = tSec - lastSec;
            lastSec = tSec;
            if (Double.isNaN(fromRad)) fromRad = travelRad;
            movedRad = (travelRad - fromRad) * Math.signum(deltaRad);
            if (movedRad < -kReverseRad) return kBackwards;
            if (dt > 0.0) speed += ((movedRad - before) / dt - speed) * Math.min(1.0, dt / kSpeedSec);
            power = SwerveMath.clamp(power + (speed < kJogRadPerSec ? kPowerPerSec : -2.0 * kPowerPerSec) * dt, 0.0, kMaxJogPower);
            rig.turret.runOpenLoop(isDone() ? 0.0 : power * Math.signum(deltaRad));
            rig.turret.Loop();
            addRow(tSec, Math.toDegrees(fromRad + deltaRad), Math.toDegrees(travelRad), rig.turret.getPower());
            return isBlind(kMaxJogBlindPowerSec) ? "推不動了：可能已經到底。還沒到底就改用手拉，並檢查編碼器線" : null;
        }

        @Override
        boolean isDone() {
            return movedRad >= Math.abs(deltaRad);
        }
    }

    // =====================================================================
    // 6. TurretPower：量推得動的功率，再量幾種功率的轉速
    // =====================================================================

    static final class TurretPower extends TurretTest {

        // 6-1 鎖死的小參數（不調）
        private static final int kRampCount = 4;                  // 正轉、反轉各量兩次起動功率
        private static final double kRampPerSec = 0.10;
        private static final double kMaxPushPower = 0.6;          // 加到這麼大還不動 = 有問題
        private static final double kPushStepPower = 0.02;        // 每推一下加多少
        private static final double kPushSec = 0.2;               // 一次推多久
        private static final double kPushGapSec = 0.15;           // 推完等多久
        private static final double kRampOverPower = 0.10;
        private static final double kNoMoveSec = 0.3;
        private static final double kMovedRad = Math.toRadians(3.0);     // 轉這麼多才算動了
        private static final double kGapSec = 0.35;               // 兩次之間停多久
        private static final double[] kExtraPower = {0.03, 0.06, 0.10, 0.18, 0.35};   // 比起動功率多多少
        private static final double kMaxSwingRad = Math.toRadians(45.0); // 最多從中間往兩邊各轉多遠
        private static final double kTimedRatio = 0.55;
        private static final double kNearMiddleRad = Math.toRadians(5.0);    // 離中間這麼近就不用先轉過去
        private static final double kEndGapRad = Math.toRadians(5.0);
        private static final double kCoastGrowth = 2.2;
        private static final double kMaxSwingSec = 3.0;           // 太慢轉不到的就跳過

        private final StringBuilder starts = new StringBuilder(), speeds = new StringBuilder();
        private double startPowerSum = 0.0;
        private int pushCount = 0;                                // 推了幾下
        private double pushPower = Double.NaN;                    // 推得動的功率
        private int index = 0;
        private double progressSec = 0.0, progressRad = 0.0;
        private double partStartSec = 0.0, restUntilSec = kGapSec;
        private double partStartRad = 0.0;
        private double enterSec = Double.NaN;                     // 什麼時候進入計時區
        private double lastTravelRad = 0.0, lastSec = 0.0;

        // 6-2 照量到的兩端決定轉多大：以兩端的中間為中心，範圍的一半再一半，剩下的留給斷電後滑行
        private final double middleRad, swingRad, timedRad;
        private boolean atMiddle = false;
        private double farthestRad = 0.0;                         // 上一種功率滑到離中間多遠

        TurretPower(SwerveTuner host, JSONObject json) {
            super(host, "turret-power", json, true);
            middleRad = (minRad + maxRad) / 2.0;
            swingRad = Math.min(kMaxSwingRad, (maxRad - minRad) / 4.0);
            timedRad = swingRad * kTimedRatio;
            totalSec = 55.0;
        }

        /** 這時還沒有能用的 P、D：由 toMiddle() 轉過去 */
        @Override
        void begin() {
            super.begin();
            skipHoming();
        }

        /** 第一次先轉到一邊（不計時），之後每種功率去、回各一次，最後轉回中間 */
        private static int swingCount() {
            return 2 + 2 * kExtraPower.length;
        }

        @Override
        String run(double tSec) {
            String fault = readTravel();
            if (fault != null) return fault;
            boolean resting = tSec < restUntilSec;
            double power = 0.0;
            if (resting) {
                partStartSec = tSec;
                partStartRad = progressRad = travelRad;
                progressSec = tSec;
                enterSec = Double.NaN;
            } else {
                power = Double.isNaN(pushPower) ? push(tSec) : !atMiddle ? toMiddle(tSec)
                        : index < kRampCount ? ramp(tSec) : swing(tSec);
            }
            farthestRad = Math.max(farthestRad, Math.abs(travelRad - middleRad));
            if (Double.isNaN(power)) return "給了功率，砲台的角度卻沒有變。砲台有轉 = 編碼器線沒接好；沒有轉 = 伺服線沒接好或卡住";
            if (Double.isInfinite(power)) return kBackwards;
            rig.turret.runOpenLoop(power);
            rig.turret.Loop();
            addRow(tSec, 0.0, Math.toDegrees(travelRad), power);
            lastTravelRad = travelRad;
            lastSec = tSec;
            return null;
        }

        /**
         * 一正一反輕推，每次大力一點，直到角度有變
         * ! 這時還不知道編碼器有沒有訊號，不能往同一邊一直推：
         * ! 沒有訊號時角度永遠不變，「轉太遠就停」也看不到，砲台會一直轉到把線扯斷
         */
        private double push(double tSec) {
            int direction = pushCount % 2 == 0 ? 1 : -1;
            double power = kPushStepPower * (1 + pushCount / 2);
            double movedRad = (travelRad - partStartRad) * direction;
            if (movedRad < -kMovedRad) return Double.POSITIVE_INFINITY;
            if (power > kMaxPushPower) return Double.NaN;
            if (movedRad < kMovedRad && tSec - partStartSec < kPushSec) return direction * power;
            if (movedRad >= kMovedRad) pushPower = power;
            pushCount++;
            restUntilSec = tSec + (Double.isNaN(pushPower) ? kPushGapSec : kGapSec);
            return 0.0;
        }

        /** 開始時可能停在其中一端：先轉到中間，兩個方向才都有空間 */
        private double toMiddle(double tSec) {
            double direction = Math.signum(middleRad - partStartRad);
            if ((middleRad - travelRad) * direction < kNearMiddleRad) {
                atMiddle = true;
                restUntilSec = tSec + kGapSec;
                return 0.0;
            }
            if (isStuck(tSec)) return Double.NaN;
            return direction * (pushPower + kExtraPower[2]);
        }

        /** true = 轉動中，角度一陣子沒變 */
        private boolean isStuck(double tSec) {
            if (Math.abs(travelRad - progressRad) > kMovedRad) {
                progressRad = travelRad;
                progressSec = tSec;
            }
            return tSec - progressSec > kNoMoveSec;
        }

        /** 功率慢慢加大直到轉動 */
        private double ramp(double tSec) {
            int direction = index % 2 == 0 ? 1 : -1;
            double power = kRampPerSec * (tSec - partStartSec);
            double movedRad = (travelRad - partStartRad) * direction;
            if (movedRad < -kMovedRad) return Double.POSITIVE_INFINITY;
            if (movedRad < kMovedRad) return power > pushPower + kRampOverPower ? Double.NaN : direction * power;
            starts.append(index == 0 ? "" : ",").append(String.format(Locale.US, "[%d,%.4f]", direction, power));
            startPowerSum += power;
            rig.turretStartPower = startPowerSum / (index + 1);
            next(tSec);
            return 0.0;
        }

        /** 固定功率轉到另一邊，量中間那段的平均轉速 */
        private double swing(double tSec) {
            int part = index - kRampCount;
            int direction = part % 2 == 0 ? 1 : -1;
            boolean last = part == swingCount() - 1, timed = part > 0 && !last;
            // ! 換更大的功率之前先估會滑多遠：會撞到兩端就不測，直接轉回中間（最小的兩種一定要測，才算得出直線）
            if (timed && part % 2 == 1 && tSec - partStartSec < 1.5 * host.loopSec) {
                double coastRad = farthestRad - swingRad;
                if (part > 3 && swingRad + kCoastGrowth * coastRad > (maxRad - minRad) / 2.0 - kEndGapRad) {
                    index = kRampCount + swingCount() - 1;
                    return 0.0;
                }
                farthestRad = 0.0;
            }
            double power = Math.min(1.0, startPowerSum / kRampCount + kExtraPower[timed ? (part - 1) / 2 : 2]);
            if (isStuck(tSec)) {
                if (power - startPowerSum / kRampCount >= kExtraPower[2] - 1e-9) return Double.NaN;
                next(tSec);
                return 0.0;
            }
            double position = (travelRad - middleRad) * direction, before = (lastTravelRad - middleRad) * direction;
            if (Double.isNaN(enterSec) && before < -timedRad && position >= -timedRad) enterSec = crossSec(tSec, before, position, -timedRad);
            if (timed && before < timedRad && position >= timedRad && !Double.isNaN(enterSec)) {
                double seconds = crossSec(tSec, before, position, timedRad) - enterSec;
                speeds.append(speeds.length() == 0 ? "" : ",").append(String.format(Locale.US, "[%.4f,%.2f]",
                        direction * power, direction * Math.toDegrees(2.0 * timedRad) / seconds));
            }
            if (position < (last ? 0.0 : swingRad) && tSec - partStartSec < kMaxSwingSec) return direction * power;
            next(tSec);
            return 0.0;
        }

        /** 兩圈之間剛好經過 atRad 的時間 */
        private double crossSec(double tSec, double fromRad, double toRad, double atRad) {
            return lastSec + (tSec - lastSec) * (atRad - fromRad) / (toRad - fromRad);
        }

        private void next(double tSec) {
            index++;
            restUntilSec = tSec + kGapSec;
        }

        @Override
        boolean isDone() {
            return index >= kRampCount + swingCount();
        }

        @Override
        String extraJson() {
            return ",\"starts\":[" + starts + "],\"speeds\":[" + speeds + "]";
        }
    }

    // =====================================================================
    // 7. TurretPid：照順序轉到每個角度
    // =====================================================================

    static final class TurretPid extends TurretTest {

        private final double[] stepRad, stepEndSec;

        TurretPid(SwerveTuner host, JSONObject json) throws JSONException {
            super(host, "turret", json, true);
            JSONArray steps = json.getJSONArray("steps");
            stepRad = new double[steps.length()];
            stepEndSec = new double[steps.length()];
            if (stepRad.length == 0) throw new IllegalArgumentException("steps 不能是空的");
            for (int i = 0; i < stepRad.length; i++) {
                double deg = steps.getJSONArray(i).getDouble(0), sec = steps.getJSONArray(i).getDouble(1);
                if (!(deg >= rig.turretLowDeg() && deg <= rig.turretHighDeg() && sec >= 0.1 && sec <= 5.0)) {
                    throw new IllegalArgumentException(String.format(Locale.US, "steps 第 %d 步：角度要在 %.0f ~ %.0f°、時間 0.1 ~ 5 秒",
                            i + 1, rig.turretLowDeg(), rig.turretHighDeg()));
                }
                stepRad[i] = Math.toRadians(deg);
                totalSec += sec;
                stepEndSec[i] = totalSec;
            }
            checkTotalSec();
        }

        @Override
        String run(double tSec) {
            int index = 0;
            while (index < stepRad.length - 1 && tSec >= stepEndSec[index]) index++;
            return turnTo(tSec, stepRad[index], 0.0, true);
        }
    }

    // =====================================================================
    // 8. TurretSpeed：功率上限一階一階加大，量最快轉速與衝過頭多少
    // =====================================================================

    static final class TurretSpeed extends TurretTest {

        // 8-1 鎖死的小參數（不調）
        private static final double[] kLevels = {0.3, 0.5, 0.75, 1.0};
        private static final double kSpeedSec = 0.06;             // 轉速取多久的平均
        private static final double kArriveRad = Math.toRadians(5.0);
        private static final double kMaxSwingSec = 3.0;           // 太慢轉不到就換下一段
        private static final double kStaySec = 0.5;               // 到了之後等多久，看衝過頭
        private static final double kGrowth = 2.2;                // 下一階最多會多衝幾倍

        private final StringBuilder levels = new StringBuilder();
        private final double lowRad, highRad, spareRad;           // spareRad = 測試範圍離兩端多遠
        private int index = 0;                                    // 每一階右、左各轉一次
        private double partSec = 0.0, arrivedSec = Double.NaN;
        private double speedRad = Double.NaN, speedSec;
        private double topRadPerSec = 0.0, overRad = 0.0, slowestSec = 0.0;
        private boolean missed = false, stopped = false;

        TurretSpeed(SwerveTuner host, JSONObject json) {
            super(host, "turret-speed", json, true);
            lowRad = Math.toRadians(rig.turretLowDeg());
            highRad = Math.toRadians(rig.turretHighDeg());
            spareRad = Math.min(lowRad - minRad, maxRad - highRad);
            totalSec = kLevels.length * 2 * (kMaxSwingSec + kStaySec);
        }

        /** 起點在最左邊，第一段就能轉完整個範圍 */
        @Override
        double startRad() {
            return highRad;
        }

        @Override
        void begin() {
            super.begin();
            rig.turret.setLimits(rig.turretDeadbandDeg, kLevels[0]);   // ! 轉到起點也只用最小的功率
        }

        @Override
        String run(double tSec) {
            int direction = index % 2 == 0 ? -1 : 1;
            double targetRad = direction < 0 ? lowRad : highRad;
            String fault = turnTo(tSec, targetRad, 0.0, true);
            if (fault != null) return fault;

            // 8-2 轉速、衝過頭
            if (Double.isNaN(speedRad)) {
                speedRad = travelRad;
                speedSec = tSec;
            }
            if (tSec - speedSec >= kSpeedSec) {
                topRadPerSec = Math.max(topRadPerSec, Math.abs(travelRad - speedRad) / (tSec - speedSec));
                speedRad = travelRad;
                speedSec = tSec;
            }
            overRad = Math.max(overRad, (travelRad - targetRad) * direction);
            if (Double.isNaN(arrivedSec) && Math.abs(travelRad - targetRad) < kArriveRad) arrivedSec = tSec;
            boolean timeout = tSec - partSec > kMaxSwingSec + kStaySec;
            if (!timeout && (Double.isNaN(arrivedSec) || tSec - arrivedSec < kStaySec)) return null;

            // 8-3 這一段結束
            missed |= Double.isNaN(arrivedSec);
            slowestSec = Math.max(slowestSec, (Double.isNaN(arrivedSec) ? tSec : arrivedSec) - partSec);
            partSec = tSec;
            arrivedSec = Double.NaN;
            index++;
            if (index % 2 == 0) finishLevel();
            return null;
        }

        /** 記下這一階；下一階可能會衝到兩端就不測了 */
        private void finishLevel() {
            double power = kLevels[index / 2 - 1];
            levels.append(levels.length() == 0 ? "" : ",").append(String.format(Locale.US, "[%.2f,%.1f,%.1f,%s]",
                    power, Math.toDegrees(topRadPerSec), Math.toDegrees(overRad), missed ? "null" : String.format(Locale.US, "%.0f", slowestSec * 1000)));
            stopped = index < kLevels.length * 2 && overRad * kGrowth > spareRad;
            topRadPerSec = overRad = slowestSec = 0.0;
            missed = false;
            if (!isDone()) rig.turret.setLimits(rig.turretDeadbandDeg, kLevels[index / 2]);
        }

        @Override
        boolean isDone() {
            return stopped || index >= kLevels.length * 2;
        }

        @Override
        void end() {
            super.end();
            rig.turret.setLimits(rig.turretDeadbandDeg, rig.turretMaxPower);
        }

        @Override
        String extraJson() {
            return String.format(Locale.US, ",\"levels\":[%s],\"stopped\":%b,\"spareDeg\":%.1f", levels, stopped, Math.toDegrees(spareRad));
        }
    }

    // =====================================================================
    // 9. TurretTrack：目標左右來回掃，像車子一直轉的時候
    // =====================================================================

    static final class TurretTrack extends TurretTest {

        private static final double kReturnSec = 0.8;             // 最後轉回中間
        static final double kSettleSec = 1.0;                     // 先轉到一邊等一下
        private static final double kMaxSwingRad = Math.toRadians(45.0);   // 左右最多各掃多遠

        private final double middleRad, swingRad;                 // 照量到的兩端決定
        private final double runSec;                              // 掃到什麼時候
        private final double omega;                               // 單位 rad/s

        TurretTrack(SwerveTuner host, JSONObject json) {
            super(host, "turret-track", json, true);
            double lowRad = Math.toRadians(rig.turretLowDeg()), highRad = Math.toRadians(rig.turretHighDeg());
            middleRad = (lowRad + highRad) / 2.0;
            swingRad = Math.min(kMaxSwingRad, (highRad - lowRad) / 2.0);
            omega = Math.toRadians(readRange(json, "peakDps", 20.0, 360.0, 120.0)) / swingRad;
            runSec = kSettleSec + readRange(json, "sec", 1.0, 20.0, 6.0);
            totalSec = runSec + kReturnSec;
        }

        @Override
        double startRad() {
            return middleRad;
        }

        @Override
        String run(double tSec) {
            if (tSec > runSec) return turnTo(tSec, middleRad, 0.0, false);
            double phase = omega * Math.max(0.0, tSec - kSettleSec);
            return turnTo(tSec, middleRad + swingRad * Math.cos(phase), -swingRad * omega * Math.sin(phase), true);
        }
    }
}
