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
 * 飛輪與砲台的測試（只有 FlywheelLive 可以同時開底盤）；跑的是比賽用的 Flywheel、Turret，不另外抄一份控制程式
 *   FlywheelPower  直接給功率，一階一階加大，每階等轉速穩定：算 F
 *   FlywheelSpeed  轉速照順序切換：看 P 好不好
 *   FlywheelLive   轉速跟著網頁的拉桿走，可以送球、同時開底盤：找每個距離要多少 RPM
 *   TurretJog      轉一點點就停：量兩端時，用網頁的按鈕代替手
 *   TurretPower    功率慢慢加大，量推得動的功率（算 F）；再用幾種功率來回轉，量轉速（算 V）
 *   TurretPid      照順序轉到指定角度：看 P、D 好不好
 *   TurretTrack    目標左右來回掃：看跟不跟得上（檢查 V）
 *
 * ! 砲台要先量「正中間」與「兩端」（Rig.mark）才能測：角度都從正中間算，而且只在兩端之間轉，才不會把線扯斷
 *
 * 檔案分區：
 *   1. Rig：找硬體、記參數
 *   2. FlywheelPower
 *   3. FlywheelSpeed、FlywheelLive
 *   4. 砲台測試的共同部分
 *   5. TurretJog
 *   6. TurretPower
 *   7. TurretPid
 *   8. TurretTrack
 */
final class MechanismTests {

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

        // 1-3 砲台的零點與兩端極限，單位 deg，見 TurretConstants 5-3
        double turretOffsetDeg = TurretConstants.kEncoderOffsetDeg;
        double turretMinDeg = TurretConstants.kMinAngleDeg, turretMaxDeg = TurretConstants.kMaxAngleDeg;
        private double turretStartPower = 0.15;                   // 單位 power：推得動的功率；「量 F、V」跑過就換成量到的

        // 1-4 量正中間與兩端：[0] = 正中間，[1]、[2] = 兩端（哪個先量都可以）；NaN = 還沒記
        private static final double kMinSideDeg = 30.0;           // 單位 deg：兩端離正中間至少要這麼遠，不然沒有空間測
        private static final double kMaxSpanDeg = 355.0;          // 單位 deg：再大就快要轉一整圈，編碼器的雜訊會讓程式分不出是哪一端
        private static final double kJumpRad = Math.toRadians(60.0);
        private final double[] markDeg = {Double.NaN, Double.NaN, Double.NaN};      // 從正中間轉了幾度（逆時針為正）
        private final double[] markRawDeg = new double[3], markVolts = new double[3];
        private String markProblem = "";                          // 兩端都記了但不能用的原因
        private double lastRawRad = Double.NaN, sweepRad = 0.0;   // 單位 rad：sweepRad = 從正中間連續累計轉了多少
        private double steadySweepRad = 0.0;                      // 單位 rad：sweepRad 最近約 0.2 秒的平均，記位置用，才不會記到雜訊
        private double minSweepRad = 0.0, maxSweepRad = 0.0;      // 單位 rad：OpMode 開始後轉過的範圍
        private boolean jumped = false;

        /** @param simulated 練習用的砲台是另外裝的，Constants 裡量好的零點與兩端不能拿來用 */
        Rig(HardwareMap hardwareMap, boolean simulated) {
            if (simulated) {
                turretMinDeg = -180.0;
                turretMaxDeg = 180.0;
            }
            Host host = new Host();
            host.hardwareMap = hardwareMap;
            // * 先確認有這個硬體才建立：只有底盤的車，Driver Station 才不會跳一堆找不到硬體的警告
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
            // * SERVO 型是伺服自己定位，沒有 PID 可以調；練習模式的砲台固定是 CR 型，隨時都能練習
            if ((simulated || TurretConstants.kType == TurretConstants.Type.CR)
                    && hardwareMap.tryGet(CRServo.class, TurretConstants.kMain.servoName) != null) {
                turning = new Turret(null, TurretConstants.kMain, TurretConstants.Type.CR);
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
            turret.setRange(turretOffsetDeg, turretMinDeg, turretMaxDeg);
        }

        // ── 量正中間與兩端 ──────────────────────────────────────────────

        /**
         * 每圈都要呼叫（測試中也要）：連續累計砲台轉了多少
         * * 編碼器轉過 360° 會跳回 0°，只看兩個讀數分不出是往哪一邊轉過去的
         */
        void trackTurret() {
            if (turret == null) return;
            double rawRad = Math.toRadians(turret.getRawDeg());
            if (Double.isNaN(lastRawRad)) lastRawRad = rawRad;
            double movedRad = SwerveMath.angleWrapRad(rawRad - lastRawRad);
            // * 0 V / 3.3 V 交界偶爾會讀到一個中間值：一圈就跳這麼多的先不算，下一圈還是這樣才算
            jumped = !jumped && Math.abs(movedRad) > kJumpRad;
            if (jumped) return;
            lastRawRad = rawRad;
            sweepRad += movedRad * TurretConstants.kEncoderDirection;
            steadySweepRad += (sweepRad - steadySweepRad) * 0.08;
            minSweepRad = Math.min(minSweepRad, sweepRad);
            maxSweepRad = Math.max(maxSweepRad, sweepRad);
        }

        /** 記下現在的位置；兩端都有了就算出哪個是最小、最大，並換成新的零點與極限 */
        void mark(int point) {
            // * 位置換過正中間，之前記的兩端就不能用了；三個都記好之前，原本的零點與極限不變
            double rawRad = lastRawRad + (steadySweepRad - sweepRad) * TurretConstants.kEncoderDirection;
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

        /** 這組極限不能用的原因；空字串 = 可以用 */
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

        /** 全部停下來；飛輪斷電滑行，不急煞 */
        void stop() {
            if (flywheel != null) {
                flywheel.Stop();
                intake.Stop();
            }
            if (turret != null) turret.Stop();
        }

        /** 給網頁的 JSON 欄位；「目前的」與「Constants 裡的」用同一份格式 */
        static String gainsText(double flywheelP, double flywheelF, double turretP, double turretD,
                                double turretF, double turretV, double offsetDeg, double minDeg, double maxDeg) {
            return String.format(Locale.US, "\"flywheelP\":%.1f,\"flywheelF\":%.3f,\"turretP\":%.3f,"
                            + "\"turretD\":%.4f,\"turretF\":%.3f,\"turretV\":%.4f,"
                            + "\"turretOffsetDeg\":%.1f,\"turretMinDeg\":%.1f,\"turretMaxDeg\":%.1f",
                    flywheelP, flywheelF, turretP, turretD, turretF, turretV, offsetDeg, minDeg, maxDeg);
        }

        String gainsText() {
            return gainsText(flywheelP, flywheelF, turretP, turretD, turretF, turretV,
                    turretOffsetDeg, turretMinDeg, turretMaxDeg);
        }

        static String constantsText() {
            // 射球用的最低、最高轉速：網頁拿來決定測試要轉多快
            double[] rpm = FlywheelConstants.kRpm;
            double min = rpm[0], max = rpm[0];
            for (double value : rpm) {
                min = Math.min(min, value);
                max = Math.max(max, value);
            }
            return gainsText(FlywheelConstants.kP, FlywheelConstants.kF, TurretConstants.kP, TurretConstants.kD,
                    TurretConstants.kF, TurretConstants.kV, TurretConstants.kEncoderOffsetDeg,
                    TurretConstants.kMinAngleDeg, TurretConstants.kMaxAngleDeg) + String.format(Locale.US,
                    ",\"flywheelMinRpm\":%.0f,\"flywheelMaxRpm\":%.0f,\"flywheelTicksPerRev\":%.2f,\"flywheelReadyRpm\":%.0f"
                            + ",\"turretReadyDeg\":%.1f,\"flywheelTableIn\":%s,\"flywheelTableRpm\":%s",
                    min, max, FlywheelConstants.kTicksPerRev, FlywheelConstants.kReadyToleranceRpm,
                    TurretConstants.kReadyToleranceDeg, Arrays.toString(FlywheelConstants.kDistanceInches),
                    Arrays.toString(FlywheelConstants.kRpm));
        }
    }

    /** 兩種機構共同的部分：檢查硬體、結束時停下來、結果記的是機構的參數 */
    private abstract static class MechanismTest extends TunerTest {
        final Rig rig;
        private String usedGains = "{}";                          // 還沒開始就被 STOP 時，結果也要是正確的 JSON

        MechanismTest(SwerveTuner host, String kind, boolean found, String name, JSONObject params, String columns) {
            super(host, kind, false, params, columns);
            if (!found) throw new IllegalArgumentException("找不到" + name + "：檢查 Robot Configuration 的名稱與 SubsystemConstants");
            rig = host.rig;
        }

        @Override
        void begin() {
            usedGains = "{" + rig.gainsText() + "}";
            host.swerve.stopModules();   // 剛才可能還在「維持角度」：這裡沒有人控制輪子，伺服會照最後的功率一直轉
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

    static final double kMaxRpm = 7000.0;                         // 單位 RPM：目標轉速最高可以填多少
    private static final double kStuckRpm = 100.0;                // 單位 RPM：比這慢就當作沒在轉
    private static final double kStuckSec = 2.0;                  // 單位 s：一直沒在轉，多久就停
    private static final String kStuckText = "飛輪沒有轉：檢查馬達線、編碼器線、有沒有卡住";

    static final class FlywheelPower extends MechanismTest {

        // 2-1 鎖死的小參數（不調）
        private static final double kPowerStep = 0.15;            // 單位 power
        private static final double kWindowSec = 0.4;             // 單位 s：每段的平均轉速跟上一段比
        private static final double kMaxLevelSec = 6.0;           // 單位 s：重的飛輪，一階最多等多久
        private static final double kSettledRatio = 0.01;         // 兩段差不到 1% = 穩定
        private static final double kStuckPower = 0.45;           // 單位 power：給到這麼大一定會轉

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

            // 2-4 記下這一階；超過目標轉速、或已經全功率就結束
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
    // 3. FlywheelSpeed：照順序切換轉速；FlywheelLive：轉速由網頁的拉桿決定，可以同時開底盤
    // =====================================================================

    static final class FlywheelSpeed extends MechanismTest {

        private final double[] stepRpm, stepEndSec;
        private double turningSec = 0.0;                          // 單位 s：上一次確定有在轉（或不用轉）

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

            // 3-2 記錄；一直沒轉就停
            double rpm = flywheel.getCurrentRpm();
            addRow(tSec, stepRpm[index], rpm);
            if (rpm > kStuckRpm || stepRpm[index] <= 0.0) turningSec = tSec;
            return tSec - turningSec > kStuckSec ? kStuckText : null;
        }
    }

    /** 轉速跟著網頁的拉桿走，直到按停、斷線或時間到；轉的時候可以送球、用網頁的搖桿開底盤 */
    static final class FlywheelLive extends MechanismTest {

        // 3-3 鎖死的小參數（不調）
        private static final double kMinLiveRpm = 500.0;          // 單位 RPM
        private static final double kMaxLiveSec = 600.0;          // 單位 s：一次最久轉多久
        private static final double kFeedSec = 0.6;               // 單位 s：按一下送球輪轉多久，大約一顆球
        private static final double kHoldTimeoutSec = 0.5;        // 單位 s：按住連射時，這麼久沒收到就當作放開
        private static final double kRowSec = 0.04;               // 單位 s：多久記一筆

        // * 底盤直接用「試開」的同一份程式：放開搖桿、斷線都會自己停
        final DriveTests.Live chassis;
        private volatile double rpm;                              // 單位 RPM：拉桿現在的位置
        private volatile boolean feedAsked = false;               // 網頁剛按了「送一顆球」
        private volatile boolean holdAsked = false;               // 網頁正按著「按住連射」
        private volatile long holdNanos;                          // 最後一次收到「還按著」的時間
        private int lastSeq = 0;                                  // 收過最新的編號（HTTP 執行緒）
        private boolean streaming = false;                        // true = 連射已經開始送球
        private double feedEndSec = 0.0, turningSec = 0.0, rowSec = 0.0;   // 單位 s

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

        /** HTTP 執行緒：換轉速、送球；比較舊的（Wi-Fi 讓順序亂掉）不要 */
        synchronized void set(JSONObject json) {
            double next = readRange(json, "rpm", kMinLiveRpm, kMaxRpm, null);
            int seq = json.optInt("seq", 0);
            if (seq <= lastSeq) return;
            lastSeq = seq;
            rpm = next;
            boolean late = chassis.isLate(json);                  // 卡太久才到的：轉速照換，送球不算
            if (!late && json.optBoolean("feed", false)) feedAsked = true;
            holdNanos = SwerveModule.nanoClock.getAsLong();       // ! 要在 holdAsked 之前寫，主迴圈才不會拿到舊的時間
            holdAsked = !late && json.optBoolean("hold", false);
        }

        @Override
        String step(double tSec) {
            // 3-4 底盤；讀不到 Pinpoint 就不讓它動，飛輪照常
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

            // 3-8 記錄；一直沒轉就停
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

        private static final double kOutsideRad = Math.toRadians(8.0);   // 單位 rad：超出兩端這麼多 = 失控
        private static final double kNearRad = Math.toRadians(10.0);     // 單位 rad：離起點這麼近就不用先轉過去
        private static final double kHomedRad = Math.toRadians(3.0);     // 單位 rad：轉到這麼近就開始測
        private static final double kMaxHomeSec = 3.0;                   // 單位 s：P 太小轉不到時，不要一直等

        // ! 斷訊保護：角度沒變的時候，「比推得動多出來的功率 × 時間」累計到這麼多就停
        // ! 比賽用的保護對小功率要等 2 秒；這裡會試很小的 P，編碼器中途斷訊的話，2 秒可以轉好幾圈
        private static final double kMaxBlindPowerSec = 0.1;      // 單位 power·s
        private static final double kBlindTopPower = 0.5;         // 單位 power：再大也不會轉更快多少，不多算
        private static final double kSeenRad = Math.toRadians(2.0);      // 單位 rad：角度變這麼多 = 編碼器有訊號

        private double seenRad = 0.0, blindPowerSec = 0.0;
        private long blindNanos;
        private double lastRad;                                   // 單位 rad：編碼器讀到的角度
        double travelRad = 0.0;                                   // 單位 rad：離正中間多遠（連續值，逆時針為正）
        double minRad, maxRad;                                    // 單位 rad：兩端極限
        private int farCount = 0;
        private boolean homing = false;                           // true = 還在轉到起點，不記錄、不算時間
        private double homeSec = 0.0;

        TurretTest(SwerveTuner host, String kind, JSONObject params, boolean needsRange) {
            super(host, kind, host.rig.turret != null,
                    TurretConstants.kType == TurretConstants.Type.CR ? "砲台的伺服或編碼器" : "可以調的砲台（SERVO 型沒有 PID，用 OpMode「Test_4_TurretServo」量）",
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

        /** 不用 P、D 轉到起點（還沒有能用的 P、D 時，由測試自己轉過去） */
        void skipHoming() {
            homing = false;
        }

        /** 每圈最前面呼叫：更新 travelRad；回傳 null = 正常 */
        String readTravel() {
            double nowRad = Math.toRadians(rig.turret.getAngleDeg());
            travelRad += SwerveMath.angleWrapRad(nowRad - lastRad);
            lastRad = nowRad;
            // * 連續 3 圈才算：編碼器剛好在 0 V / 3.3 V 交界時，偶爾會讀到一個錯的角度
            farCount = travelRad > maxRad + kOutsideRad || travelRad < minRad - kOutsideRad ? farCount + 1 : 0;
            return farCount >= 3 ? "砲台超出兩端，已停止：重新量兩端；剛量過的話，是 kDirection 或 kEncoderDirection 反了" : null;
        }

        /** 用比賽的控制程式轉到離正中間 targetRad 的地方；record = 要不要記一筆 */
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

        private static final double kJogRadPerSec = Math.toRadians(40.0);   // 單位 rad/s：慢慢轉
        private static final double kPowerPerSec = 0.25;          // 單位 power/s：太慢就慢慢加大，太快就用兩倍的速度減小
        private static final double kMaxJogPower = 0.5;           // 單位 power
        private static final double kSpeedSec = 0.05;             // 單位 s：轉速取多久的平均
        private static final double kReverseRad = Math.toRadians(3.0);   // 單位 rad：往反方向轉這麼多 = 方向設反
        private static final double kSeenTravelRad = Math.toRadians(5.0);    // 單位 rad：手轉過這麼多，才算看過編碼器會動
        // ! 比其他測試嚴：只是按一下 3°，編碼器剛好斷訊時不能轉掉半圈；砲台太緊推不動，就用手拉
        private static final double kMaxJogBlindPowerSec = 0.01;  // 單位 power·s

        private final double deltaRad;                            // 單位 rad：要轉多少，正 = 逆時針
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
            readTravel();
            double before = movedRad, dt = tSec - lastSec;
            lastSec = tSec;
            if (Double.isNaN(fromRad)) fromRad = travelRad;
            movedRad = (travelRad - fromRad) * Math.signum(deltaRad);
            if (movedRad < -kReverseRad) return "砲台轉的方向跟角度相反：把 kEncoderDirection 變號（砲台真的往逆時針轉的話），不然改 kDirection";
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
        private static final double kRampPerSec = 0.10;           // 單位 power/s
        private static final double kMaxPushPower = 0.6;          // 單位 power：加到這麼大還不動 = 有問題
        private static final double kPushStepPower = 0.02;        // 單位 power：每推一下加多少
        private static final double kPushSec = 0.2;               // 單位 s：一次推多久
        private static final double kPushGapSec = 0.15;           // 單位 s：推完等多久
        private static final double kRampOverPower = 0.10;        // 單位 power：比推得動的功率多這麼多還沒動 = 有問題
        private static final double kNoMoveSec = 0.3;             // 單位 s：轉動中這麼久角度都沒變 = 卡住或沒有訊號
        private static final double kMovedRad = Math.toRadians(3.0);     // 單位 rad：轉這麼多才算動了
        private static final double kGapSec = 0.35;               // 單位 s：兩次之間停多久
        private static final double[] kExtraPower = {0.03, 0.06, 0.10, 0.18, 0.35};   // 單位 power：比起動功率多多少
        private static final double kMaxSwingRad = Math.toRadians(45.0); // 單位 rad：最多從中間往兩邊各轉多遠
        private static final double kTimedRatio = 0.55;           // 只量中間這一段（占來回的比例），起步不算
        private static final double kNearMiddleRad = Math.toRadians(5.0);    // 單位 rad：離中間這麼近就不用先轉過去
        private static final double kEndGapRad = Math.toRadians(5.0);    // 單位 rad：斷電滑行後離兩端至少還要這麼遠
        private static final double kCoastGrowth = 2.2;           // 換下一種功率，最多會多滑幾倍遠
        private static final double kMaxSwingSec = 3.0;           // 單位 s：太慢轉不到的就跳過

        private final StringBuilder starts = new StringBuilder(), speeds = new StringBuilder();
        private double startPowerSum = 0.0;
        private int pushCount = 0;                                // 推了幾下
        private double pushPower = Double.NaN;                    // 單位 power：推得動的功率，NaN = 還在找
        private int index = 0;                                    // 目前在第幾段：先 kRampCount 段，再來回轉
        private double progressSec = 0.0, progressRad = 0.0;      // 最近一次「角度有變」的時間與位置
        private double partStartSec = 0.0, restUntilSec = kGapSec;
        private double partStartRad = 0.0;
        private double enterSec = Double.NaN;                     // 單位 s：什麼時候進入計時區
        private double lastTravelRad = 0.0, lastSec = 0.0;

        // 6-2 照量到的兩端決定轉多大：以兩端的中間為中心，範圍的一半再一半，剩下的留給斷電後滑行
        private final double middleRad, swingRad, timedRad;       // 單位 rad
        private boolean atMiddle = false;
        private double farthestRad = 0.0;                         // 單位 rad：上一種功率滑到離中間多遠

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
            if (Double.isInfinite(power)) return "砲台轉的方向跟角度相反：把 kEncoderDirection 變號（砲台真的往逆時針轉的話），不然改 kDirection";
            rig.turret.runOpenLoop(power);
            rig.turret.Loop();
            addRow(tSec, 0.0, Math.toDegrees(travelRad), power);
            lastTravelRad = travelRad;
            lastSec = tSec;
            return null;
        }

        /**
         * 一正一反輕推，每次大力一點，直到角度有變；回傳值跟 ramp() 一樣
         *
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

        /** 開始時可能停在其中一端：先轉到中間，兩個方向才都有空間；回傳值跟 ramp() 一樣 */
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

        /** 功率慢慢加大直到轉動；回傳這一圈的功率，NaN = 推不動，無限大 = 方向相反 */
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
            // * 第一次（轉到旁邊）與最後一次（轉回起點）不計時：用中等的功率
            double power = Math.min(1.0, startPowerSum / kRampCount + kExtraPower[timed ? (part - 1) / 2 : 2]);
            // * 角度一陣子沒變：功率小的那幾段可能只是黏住，跳過；功率夠大還這樣就是有問題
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
    // 8. TurretTrack：目標左右來回掃，像車子一直轉的時候
    // =====================================================================

    static final class TurretTrack extends TurretTest {

        private static final double kReturnSec = 0.8;             // 單位 s：最後轉回中間，這段不記錄
        static final double kSettleSec = 1.0;                     // 單位 s：先轉到一邊等一下，這段不算成績
        private static final double kMaxSwingRad = Math.toRadians(45.0);   // 單位 rad：左右最多各掃多遠

        private final double middleRad, swingRad;                 // 單位 rad：照量到的兩端決定
        private final double runSec;                              // 單位 s：掃到什麼時候
        private final double omega;                               // 單位 rad/s：來回的角頻率（最快轉速 / 幅度）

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
            // * 從最左邊開始（這時目標的速度剛好是 0），才不會一開始就跳一下
            double phase = omega * Math.max(0.0, tSec - kSettleSec);
            return turnTo(tSec, middleRad + swingRad * Math.cos(phase), -swingRad * omega * Math.sin(phase), true);
        }
    }
}
