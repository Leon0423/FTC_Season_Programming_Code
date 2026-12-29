package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.teleop.JoystickDrive;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;

import java.util.Locale;

/** 整台車會動的測試（鎖車頭、直走、起動功率），以及用網頁的搖桿開車、一顆一顆轉輪子 */
final class DriveTests {

    private static final double kAlignSec = 0.6;
    private static final double kAlignToleranceRad = Math.toRadians(5.0);   // 差這麼多以內才能開始走

    private DriveTests() {
    }

    /** 沒有轉到正前方的輪子 */
    private static String findMisaligned(SwerveTuner host) {
        for (SwerveModule module : host.modules) {
            if (Math.abs(module.getAngleErrorRad()) > kAlignToleranceRad) {
                return module.getName() + " 沒有轉到正前方：回「調 P、D」";
            }
        }
        return null;
    }

    // =====================================================================
    // 1. Heading：step = 目標突然改變
    // =====================================================================

    static final class Heading extends TunerTest {

        private static final double kMaxTravelRad = Math.toRadians(720.0);   // 轉超過兩圈 = 失控

        private final int count;
        private final boolean[] isStep;
        private final double[] amount;
        private final double[] turnSec;     // release：推搖桿多久
        private final double[] eventStartSec;
        private final Double newKp;         // null = 沿用目前的 kP
        private int current = -1;
        private double lastHeadingRad;
        private double travelRad = 0.0;     // 相對起點轉了多少

        Heading(SwerveTuner host, JSONObject json) throws JSONException {
            super(host, "heading", true, json, "tSec,event,headingDeg,targetDeg,holding,omegaCmdDps,omegaDps,stick");
            newKp = json.has("kP") ? readRange(json, "kP", 0.0, SwerveTuner.kMaxHeadingP, null) : null;
            totalSec = readRange(json, "settleSec", 0.0, 3.0, 0.6);
            JSONArray events = json.getJSONArray("events");
            count = events.length();
            isStep = new boolean[count];
            amount = new double[count];
            turnSec = new double[count];
            eventStartSec = new double[count];
            for (int i = 0; i < count; i++) {
                JSONObject event = events.getJSONObject(i);
                eventStartSec[i] = totalSec;
                isStep[i] = event.getString("type").equals("step");
                if (isStep[i]) {
                    amount[i] = Math.toRadians(readRange(event, "deltaDeg", -120.0, 120.0, null));
                } else {
                    amount[i] = readRange(event, "stick", -1.0, 1.0, null);
                    turnSec[i] = readRange(event, "turnSec", 0.1, 2.0, null);
                }
                totalSec += turnSec[i] + readRange(event, "holdSec", 0.3, 5.0, null);
            }
            checkTotalSec();
        }

        @Override
        void begin() {
            JoystickDrive drive = host.drive;
            if (newKp != null) drive.headingHoldKp = newKp;
            drive.reset();
            drive.holdHeadingAt(host.swerve.getHeading());
            lastHeadingRad = host.swerve.getHeading();
        }

        @Override
        String step(double tSec) {
            JoystickDrive drive = host.drive;
            SwerveSubsystem swerve = host.swerve;
            // 1-1 朝向換成「相對起點的連續值」，超過 180° 也不會跳
            double headingRad = swerve.getHeading();
            travelRad += SwerveMath.angleWrapRad(headingRad - lastHeadingRad);
            lastHeadingRad = headingRad;
            if (Math.abs(travelRad) > kMaxTravelRad) return "車子轉超過兩圈，疑似失控，已停止";
            String stalled = swerve.getStalledPods();
            if (!stalled.isEmpty()) return "轉向卡住：" + stalled;

            // 1-2 換到下一個事件
            while (current < count - 1 && tSec >= eventStartSec[current + 1]) {
                current++;
                if (isStep[current]) drive.holdHeadingAt(drive.getHoldTargetRad() + amount[current]);
            }
            boolean pushing = current >= 0 && !isStep[current] && tSec < eventStartSec[current] + turnSec[current];
            double stick = pushing ? amount[current] : 0.0;

            // 1-3 跟 TeleOp 走同一條路
            drive.update(0.0, 0.0, stick, false, headingRad,
                    swerve.getVelXMps(), swerve.getVelYMps(), swerve.getVelOmegaRadPerSec());
            swerve.drive(drive.vxMps, drive.vyMps, drive.omegaRadPerSec, false, drive.getControlDtSec());

            double targetTravelRad = travelRad + SwerveMath.angleWrapRad(drive.getHoldTargetRad() - headingRad);
            addRow(tSec, current, Math.toDegrees(travelRad), Math.toDegrees(targetTravelRad),
                    drive.isHoldingHeading() ? 1.0 : 0.0, Math.toDegrees(drive.omegaRadPerSec),
                    Math.toDegrees(swerve.getVelOmegaRadPerSec()), stick);
            return null;
        }

        @Override
        String extraJson() {
            return String.format(Locale.US, ",\"toleranceDeg\":%.2f", OIConstants.kHeadingHoldToleranceDeg);
        }
    }

    // =====================================================================
    // 2. Straight：對準 → 固定功率 → 換成第二段功率
    // =====================================================================

    static final class Straight extends TunerTest {

        // 2-1 鎖死的小參數（不調）
        private static final double kMaxDriveMeters = 2.0;        // 直走最遠距離
        private static final double kMaxDriftMeters = 0.3;        // 偏離直線超過這麼多就停
        private static final double kRowSec = 0.04;               // 多久記一筆

        private final double power, thenPower;     // 單位 power
        private final double powerSec;             // 第一段的時間
        private Pose2d startPose;
        private int lastPhase = 0;                 // 0 = 對準中、1 = 固定功率、2 = 第二段功率
        private double nextRowSec = 0.0;

        Straight(SwerveTuner host, JSONObject json) {
            super(host, "drive", true, json, "tSec,phase,power,speedMps,forwardM,leftM,headingDeg,volts");
            power = readRange(json, "power", -1.0, 1.0, null);
            powerSec = readRange(json, "sec", 0.2, 2.0, 1.3);
            thenPower = Math.signum(power) * readRange(json, "thenPower", 0.0, 1.0, 0.0);
            totalSec = kAlignSec + powerSec + readRange(json, "thenSec", 0.0, 1.0, 0.6);
        }

        @Override
        void begin() {
            startPose = host.swerve.getPose();
        }

        @Override
        String step(double tSec) {
            SwerveSubsystem swerve = host.swerve;
            // 2-2 位置與速度換成「相對起點車頭方向」
            Pose2d pose = swerve.getPose();
            double startHeadingRad = startPose.getHeading();
            double cos = Math.cos(startHeadingRad), sin = Math.sin(startHeadingRad);
            double dx = pose.getX() - startPose.getX(), dy = pose.getY() - startPose.getY();
            double forwardMeters = dx * cos + dy * sin;
            double leftMeters = -dx * sin + dy * cos;
            double speedMps = swerve.getVelXMps() * cos + swerve.getVelYMps() * sin;

            // 2-3 安全檢查
            if (Math.abs(forwardMeters) > kMaxDriveMeters) return "走滿 " + kMaxDriveMeters + " m，提早停止";
            if (Math.abs(leftMeters) > kMaxDriftMeters) return "偏離直線超過 " + kMaxDriftMeters + " m，已停止";

            // 2-4 換段：開始加速前確認輪子都朝前
            int phase = tSec < kAlignSec ? 0 : tSec < kAlignSec + powerSec ? 1 : 2;
            if (phase != lastPhase) {
                nextRowSec = tSec;
                String misaligned = phase == 1 ? findMisaligned(host) : null;
                if (misaligned != null) return misaligned;
            }
            lastPhase = phase;

            // 2-5 輸出：直接給功率，量到的才是馬達本身的特性
            double powerNow = phase == 0 ? 0.0 : phase == 1 ? power : thenPower;
            for (SwerveModule module : host.modules) module.setDesiredPower(0.0, powerNow, false);

            // 2-6 記錄
            if (tSec >= nextRowSec) {
                nextRowSec += kRowSec;
                addRow(tSec, phase, powerNow, speedMps, forwardMeters, leftMeters,
                        Math.toDegrees(SwerveMath.angleWrapRad(swerve.getHeading() - startHeadingRad)),
                        swerve.getBatteryVolts());
            }
            return null;
        }
    }

    // =====================================================================
    // 3. Breakaway：功率慢慢加，量「從靜止到剛好會動」的功率
    // =====================================================================

    /** 不用參數：前、後、前、後各量一次，每次車子只會動 1 ~ 3 cm */
    static final class Breakaway extends TunerTest {
        // 3-1 鎖死的小參數（不調）
        private static final int kTimes = 4;                      // 量幾次（前後交替）
        private static final double kStartPower = 0.02;
        private static final double kPowerPerSec = 0.05;          // 加太快會高估
        private static final double kGiveUpPower = 0.4;           // 到這裡還不動就是有問題
        private static final double kPauseSec = 0.6;              // 兩次之間停多久
        private static final double kQuietMeters = 0.002;         // 移動不到這麼多 = 還沒動
        private static final double kMoveMeters = 0.012;          // 移動超過這麼多 = 確定動了

        private final double[] found = new double[kTimes];        // 單位 power，換算成 12 V
        private int round = 0;                                    // 目前第幾次
        private double roundStartSec = kAlignSec;                 // 這一次什麼時候開始加功率
        private Pose2d anchor;                                    // 這一次開始時的位置
        private double quietPower = 0.0;

        Breakaway(SwerveTuner host, JSONObject json) {
            super(host, "breakaway", true, json, "tSec,round,power,movedMm,speedMps");
            totalSec = kAlignSec + kTimes * (kGiveUpPower / kPowerPerSec + kPauseSec);
        }

        @Override
        void begin() {
            anchor = host.swerve.getPose();
        }

        @Override
        String step(double tSec) {
            SwerveSubsystem swerve = host.swerve;
            int sign = round % 2 == 0 ? 1 : -1;
            // 3-2 沿車頭方向移動了多少
            Pose2d pose = swerve.getPose();
            double cos = Math.cos(anchor.getHeading()), sin = Math.sin(anchor.getHeading());
            double movedMeters = (pose.getX() - anchor.getX()) * cos + (pose.getY() - anchor.getY()) * sin;
            double speedMps = swerve.getVelXMps() * cos + swerve.getVelYMps() * sin;

            // 3-3 兩次之間：停著等車子靜止，並記下新的起點
            double power = 0.0;
            if (tSec < roundStartSec) {
                anchor = pose;
                movedMeters = 0.0;
                quietPower = 0.0;
            } else {
                String misaligned = tSec - roundStartSec < 0.05 ? findMisaligned(host) : null;
                if (misaligned != null) return misaligned;
                power = sign * (kStartPower + kPowerPerSec * (tSec - roundStartSec));
                if (Math.abs(power) > kGiveUpPower) {
                    return "功率加到 " + kGiveUpPower + " 車子還是沒動：檢查驅動馬達的線、齒輪，或里程輪沒碰到地";
                }
            }
            for (SwerveModule module : host.modules) module.setDesiredPower(0.0, power, false);
            addRow(tSec, round, power, movedMeters * 1000.0, speedMps);

            // 3-4 動了：記下「還沒動之前」的功率，換下一次
            if (Math.abs(movedMeters) < kQuietMeters) {
                quietPower = Math.abs(power) * swerve.getBatteryVolts() / DriveConstants.kNominalVoltageVolts;
            } else if (Math.abs(movedMeters) > kMoveMeters) {
                if (movedMeters * sign < 0) {
                    return "推前卻量到往後，有一個方向反了：先到「輪子零點與往前滾」看輪子往哪邊滾，再到「里程計（Pinpoint）」重推一次";
                }
                found[round++] = quietPower;
                roundStartSec = tSec + kPauseSec;
                for (SwerveModule module : host.modules) module.setDesiredPower(0.0, 0.0, false);
            }
            return null;
        }

        @Override
        boolean isDone() {
            return round >= kTimes;
        }

        @Override
        String extraJson() {
            StringBuilder sb = new StringBuilder(",\"breakaway\":[");
            for (int i = 0; i < round; i++) {
                sb.append(i == 0 ? "" : ",").append(String.format(Locale.US, "%.4f", found[i]));
            }
            return sb.append(']').toString();
        }
    }

    // =====================================================================
    // 4. Live：網頁的搖桿開車
    // =====================================================================

    /**
     * 當成一種「測試」來跑，STOP、斷線停車、同時只能一台裝置控制，都跟其他測試一樣
     * ! 搖桿太久沒更新就當作放開：Wi-Fi 斷掉時車子不能照著最後一次的搖桿一直跑
     */
    static class Live extends TunerTest {

        private static final double kStickTimeoutSec = 0.3;
        private static final double kMaxLateMs = 300.0;
        private static final double kIdleSec = 1.5;           // 放開這麼久就結束
        private static final double kMaxLiveSec = 300.0;      // 一次最久開多久

        /** 一次搖桿：-1 ~ 1，往前、往左、逆時針為正 */
        static final class Stick {
            final double x, y, turn;
            final boolean fieldRelative;
            final int pod;
            final long nanos = SwerveModule.nanoClock.getAsLong();

            Stick(double x, double y, double turn, boolean fieldRelative, int pod) {
                this.x = x;
                this.y = y;
                this.turn = turn;
                this.fieldRelative = fieldRelative;
                this.pod = pod;
            }
        }

        private volatile Stick stick = new Stick(0.0, 0.0, 0.0, true, -1);
        private volatile boolean ended = false;    // true = 網頁說開完了
        private int lastSeq = 0;
        private double fastestMs = Double.MAX_VALUE;
        private boolean fieldRelative = true;      // 目前用的視角（主迴圈）
        private double movedSec = 0.0;             // 最後一次有推搖桿的時間

        Live(SwerveTuner host, JSONObject json) {
            this(host, "live", true, json);
        }

        Live(SwerveTuner host, String kind, boolean movesRobot, JSONObject json) {
            super(host, kind, movesRobot, json, "tSec");
            totalSec = kMaxLiveSec;
            if (json.has("tMs")) fastestMs = System.nanoTime() / 1e6 - readRange(json, "tMs", 0.0, 1e12, null);
        }

        /** HTTP 執行緒：收下一次搖桿 */
        synchronized void setStick(JSONObject json) {
            Stick next = new Stick(readRange(json, "x", -1.0, 1.0, null), readRange(json, "y", -1.0, 1.0, null),
                    readRange(json, "turn", -1.0, 1.0, null), json.optBoolean("fieldRelative", true),
                    json.has("pod") ? host.findPod(json.optString("pod")) : -1);
            int seq = json.optInt("seq", 0);
            if (seq <= lastSeq) return;
            lastSeq = seq;
            if (isLate(json)) return;
            stick = next;
            if (json.optBoolean("end", false)) ended = true;
        }

        /**
         * 這個封包是不是在 Wi-Fi 上卡太久（飛輪的送球也用這個）
         * ! 兩邊的時鐘不同，所以跟最快的一次比：卡一秒才到的不能當成剛按的，車子會自己又動起來、球會自己射出去
         */
        synchronized boolean isLate(JSONObject json) {
            if (!json.has("tMs")) return false;
            double delayMs = System.nanoTime() / 1e6 - readRange(json, "tMs", 0.0, 1e12, null);
            fastestMs = Math.min(fastestMs, delayMs);
            return delayMs - fastestMs > kMaxLateMs;
        }

        @Override
        void begin() {
            host.drive.reset();
        }

        @Override
        String step(double tSec) {
            // 4-1 最新的搖桿
            Stick now = stick;
            boolean fresh = (SwerveModule.nanoClock.getAsLong() - now.nanos) / 1e9 < kStickTimeoutSec;
            if (tSec - movedSec > kIdleSec) ended = true;
            if (!fresh) {
                // ! 不能只把搖桿當成 0：鎖車頭還會繼續轉車
                host.drive.reset();
                host.swerve.stopModules();
                return null;
            }
            if (now.x != 0.0 || now.y != 0.0 || now.turn != 0.0) movedSec = tSec;
            apply(now);
            return null;
        }

        /** 照搖桿輸出（每圈一次） */
        void apply(Stick now) {
            JoystickDrive drive = host.drive;
            SwerveSubsystem swerve = host.swerve;
            double x = now.x, y = now.y, turn = now.turn;
            if (now.fieldRelative != fieldRelative) {
                fieldRelative = now.fieldRelative;
                drive.reset();   // 座標系改變
            }

            // 4-2 網頁的「前」= 場地 +x（畫面上方）
            if (fieldRelative) {
                double cos = Math.cos(TeleOpStartConstants.kDriverForwardHeadingRad);
                double sin = Math.sin(TeleOpStartConstants.kDriverForwardHeadingRad);
                double forward = x * cos + y * sin;
                y = -x * sin + y * cos;
                x = forward;
            }

            // 4-3 跟 TeleOp 走同一條路
            drive.update(x, y, turn, fieldRelative, swerve.getHeading(),
                    swerve.getVelXMps(), swerve.getVelYMps(), swerve.getVelOmegaRadPerSec());
            swerve.drive(drive.vxMps, drive.vyMps, drive.omegaRadPerSec, fieldRelative, drive.getControlDtSec());
        }

        @Override
        boolean isDone() {
            return ended;
        }
    }

    // =====================================================================
    // 5. Jog：一次轉一顆輪子，不跑 PID
    // =====================================================================

    /** 按住網頁的按鈕才會轉，放開、斷線、STOP 的處理跟 Live 一樣 */
    static final class Jog extends Live {

        Jog(SwerveTuner host, JSONObject json) {
            super(host, "jog", false, json);
        }

        @Override
        void apply(Stick now) {
            host.jog(now.pod, now.turn, now.x);
        }
    }
}
