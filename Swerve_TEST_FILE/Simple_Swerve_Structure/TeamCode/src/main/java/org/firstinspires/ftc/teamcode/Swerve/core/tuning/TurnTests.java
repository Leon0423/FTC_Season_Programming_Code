package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import org.firstinspires.ftc.teamcode.Swerve.Constants.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;

import java.util.Arrays;
import java.util.Locale;

/**
 * 轉向的三種測試（整台車不會動，只有輪子原地轉）
 *   Ramp  不跑 PID，功率從 0 慢慢加大：量起動功率（算 F）；sweep 會繼續加，看功率與轉速的關係
 *   Pid   四顆輪子照順序轉到指定角度，看 P / D / F 好不好
 *   Spin  目標一直等速轉，看輪子落後多少：檢查 kServoFullSpeedPower
 *
 * 檔案分區：
 *   1. 共同：欄位名稱、記一筆
 *   2. Pid
 *   3. Ramp
 *   4. Spin
 */
final class TurnTests {

    // =====================================================================
    // 1. 共同：欄位名稱、記一筆
    // =====================================================================

    private static final String kColumns = "tSec,targetDeg,FL_deg,FR_deg,BL_deg,BR_deg,"
            + "FL_power,FR_power,BL_power,BR_power";

    private TurnTests() {
    }

    private static void addPodRow(TunerTest test, double tSec, double targetRad) {
        double[] row = new double[10];
        row[0] = tSec;
        row[1] = Math.toDegrees(targetRad);
        for (int i = 0; i < 4; i++) {
            row[2 + i] = Math.toDegrees(test.host.modules[i].getAngleRad());
            row[6 + i] = test.host.modules[i].getLastTurnPower();
        }
        test.addRow(row);
    }

    // =====================================================================
    // 2. Pid：照順序轉到每個角度
    // =====================================================================

    static final class Pid extends TunerTest {

        // 2-1 卡住保護（鎖死，不調）：功率夠大卻沒在轉 → 中止，並說是哪一顆
        // * 不能更高：TurnController 對不動的輪子最多只會加到 F + 0.3 左右
        private static final double kStuckPower = 0.35;           // 單位 power：正常的輪子到這個功率一定會轉
        private static final double kStuckSec = 0.4;              // 單位 s
        private static final double kStuckMoveRad = Math.toRadians(1.5);   // 單位 rad

        private final double[] stepRad;                           // 單位 rad：每一步的目標
        private final double[] stepEndSec;                        // 單位 s：每一步結束的時間
        private final PidfGains[] newGains;
        private final double[] anchorRad = new double[4];         // 上一次「有在動」的角度
        private final double[] anchorSec = new double[4];         // 上一次「有在動」的時間

        Pid(SwerveTuner host, JSONObject json) throws JSONException {
            super(host, "pid", false, json, kColumns);
            JSONArray steps = json.getJSONArray("steps");
            stepRad = new double[steps.length()];
            stepEndSec = new double[steps.length()];
            if (stepRad.length == 0) throw new IllegalArgumentException("steps 不能是空的");
            for (int i = 0; i < stepRad.length; i++) {
                double deg = steps.getJSONArray(i).getDouble(0);
                double sec = steps.getJSONArray(i).getDouble(1);
                if (!(Math.abs(deg) <= 180.0 && sec >= 0.1 && sec <= 5.0)) {
                    throw new IllegalArgumentException("steps 第 " + (i + 1) + " 步：角度 ±180°、時間 0.1 ~ 5 秒");
                }
                stepRad[i] = Math.toRadians(deg);
                totalSec += sec;
                stepEndSec[i] = totalSec;
            }
            checkTotalSec();
            newGains = host.parseTurnGains(json.has("gains") ? json.getJSONObject("gains") : new JSONObject());
        }

        @Override
        void begin() {
            // * 增益跟測試在同一個命令裡套用，結果記到的一定是實際使用的增益
            host.applyTurnGains(newGains);
            for (int i = 0; i < 4; i++) anchorRad[i] = host.modules[i].getAngleRad();
        }

        @Override
        String step(double tSec) {
            int index = 0;
            while (index < stepRad.length - 1 && tSec >= stepEndSec[index]) index++;
            for (SwerveModule module : host.modules) module.runTurnOnly(stepRad[index]);
            addPodRow(this, tSec, stepRad[index]);
            return findStuckPod(tSec);
        }

        /** 功率夠大卻一直沒轉的那一顆；都正常回傳 null */
        private String findStuckPod(double tSec) {
            for (int i = 0; i < 4; i++) {
                double angleRad = host.modules[i].getAngleRad();
                double power = Math.abs(host.modules[i].getLastTurnPower());
                if (host.modules[i].isTurnStalled()) {
                    return host.podNames[i] + " 卡住：推了很久都沒轉，檢查齒輪、伺服線、編碼器線";
                }
                if (power < kStuckPower || Math.abs(SwerveMath.angleWrapRad(angleRad - anchorRad[i])) > kStuckMoveRad) {
                    anchorRad[i] = angleRad;
                    anchorSec[i] = tSec;
                } else if (tSec - anchorSec[i] > kStuckSec) {
                    return String.format(Locale.US, "%s 卡住：功率 %.2f 推了 %.1f 秒都沒轉，檢查齒輪、伺服線、編碼器線",
                            host.podNames[i], power, kStuckSec);
                }
            }
            return null;
        }
    }

    // =====================================================================
    // 3. Ramp：功率慢慢加大，量起動功率；sweep 會繼續加到最大
    // =====================================================================

    static final class Ramp extends TunerTest {

        // 3-1 鎖死的小參數（不調）
        private static final double kGapSec = 0.5;                // 單位 s：正轉與反轉之間停多久
        private static final double kAnchorSec = 0.1;             // 單位 s：一開始這段時間用來記起點角度
        private static final double kQuietRad = Math.toRadians(1.0);   // 單位 rad：轉不到這麼多 = 還沒動（編碼器雜訊）
        private static final double kMoveRad = Math.toRadians(3.0);    // 單位 rad：轉超過這麼多 = 確定動了
        private static final double kGiveUpPower = 0.8;           // 單位 power：到這裡還不動就放棄那一顆，避免一直堵轉

        private final boolean sweep;
        private final double powerPerSec;                         // 單位 power / s
        private final double rampSec;                             // 單位 s：單一方向的時間
        private final double[][] startPower = new double[2][4];   // [0 正轉, 1 反轉][pod]：起動功率，NaN = 沒轉
        private final double[] anchorRad = new double[4];         // 這個方向開始時的角度（取平均，減少編碼器雜訊）
        private final int[] anchorCount = new int[4];             // 平均了幾筆
        private final double[] quietPower = new double[4];        // 還沒動之前的最後一個功率

        Ramp(SwerveTuner host, JSONObject json) {
            super(host, "ramp", false, json, kColumns);
            sweep = json.optBoolean("sweep", false);
            double limit = sweep ? 1.0 : kGiveUpPower;
            powerPerSec = readRange(json, "powerPerSec", 0.03, 0.3, sweep ? 0.15 : 0.08);
            rampSec = readRange(json, "maxPower", 0.2, limit, limit) / powerPerSec;
            totalSec = 2.0 * rampSec + kGapSec;
            checkTotalSec();
            for (double[] direction : startPower) Arrays.fill(direction, Double.NaN);
        }

        @Override
        void begin() {
        }

        @Override
        String step(double tSec) {
            boolean gap = tSec >= rampSec && tSec < rampSec + kGapSec;
            int direction = tSec < rampSec ? 0 : 1;
            double rampPower = powerPerSec * (direction == 0 ? tSec : tSec - rampSec - kGapSec);
            for (int i = 0; i < 4; i++) {
                double angleRad = host.modules[i].getAngleRad();
                double[] found = startPower[direction];
                if (gap || tSec < kAnchorSec) {
                    // 還沒開始推（或正反轉之間）：把現在的角度當起點
                    // ! 正反轉之間前半段輪子還在滑，那時的角度不能算進平均
                    if (gap && tSec < rampSec + kGapSec - kAnchorSec) anchorCount[i] = 0;
                    if (anchorCount[i] == 0) anchorRad[i] = angleRad;
                    anchorCount[i]++;
                    anchorRad[i] = SwerveMath.angleWrapRad(anchorRad[i]
                            + SwerveMath.angleWrapRad(angleRad - anchorRad[i]) / anchorCount[i]);
                    quietPower[i] = 0.0;
                } else if (Double.isNaN(found[i])) {
                    // * 記「還沒動之前」的功率，不是「轉滿 3°」時的功率，不然會高估
                    double signedRad = SwerveMath.angleWrapRad(angleRad - anchorRad[i]);
                    double movedRad = Math.abs(signedRad);
                    // ! 正功率時角度要變大；相反的話 PID 會越推越遠，一定要先停下來
                    if (movedRad > kMoveRad && signedRad * (direction == 0 ? 1 : -1) < 0) {
                        return host.podNames[i] + " 回授方向相反：正功率時角度變小。先處理編碼器方向，不要調 PID";
                    }
                    if (movedRad < kQuietRad) quietPower[i] = Math.abs(host.modules[i].getLastTurnPower());
                    if (movedRad > kMoveRad) found[i] = quietPower[i];
                }
                boolean moving = !Double.isNaN(found[i]);
                boolean rest = gap || (moving && !sweep) || (!moving && rampPower > kGiveUpPower);
                host.modules[i].runTurnOpenLoop(rest ? 0.0 : direction == 0 ? rampPower : -rampPower);
            }
            addPodRow(this, tSec, 0.0);
            return null;
        }

        @Override
        String extraJson() {
            StringBuilder sb = new StringBuilder(",\"startPower\":{");
            for (int i = 0; i < 4; i++) {
                sb.append(i == 0 ? "" : ",").append(String.format(Locale.US, "\"%s\":[%s,%s]", host.podNames[i],
                        numberOrNull(startPower[0][i]), numberOrNull(startPower[1][i])));
            }
            return sb.append('}').toString();
        }

        private static String numberOrNull(double value) {
            return Double.isNaN(value) ? "null" : String.format(Locale.US, "%.3f", value);
        }
    }

    // =====================================================================
    // 4. Spin：目標等速轉，看輪子落後多少
    // =====================================================================

    /**
     * {"rateDps":250, "sec":2.5}：先正轉再反轉，各 sec 秒
     * * 邊走邊轉時輪子的目標會一直在動，這時靠 kServoFullSpeedPower 的前饋跟上：
     * * 落後（正的）= 前饋給太少，超前（負的）= 給太多；算法見網頁 index.html 的「計算」區
     */
    static final class Spin extends TunerTest {
        private static final double kPauseSec = 0.6;              // 單位 s：正轉與反轉之間停多久
        private static final double kLostRad = Math.toRadians(120.0);   // 單位 rad：落後這麼多就是跟不上了

        private final double rateRadPerSec;
        private final double spinSec;
        private final double[] targetRad = new double[4];         // 每顆從自己現在的角度開始轉

        Spin(SwerveTuner host, JSONObject json) {
            super(host, "spin", false, json, "tSec,rateDps,FL_lagDeg,FR_lagDeg,BL_lagDeg,BR_lagDeg,"
                    + "FL_power,FR_power,BL_power,BR_power");
            rateRadPerSec = Math.toRadians(readRange(json, "rateDps", 60.0, 350.0, 250.0));
            spinSec = readRange(json, "sec", 1.5, 5.0, 2.5);
            totalSec = 2.0 * spinSec + kPauseSec;
        }

        @Override
        void begin() {
            for (int i = 0; i < 4; i++) targetRad[i] = host.modules[i].getAngleRad();
        }

        @Override
        String step(double tSec) {
            boolean pause = tSec >= spinSec && tSec < spinSec + kPauseSec;
            double rate = pause ? 0.0 : tSec < spinSec ? rateRadPerSec : -rateRadPerSec;
            double[] row = new double[10];
            row[0] = tSec;
            row[1] = Math.toDegrees(rate);
            for (int i = 0; i < 4; i++) {
                SwerveModule module = host.modules[i];
                targetRad[i] = SwerveMath.angleWrapRad(targetRad[i] + rate * host.loopSec);
                double errorRad = SwerveMath.angleWrapRad(targetRad[i] - module.getAngleRad());
                if (Math.abs(errorRad) > kLostRad || module.isTurnStalled()) {
                    return host.podNames[i] + " 跟不上目標：先把 P / D / F 調好，或檢查伺服供電";
                }
                module.runTurnOnly(targetRad[i]);
                row[2 + i] = Math.toDegrees(errorRad) * Math.signum(rate);   // 正的 = 落後
                row[6 + i] = module.getLastTurnPower();
            }
            addRow(row);
            return null;
        }
    }
}
