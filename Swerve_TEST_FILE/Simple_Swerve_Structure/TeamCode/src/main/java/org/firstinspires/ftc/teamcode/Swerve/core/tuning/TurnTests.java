package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import org.firstinspires.ftc.teamcode.Swerve.Constants.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;

import java.util.Arrays;
import java.util.Locale;

/** 轉向的兩種測試 */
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
        private static final double kStuckPower = 0.35;           // 正常的輪子到這個功率一定會轉
        private static final double kStuckSec = 0.4;
        private static final double kStuckMoveRad = Math.toRadians(1.5);

        private final double[] stepRad;                           // 每一步的目標
        private final double[] stepEndSec;                        // 每一步結束的時間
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

        /** 功率夠大卻一直沒轉的那一顆 */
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
    // 3. Ramp：功率慢慢加大，量起動功率
    // =====================================================================

    static final class Ramp extends TunerTest {

        // 3-1 鎖死的小參數（不調）
        private static final double kGapSec = 0.5;                // 正轉與反轉之間停多久
        private static final double kAnchorSec = 0.1;             // 一開始這段時間用來記起點角度
        private static final double kQuietRad = Math.toRadians(1.0);
        private static final double kMoveRad = Math.toRadians(3.0);    // 轉超過這麼多 = 確定動了
        private static final double kGiveUpPower = 0.8;           // 到這裡還不動就放棄那一顆

        private final boolean sweep;
        private final double powerPerSec;
        private final double rampSec;                             // 單一方向的時間
        private final double[][] startPower = new double[2][4];
        private final double[] anchorRad = new double[4];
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
                    // ! 正反轉之間前半段輪子還在滑，那時的角度不能算進平均
                    if (gap && tSec < rampSec + kGapSec - kAnchorSec) anchorCount[i] = 0;
                    if (anchorCount[i] == 0) anchorRad[i] = angleRad;
                    anchorCount[i]++;
                    anchorRad[i] = SwerveMath.angleWrapRad(anchorRad[i]
                            + SwerveMath.angleWrapRad(angleRad - anchorRad[i]) / anchorCount[i]);
                    quietPower[i] = 0.0;
                } else if (Double.isNaN(found[i])) {
                    double signedRad = SwerveMath.angleWrapRad(angleRad - anchorRad[i]);
                    double movedRad = Math.abs(signedRad);
                    // ! 正功率時角度要變大；相反的話 PID 會越推越遠，一定要先停下來
                    if (movedRad > kMoveRad && signedRad * (direction == 0 ? 1 : -1) < 0) {
                        return host.podNames[i] + " 的角度方向反了，再測也沒用：回「伺服方向與電壓」，照那一顆卡片上寫的檢查";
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
    // 4. EncoderWatch：即時的電壓範圍、圈數、回授方向
    // =====================================================================

    static final class EncoderWatch {

        // 4-1 鎖死的小參數（不調）
        private static final double kSeamVolts = 1.6;
        private static final double kSpanVolts = 3.2;          // 一整圈大約多少
        private static final double kMoveVolts = 0.15;
        private static final double kStepRatio = 1.5;
        private static final double kNoiseVolts = 0.004;       // 編碼器雜訊
        private static final double kDecideVolts = 0.3;        // 累積這麼多才判斷回授方向
        private static final double kPushPower = 0.1;          // 出力超過這個才算有在推
        private static final double kStillSec = 0.8;           // 推這麼久都沒動 = 沒反應

        double volts, minVolts, maxVolts;
        double upTurns, downTurns;                             // 單位 圈
        private double lowest, highest;                        // 單位 V，看過最極端的一筆
        private double lastVolts = Double.NaN, stepVolts;      // 上一筆
        private double movedVolts, stillSec, responseVolts;

        EncoderWatch() {
            reset();
        }

        void reset() {
            minVolts = maxVolts = Double.NaN;
            lowest = Double.MAX_VALUE;
            highest = -Double.MAX_VALUE;
            upTurns = downTurns = movedVolts = stillSec = responseVolts = stepVolts = 0.0;
        }

        /** 每圈一次（主迴圈） */
        void update(SwerveModule module, double loopSec) {
            volts = module.getEncoderVolts();
            double delta = Double.isNaN(lastVolts) ? 0.0 : volts - lastVolts;
            lastVolts = volts;

            // 4-2 最低、最高
            // ! 經過接縫時偶爾會有一筆突波：變化比平常大很多的那一筆不算，不然 maxV 會量得太大
            double size = Math.abs(delta), step = size < kSeamVolts ? size : Math.abs(size - kSpanVolts);
            if (step <= kStepRatio * stepVolts + kNoiseVolts) {
                if (volts < lowest) {
                    if (lowest != Double.MAX_VALUE) minVolts = lowest;
                    lowest = volts;
                } else if (!(volts >= minVolts)) minVolts = volts;
                if (volts > highest) {
                    if (highest != -Double.MAX_VALUE) maxVolts = highest;
                    highest = volts;
                } else if (!(volts <= maxVolts)) maxVolts = volts;
            }
            stepVolts += 0.1 * (step - stepVolts);

            // 4-3 圈數：移動夠多才累加，停著時的雜訊不會越加越多
            movedVolts += size < kSeamVolts ? delta : delta - Math.signum(delta) * kSpanVolts;
            boolean moved = Math.abs(movedVolts) > kMoveVolts;
            if (moved) {
                if (movedVolts > 0) upTurns += movedVolts / kSpanVolts;
                else downTurns -= movedVolts / kSpanVolts;
            }

            // 4-4 回授：正功率時角度要變大
            double power = module.getLastTurnPower();
            if (moved) stillSec = 0.0;
            if (Math.abs(power) < kPushPower) {
                if (stillSec <= kStillSec) stillSec = 0.0;
            } else if (moved) {
                responseVolts += SwerveMath.clamp(movedVolts, -kDecideVolts, kDecideVolts) * (module.isServoReversed() ? -1 : 1) * Math.signum(power);
                responseVolts = SwerveMath.clamp(responseVolts, -2 * kDecideVolts, 2 * kDecideVolts);   // 修好之後很快就會變回對的
            } else stillSec += loopSec;
            if (moved) movedVolts = 0.0;
        }

        /** ok = 正功率角度變大 */
        String feedback() {
            return stillSec > kStillSec ? "still" : responseVolts > kDecideVolts ? "ok" : responseVolts < -kDecideVolts ? "wrong" : "";
        }
    }
}
