package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import org.json.JSONException;
import org.json.JSONObject;

import org.firstinspires.ftc.teamcode.Swerve.Constants.PidfGains;

import java.util.Arrays;
import java.util.Locale;

/**
 * 調參網頁的一次測試（共同部分）；實際的測試見 TurnTests、DriveTests、RouteTest、PedroTests、MechanismTests
 *
 * 誰在哪個執行緒跑：
 *   建構子（檢查參數）      HTTP 執行緒：參數寫錯馬上丟例外，車子完全不會動
 *   begin()、step()、end()  主迴圈
 *   appendRows()、toJson()  HTTP 執行緒：測試還在跑時就能一段一段拿資料，網頁的曲線才會跟著機器動
 *
 * ! rows 由主迴圈寫、HTTP 執行緒讀：只能用 addRow() 加，不可以改舊的資料
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 每種測試要寫的部分
 *   4. 記錄資料
 *   5. 結果 JSON
 *   6. 工具方法
 */
abstract class TunerTest {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    static final double kMaxTestSec = 60.0;       // 單位 s：一次測試最長時間

    // 1-1 測試內容（建構後不變；totalSec 由子類別的建構子算）
    final SwerveTuner host;
    final String kind;                            // 測試種類，例如 "pid"、"route"
    final boolean movesRobot;                     // true = 整台車會動
    final int stopCount;                          // 電腦送出時看到的 STOP 次數，-1 = 沒給（不檢查）
    double totalSec;                              // 單位 s
    private final String[] columns;               // rows 每一欄的名稱
    private final String paramsJson;              // 電腦送來的參數，原樣放回結果

    // 1-2 執行狀態（主迴圈寫）
    int id;
    long startNanos;
    double voltsStart, voltsMin, voltsEnd;
    String fault = null;                          // null = 正常跑完
    private final PidfGains[] turnGains = new PidfGains[4];   // 測試時實際使用的轉向增益
    private double headingKp;

    // 1-3 資料：先放進 rows，再把 rowCount 加 1（volatile），讀的一方才不會看到寫一半的
    private volatile float[][] rows = new float[1024][];
    private volatile int rowCount = 0;
    private String json = null;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    TunerTest(SwerveTuner host, String kind, boolean movesRobot, JSONObject params, String columns) {
        this.host = host;
        this.kind = kind;
        this.movesRobot = movesRobot;
        this.columns = columns.split(",");
        paramsJson = params.toString();
        stopCount = params.optInt("stopCount", -1);
    }

    // =====================================================================
    // 3. 每種測試要寫的部分
    // =====================================================================

    /** 開始前一次；丟例外 = 不能開始 */
    abstract void begin() throws JSONException;

    /** 每圈一次：輸出並記錄；回傳 null = 繼續，回傳文字 = 立刻中止（文字是原因） */
    abstract String step(double tSec);

    /** 測試結束時呼叫（跑完、故障、網頁按 STOP）：把測試中暫時改掉的設定改回來 */
    void end() {
    }

    /** true = 提早做完了（不用等到 totalSec） */
    boolean isDone() {
        return false;
    }

    /** 開始時就要給網頁的資料，例如 ",\"pathCm\":[...]" */
    String launchJson() throws JSONException {
        return "";
    }

    /** 這次測試實際用的參數（預設是四顆的轉向增益） */
    String gainsJson() {
        return host.turnGainsJson(turnGains);
    }

    /** 這種測試特有的結果，例如 ",\"startPower\":{...}" */
    String extraJson() {
        return "";
    }

    // =====================================================================
    // 4. 記錄資料
    // =====================================================================

    /** 記下測試開始時的增益與電壓（主迴圈，begin() 之後） */
    void recordStart() {
        for (int i = 0; i < 4; i++) turnGains[i] = host.modules[i].getTurnPidf();
        headingKp = host.drive.headingHoldKp;
        voltsStart = voltsMin = host.swerve.getBatteryVolts();
    }

    /** 加一筆；順序跟 columns 一樣 */
    void addRow(double... values) {
        float[] row = new float[values.length];
        for (int i = 0; i < row.length; i++) row[i] = (float) values[i];
        int count = rowCount;
        if (count == rows.length) rows = Arrays.copyOf(rows, count * 2);
        rows[count] = row;
        rowCount = count + 1;
    }

    /** 從第 from 筆開始，最多 limit 筆，寫成 [[...],[...]]（測試還在跑時也可以呼叫） */
    void appendRows(StringBuilder sb, int from, int limit) {
        int count = rowCount;             // ! 先讀 rowCount 再讀 rows（跟 addRow 寫入的順序相反）
        float[][] data = rows;
        int end = (int) Math.min(count, (long) from + limit);
        sb.append('[');
        for (int r = from; r < end; r++) {
            sb.append(r == from ? "[" : ",[");
            for (int c = 0; c < data[r].length; c++) {
                if (c > 0) sb.append(',');
                appendFixed(sb, data[r][c]);
            }
            sb.append(']');
        }
        sb.append(']');
    }

    // =====================================================================
    // 5. 結果 JSON（HTTP 執行緒，跑完之後）
    // =====================================================================

    synchronized String toJson() {
        if (json != null) return json;
        StringBuilder sb = new StringBuilder(2048 + rowCount * 80);
        sb.append(String.format(Locale.US,
                "{\"ok\":true,\"id\":%d,\"kind\":\"%s\",\"session\":\"%s\",\"fault\":%s,"
                        + "\"voltageStart\":%.2f,\"voltageMin\":%.2f,\"voltageEnd\":%.2f,\"headingKP\":%.3f,"
                        + "\"params\":%s,\"gains\":%s",
                id, kind, host.session, fault == null ? "null" : TunerHttpServer.quote(fault),
                voltsStart, voltsMin, voltsEnd, headingKp, paramsJson, gainsJson()));
        sb.append(extraJson());
        sb.append(",\"columns\":").append(columnsJson()).append(",\"rows\":");
        appendRows(sb, 0, Integer.MAX_VALUE);
        return json = sb.append('}').toString();
    }

    /** 每一欄的名稱，寫成 ["tSec","targetDeg",...] */
    String columnsJson() {
        return "[\"" + String.join("\",\"", columns) + "\"]";
    }

    // =====================================================================
    // 6. 工具方法
    // =====================================================================

    void checkTotalSec() {
        if (totalSec > kMaxTestSec) throw new IllegalArgumentException("測試太長，最多 " + (int) kMaxTestSec + " 秒");
    }

    /** 讀一個數字並檢查範圍，超出就丟例外（會變成 400）；fallback = null 代表一定要給 */
    static double readRange(JSONObject json, String key, double min, double max, Double fallback) {
        if (!json.has(key) && fallback != null) return fallback;
        double value = json.optDouble(key, Double.NaN);
        if (!(value >= min && value <= max)) {   // ! 這樣寫 NaN 也會被擋下來
            throw new IllegalArgumentException(String.format(Locale.US, "%s 要在 %s ~ %s", key, min, max));
        }
        return value;
    }

    /** 小數以 3 位小數加到字串（幾千個數字時，比 String.format 快很多） */
    private static void appendFixed(StringBuilder sb, float value) {
        long scaled = Math.round(value * 1000.0);
        if (scaled < 0) sb.append('-');
        scaled = Math.abs(scaled);
        String fraction = Long.toString(scaled % 1000);
        sb.append(scaled / 1000).append('.').append("000", 0, 3 - fraction.length()).append(fraction);
    }
}
