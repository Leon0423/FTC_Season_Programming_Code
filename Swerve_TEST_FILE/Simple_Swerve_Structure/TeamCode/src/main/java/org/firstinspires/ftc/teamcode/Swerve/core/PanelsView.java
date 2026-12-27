package org.firstinspires.ftc.teamcode.Swerve.core;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.panels.Panels;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/**
 * Panels 網頁顯示（只看，不調參）：場地上的車子與路徑、四輪角度、速度
 *
 * 怎麼看：電腦連機器 Wi-Fi，開 Panels 網頁 → Field（場地）、Graph（曲線）、Telemetry（數字）
 *
 * 用法：Init 呼叫 start()，每 0.1 s 呼叫一次 publish()，Stop 呼叫 stop()
 *
 * ! Panels 送資料會等網路，電腦斷 Wi-Fi 時會卡住呼叫的人，
 * ! 所以主迴圈只把這一刻的數字放進 latest，由背景執行緒去送；沒人開網頁就不送
 * * 想多看一條曲線（例如升降高度）：在 publish() 加一行 frame.add("升降", 數值)
 * ! 機構不要自己呼叫 PanelsTelemetry 的 update()：會跟這裡搶，底盤的曲線會不見
 * ! 不要用 @Configurable 調參：Constants 是 static final，網頁改了不會生效；調參用 OpMode「Swerve_Tuner」的網頁
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 開始 / 結束
 *   3. 主迴圈：交出資料
 *   4. 背景執行緒：送到網頁
 *   5. 內部類別 Frame
 */
public final class PanelsView {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private static final double kInchesPerMeter = 1.0 / 0.0254;   // Panels 場地用 inch
    private static final double kRobotRadiusInches = 8.0;         // 畫面上的車子大小，只影響顯示
    private static final long kPeriodMs = 100;                    // 送出週期

    private static volatile Frame latest;                  // 只留最新一張，來不及送的直接蓋掉
    private static ScheduledExecutorService worker;
    private static final double[] shownDeg = new double[8];   // 畫面上的角度（展開成連續值，跨 ±180° 不會跳線）

    private PanelsView() {
    }

    // =====================================================================
    // 2. 開始 / 結束
    // =====================================================================

    public static void start() {
        stop();
        worker = Executors.newSingleThreadScheduledExecutor(task -> {
            Thread thread = new Thread(task, "PanelsView");
            thread.setDaemon(true);
            return thread;
        });
        worker.scheduleWithFixedDelay(PanelsView::send, kPeriodMs, kPeriodMs, TimeUnit.MILLISECONDS);
    }

    public static void stop() {
        if (worker != null) worker.shutdownNow();
        worker = null;
        latest = null;
    }

    // =====================================================================
    // 3. 主迴圈：交出資料
    // =====================================================================

    /**
     * 交出這一刻的資料（沒有人開 Panels 網頁時直接略過）
     *
     * @param targetMps 這一圈要求的車速 (m/s)
     * @param pathXY    要畫的路徑點 {x0, y0, x1, y1, ...} (m)；沒有就傳 null
     */
    public static void publish(SwerveSubsystem swerve, double targetMps, double[] pathXY) {
        if (worker == null || Panels.INSTANCE.getClientsCount() == 0) return;
        Frame frame = new Frame();
        for (int i = 0; i < 4; i++) {
            SwerveModule module = swerve.getModule(i);
            double angleDeg = Math.toDegrees(module.getAngleRad());
            frame.add(module.getName() + " 目標", continuous(i, angleDeg + Math.toDegrees(module.getAngleErrorRad())));
            frame.add(module.getName() + " 實際", continuous(4 + i, angleDeg));
        }
        frame.add("要求速度", targetMps);
        frame.add("實際速度", swerve.getSpeedMps());
        frame.add("對準程度", swerve.getLastDriveScale());
        frame.add("電池", swerve.getBatteryVolts());
        frame.xInches = swerve.getPose().getX() * kInchesPerMeter;
        frame.yInches = swerve.getPose().getY() * kInchesPerMeter;
        frame.headingRad = swerve.getHeading();
        frame.pathXY = pathXY;
        latest = frame;
    }

    /** 角度展開成連續值 (deg) */
    private static double continuous(int slot, double deg) {
        shownDeg[slot] += Math.toDegrees(SwerveMath.angleWrapRad(Math.toRadians(deg - shownDeg[slot])));
        return shownDeg[slot];
    }

    // =====================================================================
    // 4. 背景執行緒：送到網頁
    // =====================================================================

    private static void send() {
        Frame frame = latest;
        if (frame == null) return;
        latest = null;   // 同一張不重送
        try {
            TelemetryManager telemetry = PanelsTelemetry.INSTANCE.getTelemetry();
            for (int i = 0; i < frame.names.size(); i++) telemetry.addData(frame.names.get(i), frame.values.get(i));
            telemetry.update();
            drawField(frame);
        } catch (Exception ignored) {
            // ! 例外不可往外丟：排程遇到例外會永久停止，畫面就不再更新
        }
    }

    private static void drawField(Frame frame) {
        FieldManager field = PanelsField.INSTANCE.getField();
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());   // 原點左下，+x 右、+y 上

        // 4-1 路徑（淡藍線）
        if (frame.pathXY != null) {
            field.setStyle("transparent", "#38bdf8", 0.75);
            for (int i = 2; i + 1 < frame.pathXY.length; i += 2) {
                field.moveCursor(frame.pathXY[i - 2] * kInchesPerMeter, frame.pathXY[i - 1] * kInchesPerMeter);
                field.line(frame.pathXY[i] * kInchesPerMeter, frame.pathXY[i + 1] * kInchesPerMeter);
            }
        }

        // 4-2 車子（橘色圓 + 車頭短線）
        field.setStyle("transparent", "#f59e0b", 0.75);
        field.moveCursor(frame.xInches, frame.yInches);
        field.circle(kRobotRadiusInches);
        field.line(frame.xInches + 1.4 * kRobotRadiusInches * Math.cos(frame.headingRad),
                frame.yInches + 1.4 * kRobotRadiusInches * Math.sin(frame.headingRad));
        field.update();
    }

    // =====================================================================
    // 5. 內部類別 Frame
    // =====================================================================

    /** 一張畫面的資料：交給背景執行緒之後就不再修改 */
    private static final class Frame {
        final List<String> names = new ArrayList<>();   // ! 名稱不能有冒號，Panels 的 Graph 用「名稱: 數字」解析
        final List<Double> values = new ArrayList<>();
        double xInches, yInches, headingRad;
        double[] pathXY;                          // 單位 m

        void add(String name, double value) {
            names.add(name);
            values.add(Math.round(value * 1000.0) / 1000.0);
        }
    }
}
