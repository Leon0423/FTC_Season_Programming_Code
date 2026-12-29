package org.firstinspires.ftc.teamcode.arch.utils;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * 即時調整：OpMode 把「執行中可以改的東西」登記在這裡，電腦的 Driver Hub 網頁就會自動長出按鈕與滑桿
 *
 * 用法（範例見 Swerve_TeleOp 第 6 區）：
 *   Init   begin()，再用 number() / choice() / action() 一個一個登記
 *   每圈   apply() 套用網頁送來的值；publish() 交出這一刻的數字
 *   Stop   end()
 *
 * * 真的機器走 DriverStation（HTTP），模擬器直接呼叫，兩邊是同一份程式
 * ! 網頁送來的值先排隊，apply() 才套用：HTTP 執行緒不可以碰硬體
 * * 沒有人開網頁時 apply()、publish() 幾乎不花時間，比賽時不影響 loop
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 登記（主迴圈）
 *   3. 每圈（主迴圈）
 *   4. 網頁（HTTP 執行緒）
 *   5. 內部類別 Item
 */
public final class LiveTune {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private static final double kWatchedSec = 2.0;    // 單位 s：這麼久沒有網頁來問，就不用交資料
    private static final double kStaleSec = 1.0;      // 單位 s：資料比這個舊 = OpMode 已經停了

    // ! 主迴圈與 HTTP 執行緒都會用，讀寫清單要 synchronized
    private static final Map<String, Item> items = new LinkedHashMap<>();
    private static int version = 0;                   // 清單換過幾次，網頁看到變了才重畫
    private static final Map<String, double[]> pending = new ConcurrentHashMap<>();   // 排隊等 apply() 的值
    // * 按 STOP 再 INIT，調過的值還在；重開 App 才回到常數檔的值
    private static final Map<String, Double> remembered = new HashMap<>();

    private static final Map<String, JSONObject> extras = new LinkedHashMap<>();   // 除了滑桿以外要給網頁看的資料，見 show()

    private static volatile long askedNanos = System.nanoTime() - (long) (kWatchedSec * 1e9);
    private static volatile Frame latest;

    /** 某一圈的全部數字；做好之後就不再改，兩個執行緒才能共用 */
    private static final class Frame {
        final long nanos = System.nanoTime();
        final Map<String, Double> values = new LinkedHashMap<>();
        Map<String, double[]> view;
    }

    private LiveTune() {
    }

    // =====================================================================
    // 2. 登記（主迴圈）
    // =====================================================================

    /** Init 最前面呼叫：清掉上一個 OpMode 登記的 */
    public static synchronized void begin() {
        end();
    }

    /** Stop 呼叫：記住調過的值，網頁上的滑桿收起來 */
    public static synchronized void end() {
        for (Item item : items.values()) {
            if (item.constant != null) remembered.put(item.key, item.getter.getAsDouble());
        }
        items.clear();
        extras.clear();
        pending.clear();
        latest = null;
        version++;
    }

    /** 一個數字（滑桿）；group = 網頁上的小標題 */
    public static Item number(String group, String key, String label, String unit, double min, double max, double step,
                              DoubleSupplier getter, DoubleConsumer setter) {
        Item item = new Item(group, key, label, getter, v -> setter.accept(v[0]));
        item.unit = unit;
        item.min = min;
        item.max = max;
        item.step = step;
        return add(item);
    }

    /** 幾選一（按鈕）；值 = 第幾個，從 0 開始 */
    public static Item choice(String group, String key, String label, String[] names, DoubleSupplier getter, DoubleConsumer setter) {
        Item item = new Item(group, key, label, getter, v -> setter.accept(v[0]));
        item.names = names;
        item.max = names.length - 1;
        item.step = 1.0;
        return add(item);
    }

    /** 一次給好幾個數字的命令（例如車子的位置），網頁不會自動畫出來 */
    public static void action(String key, int size, Consumer<double[]> setter) {
        Item item = new Item("", key, "", null, setter);
        item.size = size;
        add(item);
    }

    /**
     * 不常變的整包資料（例如實測記錄）：變了才呼叫一次，跟著 describe() 送給網頁
     * ! 交出來之後不可以再改它：HTTP 執行緒會讀
     */
    public static synchronized void show(String name, JSONObject data) {
        extras.put(name, data);
        version++;
    }

    private static synchronized Item add(Item item) {
        items.put(item.key, item);
        version++;
        return item;
    }

    // =====================================================================
    // 3. 每圈（主迴圈）
    // =====================================================================

    /** 套用網頁送來的值；InitLoop 與 Loop 的最前面呼叫 */
    public static void apply() {
        if (pending.isEmpty()) return;
        synchronized (LiveTune.class) {
            for (String key : pending.keySet()) {
                double[] value = pending.remove(key);
                Item item = items.get(key);
                if (item != null) item.setter.accept(value);
                else if (key.equals("reset")) resetAll();
            }
        }
    }

    /** 可以寫進常數檔的，全部放回常數檔的值 */
    private static void resetAll() {
        for (Item item : items.values()) if (item.constant != null) item.setter.accept(new double[]{item.saved});
    }

    /** true = 有網頁在看；沒有的話不用花時間準備資料 */
    public static boolean isWatched() {
        return !items.isEmpty() && System.nanoTime() - askedNanos < kWatchedSec * 1e9;
    }

    /** 交出這一刻的數字；view = 網頁畫圖用的（位置、角度…），名稱對名稱 */
    public static void publish(Map<String, double[]> view) {
        Frame frame = new Frame();
        for (Item item : items.values()) if (item.getter != null) frame.values.put(item.key, item.getter.getAsDouble());
        frame.view = view;
        latest = frame;
    }

    // =====================================================================
    // 4. 網頁（HTTP 執行緒）
    // =====================================================================

    /** true = 正在跑的 OpMode 有開放即時調整 */
    public static synchronized boolean isOn() {
        return !items.isEmpty();
    }

    /** 網頁改了一個值；text = 數字，好幾個用逗號隔開。內容不對丟 IllegalArgumentException */
    public static synchronized void set(String key, String text) {
        if ("reset".equals(key)) {
            pending.put(key, new double[0]);
            return;
        }
        Item item = key == null ? null : items.get(key);
        if (item == null || text == null) throw new IllegalArgumentException("現在沒有這個參數可以調：" + key);
        String[] parts = text.split(",");
        if (parts.length != item.size) throw new IllegalArgumentException(key + " 要 " + item.size + " 個數字");
        double[] value = new double[parts.length];
        for (int i = 0; i < value.length; i++) {
            value[i] = Double.parseDouble(parts[i]);
            if (Double.isNaN(value[i]) || Double.isInfinite(value[i])) throw new IllegalArgumentException("不是數字：" + text);
            if (item.getter != null) value[i] = Math.max(item.min, Math.min(item.max, value[i]));
        }
        if (item.names != null) value[0] = Math.rint(value[0]);
        pending.put(key, value);
    }

    /** 有哪些可以調；version 變了網頁才重抓 */
    public static synchronized JSONObject describe() throws JSONException {
        JSONArray list = new JSONArray();
        for (Item item : items.values()) if (item.getter != null) list.put(item.toJson());
        JSONObject json = new JSONObject().put("ok", true).put("version", version).put("items", list);
        for (Map.Entry<String, JSONObject> extra : extras.entrySet()) json.put(extra.getKey(), extra.getValue());
        return json;
    }

    /** 最新的數字；OpMode 沒開放、或已經停了就是 null。呼叫它 = 告訴主迴圈有人在看 */
    public static JSONObject snapshot() throws JSONException {
        askedNanos = System.nanoTime();
        Frame frame = latest;
        if (frame == null || System.nanoTime() - frame.nanos > kStaleSec * 1e9) return null;
        JSONObject values = new JSONObject(), view = new JSONObject();
        for (Map.Entry<String, Double> entry : frame.values.entrySet()) values.put(entry.getKey(), orNull(entry.getValue()));
        for (Map.Entry<String, double[]> entry : frame.view.entrySet()) {
            JSONArray numbers = new JSONArray();
            for (double number : entry.getValue()) numbers.put(orNull(number));
            view.put(entry.getKey(), numbers);
        }
        return new JSONObject().put("version", version).put("values", values).put("view", view);
    }

    /** JSON 沒有 NaN（還沒填、讀不到）；4 位小數就夠 */
    private static Object orNull(double value) {
        return Double.isNaN(value) || Double.isInfinite(value) ? JSONObject.NULL : Math.round(value * 1e4) / 1e4;
    }

    // =====================================================================
    // 5. 內部類別 Item
    // =====================================================================

    public static final class Item {
        private final String group, key, label;
        private final DoubleSupplier getter;          // null = action()，沒有值可以看
        private final Consumer<double[]> setter;
        private int size = 1;
        private String unit = "", hint = "";
        private double min, max, step;
        private String[] names;                       // null = 數字
        private String file, where, constant;         // 常數檔裡的位置；null = 不能寫進程式
        private List<String> codes;                   // 幾選一寫進程式時的寫法，例如 AimMode.POINT
        private double saved = Double.NaN;            // 常數檔裡的值

        private Item(String group, String key, String label, DoubleSupplier getter, Consumer<double[]> setter) {
            this.group = group;
            this.key = key;
            this.label = label;
            this.getter = getter;
            this.setter = setter;
        }

        public Item hint(String text) {
            hint = text;
            return this;
        }

        /**
         * 對應 SubsystemConstants 裡的哪個常數：網頁可以寫進程式，重按 INIT 也會記得調過的值
         * * 兩個數字登記同一個常數 = 陣列 {第一個, 第二個}
         */
        public Item constant(String where, String constant, double saved) {
            this.file = "subsystem/SubsystemConstants.java";
            this.where = where;
            this.constant = constant;
            this.saved = saved;
            Double last = remembered.get(key);
            if (last != null) setter.accept(new double[]{last});
            return this;
        }

        /** 同上，常數是 enum：codes 的順序要跟按鈕一樣 */
        public Item constant(String where, String constant, Enum<?> saved, Enum<?>[] codes) {
            this.codes = new ArrayList<>();
            for (Enum<?> code : codes) this.codes.add(saved.getDeclaringClass().getSimpleName() + "." + code.name());
            return constant(where, constant, saved.ordinal());
        }

        private JSONObject toJson() throws JSONException {
            JSONObject json = new JSONObject().put("group", group).put("key", key).put("label", label).put("hint", hint);
            if (names != null) json.put("names", new JSONArray(Arrays.asList(names)));
            else json.put("unit", unit).put("min", min).put("max", max).put("step", step);
            if (constant != null) json.put("file", file).put("where", where).put("constant", constant).put("def", orNull(saved));
            if (codes != null) json.put("codes", new JSONArray(codes));
            return json;
        }
    }
}
