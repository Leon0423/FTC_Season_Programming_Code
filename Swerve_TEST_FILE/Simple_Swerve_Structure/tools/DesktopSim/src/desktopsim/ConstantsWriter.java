package desktopsim;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * 把調好的數字寫進 TeamCode 的常數檔：只換等號後面的值，註解與排版都不動
 *
 * * 啟動中心（調參網頁）與遙控模擬器共用；都是使用者按了「寫進程式」才會執行
 * ! 有任何一個找不到或格式不對，就全部不寫，不會只改一半
 */
final class ConstantsWriter {

    // 1. 只能改這三個檔、只能寫這幾種值
    private static final List<String> kFiles = List.of(
            "Swerve/Constants.java", "Swerve/pedro/PedroConstants.java", "subsystem/SubsystemConstants.java");
    private static final String kNumber = "-?\\d+(?:\\.\\d+)?";
    private static final Pattern kAllowedValue = Pattern.compile(kNumber + "|true|false"
            + "|\\{" + kNumber + "(?:, " + kNumber + ")*\\}"
            + "|new PidfGains\\(" + kNumber + ", " + kNumber + ", " + kNumber + "\\)"
            + "|RevHubOrientationOnRobot\\.(?:Logo|Usb)FacingDirection\\.[A-Z]+");

    private ConstantsWriter() {
    }

    /** 2. 一個要改的值。where = 在哪個 class 裡（不同機構都有 kP）；name = 常數名稱，四顆輪子填 kFrontLeftPod 這種：值是 PidfGains 就改轉向增益，是 true / false 就改驅動反轉 */
    static final class Edit {
        final String file, where, name, value;

        Edit(String file, String where, String name, String value) {
            this.file = file;
            this.where = where;
            this.name = name;
            this.value = value;
        }
    }

    /** 3. 寫入；回傳真的有改的（「名稱：舊 → 新」），本來就一樣的不算 */
    static synchronized List<String> write(Path teamcode, List<Edit> edits) throws IOException {
        Map<String, String> texts = new LinkedHashMap<>();
        List<String> changes = new ArrayList<>();
        for (Edit edit : edits) {
            if (!kFiles.contains(edit.file)) throw new IllegalArgumentException("不能改這個檔：" + edit.file);
            if (!edit.name.matches("\\w+") || !kAllowedValue.matcher(edit.value).matches()) {
                throw new IllegalArgumentException("不能寫這個值：" + edit.name + " = " + edit.value);
            }
            String text = texts.get(edit.file);
            if (text == null) text = Files.readString(teamcode.resolve(edit.file));
            texts.put(edit.file, replace(text, edit, changes));
        }
        if (changes.isEmpty()) return changes;
        for (Map.Entry<String, String> entry : texts.entrySet()) {
            Files.writeString(teamcode.resolve(entry.getKey()), entry.getValue());
        }
        return changes;
    }

    private static String replace(String text, Edit edit, List<String> changes) {
        // 3-1 只在指定的 class 裡找；pedro = 整個 PedroConstants
        int start = 0, end = text.length();
        if (!edit.where.equals("pedro")) {
            start = text.indexOf("static final class " + edit.where + " ");
            if (start < 0) throw new IllegalArgumentException(edit.file + " 裡找不到 " + edit.where);
            int next = text.indexOf("static final class ", start + 1);
            if (next > 0) end = next;
        }
        Pattern pattern = Pattern.compile(edit.value.startsWith("new PidfGains")
                ? "PodConfig " + edit.name + " = new PodConfig\\([^;]*?(new PidfGains\\([^)]*\\))\\);"
                // * PodConfig 前四個是名稱字串，第五個就是驅動反轉
                : edit.name.endsWith("Pod") ? "PodConfig " + edit.name + " = new PodConfig\\((?:\\s*\"[^\"]*\",){4}\\s*(?:/\\*.*?\\*/\\s*)?(true|false)"
                : "(?m)^[ \\t]*public static (?:final )?[\\w.\\[\\]]+ " + edit.name + "\\s*=\\s*([^;]*);");
        Matcher found = pattern.matcher(text).region(start, end);
        if (!found.find()) throw new IllegalArgumentException(edit.file + " 的 " + edit.where + " 裡找不到 " + edit.name);

        // 3-2 數字一樣就不動（130 和 130.0 算一樣）；整數補上 .0，跟檔案裡的寫法一致
        String old = found.group(1), value = edit.value.matches("-?\\d+") ? edit.value + ".0" : edit.value;
        if (normalize(old).equals(normalize(value))) return text;
        changes.add(edit.name + "：" + old + " → " + value);
        return text.substring(0, found.start(1)) + value + text.substring(found.end(1));
    }

    /** 去掉空白與小數尾端的 0，只用來比較 */
    private static String normalize(String value) {
        return value.replaceAll("\\s", "").replaceAll("(\\.\\d*?)0+(?!\\d)", "$1").replaceAll("\\.(?!\\w)", "");
    }
}
