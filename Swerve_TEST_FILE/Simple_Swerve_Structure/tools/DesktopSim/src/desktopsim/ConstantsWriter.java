package desktopsim;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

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
            + "|RevHubOrientationOnRobot\\.(?:Logo|Usb)FacingDirection\\.[A-Z]+"
            + "|AimMode\\.(?:POINT|LINE|CHORD|PROJECTION)"
            + "|GoBildaPinpointDriver\\.EncoderDirection\\.(?:FORWARD|REVERSED)");
    private static final List<String> kPodFields = List.of(
            "driveMotorReversed", "turnServoReversed", "analogMinVolts", "analogMaxVolts", "turnHalfSpeedPower", "fallbackOffsetDeg");
    private static final String kPodValue = "\\s*(?:/\\*.*?\\*/\\s*)?(true|false|" + kNumber + ")";

    private ConstantsWriter() {
    }

    /** 2. 一個要改的值 */
    static final class Edit {
        final String file, where, name, value;

        Edit(String file, String where, String name, String value) {
            this.file = file;
            this.where = where;
            this.name = name;
            this.value = value;
        }
    }

    /** 網頁送來的 {"edits":[{"file","where","name","value"}]} */
    static List<Edit> parse(String text) throws JSONException {
        JSONArray list = new JSONObject(text).getJSONArray("edits");
        List<Edit> edits = new ArrayList<>();
        for (int i = 0; i < list.length(); i++) {
            JSONObject edit = list.getJSONObject(i);
            edits.add(new Edit(edit.getString("file"), edit.getString("where"), edit.getString("name"), edit.getString("value")));
        }
        return edits;
    }

    /** 給網頁的回答 */
    static String reply(Path teamcode, List<Edit> edits, boolean checkOnly) throws IOException, JSONException {
        return new JSONObject().put("ok", true).put("changes", new JSONArray(checkOnly ? diff(teamcode, edits, new LinkedHashMap<>()) : write(teamcode, edits))).toString();
    }

    /** 3. 寫入，再把檔案讀回來核對 */
    static synchronized List<String> write(Path teamcode, List<Edit> edits) throws IOException {
        Map<String, String> texts = new LinkedHashMap<>();
        List<String> changes = diff(teamcode, edits, texts);
        if (changes.isEmpty()) return changes;
        for (Map.Entry<String, String> entry : texts.entrySet()) {
            Files.writeString(teamcode.resolve(entry.getKey()), entry.getValue());
        }
        List<String> left = diff(teamcode, edits, new LinkedHashMap<>());
        if (!left.isEmpty()) throw new IOException("寫了，但讀回來不一樣：" + left);
        return changes;
    }

    /** 檔案裡跟 edits 不一樣的 */
    private static List<String> diff(Path teamcode, List<Edit> edits, Map<String, String> texts) throws IOException {
        List<String> changes = new ArrayList<>();
        for (Edit edit : edits) {
            if (!kFiles.contains(edit.file)) throw new IllegalArgumentException("不能改這個檔：" + edit.file);
            if (!edit.name.matches("\\w+(?:\\.\\w+)?") || !kAllowedValue.matcher(edit.value).matches()) {
                throw new IllegalArgumentException("不能寫這個值：" + edit.name + " = " + edit.value);
            }
            String text = texts.get(edit.file);
            if (text == null) text = Files.readString(teamcode.resolve(edit.file));
            texts.put(edit.file, replace(text, edit, changes));
        }
        return changes;
    }

    private static String replace(String text, Edit edit, List<String> changes) {
        // 3-1 只在指定的 class 裡找
        int start = 0, end = text.length();
        if (!edit.where.equals("pedro")) {
            start = text.indexOf("static final class " + edit.where + " ");
            if (start < 0) throw new IllegalArgumentException(edit.file + " 裡找不到 " + edit.where);
            int next = text.indexOf("static final class ", start + 1);
            if (next > 0) end = next;
        }
        int dot = edit.name.indexOf('.'), field = kPodFields.indexOf(edit.name.substring(dot + 1));
        if (dot > 0 && (field < 0 || !edit.value.matches(field < 2 ? "true|false" : kNumber))) {
            throw new IllegalArgumentException("不能寫這個值：" + edit.name + " = " + edit.value);
        }
        Pattern pattern = Pattern.compile(edit.value.startsWith("new PidfGains")
                ? "PodConfig " + edit.name + " = new PodConfig\\([^;]*?(new PidfGains\\([^)]*\\))\\);"
                : dot > 0 ? "PodConfig " + edit.name.substring(0, dot) + " = new PodConfig\\((?:\\s*\"[^\"]*\",){4}"
                        + "(?:" + kPodValue.replace("(true", "(?:true") + ",){" + field + "}" + kPodValue
                : "(?m)^[ \\t]*public static (?:final )?[\\w.\\[\\]]+ " + edit.name + "\\s*=\\s*([^;]*);");
        Matcher found = pattern.matcher(text).region(start, end);
        if (!found.find()) throw new IllegalArgumentException(edit.file + " 的 " + edit.where + " 裡找不到 " + edit.name);

        // 3-2 數字一樣就不動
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
