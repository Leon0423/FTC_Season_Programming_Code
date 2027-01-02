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
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/**
 * 把調好的數字寫進 TeamCode 的常數檔：只換等號後面的值，註解與排版都不動
 * ! 有任何一個找不到或格式不對，就全部不寫，不會只改一半
 * ! 各車不同的值在 robot/<車名>_Constants.java：網頁仍然用常數檔的名字，這裡自己轉過去
 * ! where 是 ShooterA、ShooterB = 那台車的 addShooter("A")、addShooter("B") 那一段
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
            + "|GoBildaPinpointDriver\\.EncoderDirection\\.(?:FORWARD|REVERSED)");
    private static final List<String> kPodFields = List.of(
            "driveMotorReversed", "turnServoReversed", "analogMinVolts", "analogMaxVolts", "turnHalfSpeedPower", "fallbackOffsetDeg");
    private static final String kUnitNumbers = "turret(?:Direction|OffsetXInches|OffsetYInches|CenterPosition|EncoderDirection|EncoderOffsetDeg|AngleTrimDeg)";
    private static final String kUnitArrays = "distanceInches|rpm|angleRpm";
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

    /** 給網頁的回答；robot = 這些數字是哪一台車調的，null = 只有一台時不用講 */
    static String reply(Path teamcode, List<Edit> edits, boolean checkOnly, String robot) throws IOException, JSONException {
        return new JSONObject().put("ok", true).put("changes",
                new JSONArray(checkOnly ? diff(teamcode, edits, new LinkedHashMap<>(), robot) : write(teamcode, edits, robot))).toString();
    }

    /** 網頁送來的車名；沒有是 null */
    static String robotOf(String text) throws JSONException {
        String robot = new JSONObject(text).optString("robot");
        return robot.isEmpty() ? null : robot;
    }

    /** 這台車的參數檔（相對 teamcode） */
    static String robotFile(Path teamcode, String robot) throws IOException {
        if (robot == null) {
            try (Stream<Path> files = Files.list(teamcode.resolve("robot"))) {
                List<String> names = files.map(path -> path.getFileName().toString())
                        .filter(name -> name.endsWith("_Constants.java")).collect(Collectors.toList());
                if (names.size() != 1) throw new IllegalArgumentException("有 " + names.size() + " 台車的參數檔，要先知道是哪一台");
                return "robot/" + names.get(0);
            }
        }
        String file = "robot/" + robot + "_Constants.java";
        // ! 車名是網頁送來的：只收英數字，才不會跑到別的資料夾
        if (!robot.matches("\\w+") || !Files.exists(teamcode.resolve(file))) {
            throw new IllegalArgumentException("電腦上沒有這台車的參數檔：" + file + "（機器上的程式可能是舊的，重新安裝）");
        }
        return file;
    }

    /** 3. 寫入，再把檔案讀回來核對 */
    static synchronized List<String> write(Path teamcode, List<Edit> edits, String robot) throws IOException {
        Map<String, String> texts = new LinkedHashMap<>();
        List<String> changes = diff(teamcode, edits, texts, robot);
        if (changes.isEmpty()) return changes;
        for (Map.Entry<String, String> entry : texts.entrySet()) {
            Files.writeString(teamcode.resolve(entry.getKey()), entry.getValue());
        }
        List<String> left = diff(teamcode, edits, new LinkedHashMap<>(), robot);
        if (!left.isEmpty()) throw new IOException("寫了，但讀回來不一樣：" + left);
        return changes;
    }

    /** 檔案裡跟 edits 不一樣的 */
    private static List<String> diff(Path teamcode, List<Edit> edits, Map<String, String> texts, String robot) throws IOException {
        List<String> changes = new ArrayList<>();
        if (edits.isEmpty()) return changes;
        String robotFile = robotFile(teamcode, robot);
        for (Edit edit : edits) {
            if (!kFiles.contains(edit.file)) throw new IllegalArgumentException("不能改這個檔：" + edit.file);
            if (!edit.name.matches("\\w+(?:\\.\\w+)?") || !kAllowedValue.matcher(edit.value).matches()) {
                throw new IllegalArgumentException("不能寫這個值：" + edit.name + " = " + edit.value);
            }
            if (edit.where.matches("Shooter[AB]")) {
                texts.put(robotFile, replaceUnit(read(teamcode, texts, robotFile), edit, robotFile, changes));
                continue;
            }
            // 這個值在那台車的檔案裡就改那邊，不然（各車共用的）改常數檔
            String group = edit.where.replace("Constants", "").toLowerCase(Locale.ROOT), file = robotFile;
            String own = read(teamcode, texts, robotFile);
            int dot = edit.name.indexOf('.');
            boolean perRobot = Pattern.compile("(?m)^[ \\t]*" + group + "\\." + (dot < 0 ? edit.name : edit.name.substring(0, dot)) + "\\s*=")
                    .matcher(own).find();
            if (!perRobot) file = edit.file;
            texts.put(file, replace(read(teamcode, texts, file), edit, perRobot ? group : null, changes));
        }
        return changes;
    }

    private static String read(Path teamcode, Map<String, String> texts, String file) throws IOException {
        String text = texts.get(file);
        return text != null ? text : Files.readString(teamcode.resolve(file));
    }

    /** group 不是 null = text 是那台車的檔案，寫法是「group.名稱 = 值;」 */
    private static String replace(String text, Edit edit, String group, List<String> changes) {
        // 3-1 常數檔只在指定的 class 裡找
        int start = 0, end = text.length();
        if (group == null && !edit.where.equals("pedro")) {
            start = text.indexOf("static final class " + edit.where + " ");
            if (start < 0) throw new IllegalArgumentException(edit.file + " 裡找不到 " + edit.where);
            int next = text.indexOf("static final class ", start + 1);
            if (next > 0) end = next;
        }
        int dot = edit.name.indexOf('.'), field = kPodFields.indexOf(edit.name.substring(dot + 1));
        if (dot > 0 && (field < 0 || !edit.value.matches(field < 2 ? "true|false" : kNumber))) {
            throw new IllegalArgumentException("不能寫這個值：" + edit.name + " = " + edit.value);
        }
        String base = dot < 0 ? edit.name : edit.name.substring(0, dot);
        String head = group == null ? "public static (?:final )?[\\w.\\[\\]]+ " + base : group + "\\." + base;
        String pod = head + " = new PodConfig\\(";
        Pattern pattern = Pattern.compile(edit.value.startsWith("new PidfGains")
                ? pod + "[^;]*?(new PidfGains\\([^)]*\\))\\);"
                : dot > 0 ? pod + "(?:\\s*\"[^\"]*\",){4}"
                        + "(?:" + kPodValue.replace("(true", "(?:true") + ",){" + field + "}" + kPodValue
                : "(?m)^[ \\t]*" + head + "\\s*=\\s*([^;]*);");
        Matcher found = pattern.matcher(text).region(start, end);
        if (!found.find()) throw new IllegalArgumentException(edit.file + " 的 " + edit.where + " 裡找不到 " + edit.name);

        // 3-2 數字一樣就不動
        String old = found.group(1), value = edit.value.matches("-?\\d+") ? edit.value + ".0" : edit.value;
        if (old.startsWith("RobotConfig.current")) throw new IllegalArgumentException("這台車的參數檔沒有這一項：" + edit.name + "（只有雙砲台車才填）");
        // 車的檔案裡陣列寫成 new double[]{…}
        if (value.startsWith("{") && old.startsWith("new ")) value = old.substring(0, old.indexOf('{')) + value;
        if (normalize(old).equals(normalize(value))) return text;
        changes.add(edit.name + "：" + old + " → " + value);
        return text.substring(0, found.start(1)) + value + text.substring(found.end(1));
    }

    /** 3-3 一座砲台的值：先找那一段的變數名稱，才不會寫到另一座 */
    private static String replaceUnit(String text, Edit edit, String robotFile, List<String> changes) {
        if (!edit.value.matches(edit.name.matches(kUnitArrays) ? "\\{.*" : edit.name.matches(kUnitNumbers) ? kNumber : "(?!)")) {
            throw new IllegalArgumentException("不能寫這個值：" + edit.name + " = " + edit.value);
        }
        String unit = edit.where.substring("Shooter".length()), place = robotFile + " 的砲台 " + unit;
        // 前面有 / 的是註解，不算
        Matcher block = onlyOne("(?m)^[^/\\n]*?(\\w+)\\s*=\\s*addShooter\\(\"" + unit + "\"\\)", text, place + "（addShooter(\"" + unit + "\")）");
        Matcher found = onlyOne("(?m)^[^/\\n]*?(?<![\\w.])" + block.group(1) + "\\." + edit.name + "\\s*=\\s*([^;]*);", text, place + "的 " + edit.name);
        String old = found.group(1), value = edit.value.startsWith("{") ? "new double[]" + edit.value : edit.value.matches("-?\\d+") ? edit.value + ".0" : edit.value;
        if (normalize(old).equals(normalize(value))) return text;
        changes.add("砲台 " + unit + " 的 " + edit.name + "：" + old + " → " + value);
        return text.substring(0, found.start(1)) + value + text.substring(found.end(1));
    }

    private static Matcher onlyOne(String regex, String text, String what) {
        Matcher found = Pattern.compile(regex).matcher(text);
        int count = 0;
        while (found.find()) count++;
        if (count != 1) throw new IllegalArgumentException(what + (count == 0 ? "找不到" : "寫了 " + count + " 次，不知道要改哪一個"));
        found.reset();
        found.find();
        return found;
    }

    /** 去掉空白與小數尾端的 0，只用來比較 */
    private static String normalize(String value) {
        return value.replaceAll("\\s", "").replaceAll("(\\.\\d*?)0+(?!\\d)", "$1").replaceAll("\\.(?!\\w)", "");
    }
}
