#!/usr/bin/env bash
# =====================================================================
# Swerve 電腦模擬器（Linux／macOS／Claude 雲端）：只做數值檢查，等於 Windows 的 run.ps1 check
#
#   ./run.sh                每台車各跑一遍；全部通過 → 結束代碼 0，有不通過或編譯失敗 → 1
#   ./run.sh twoShooter     只跑這台車（檔名 robot/<車名>_Constants.java）
#
# 需要 JDK 22 以上、curl、unzip；不用 Android Studio，第一次會從 Maven 下載 jar
# ! 編譯與檢查的做法跟 run.ps1 一樣，改其中一份要兩份一起改
# =====================================================================
set -euo pipefail
# ! 程式資料夾裡有中文檔名，語系不是 UTF-8 時 javac 讀不到那個資料夾（雲端預設就不是）
case "$(locale charmap 2>/dev/null)" in UTF-8) ;; *) export LC_ALL=C.UTF-8 ;; esac
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
main=$(cd "$here/../../TeamCode/src/main" && pwd)
java_dir="$main/java" ; robot_dir="$java_dir/org/firstinspires/ftc/teamcode/robot"
out="$here/out/check" ; lib="$here/out/lib"
fail() { echo "! $*" >&2; exit 1; }

# 0. 環境與車
# * TunerSim 用到 JDK 22 才有的 java.lang.foreign；系統預設太舊時，改用另外裝好的那一份
major() { "$1/java" -version 2>&1 | sed -nE 's/.*version "([0-9]+).*/\1/p' | head -1; }
jdk=''
for folder in "${JAVA_HOME:-}/bin" "$(dirname "$(command -v javac || echo /none/javac)")" /usr/lib/jvm/*/bin; do
    if [ -x "$folder/javac" ] && [ "$(major "$folder")" -ge 22 ]; then jdk=$folder; break; fi
done
[ -n "$jdk" ] || fail '需要 JDK 22 以上。Ubuntu／Claude 雲端：apt-get update && apt-get install -y openjdk-25-jdk-headless'
robots=()
for file in "$robot_dir"/*_Constants.java; do
    [ -e "$file" ] && robots+=("$(basename "$file" _Constants.java)")
done
[ ${#robots[@]} -gt 0 ] || fail 'robot 資料夾裡沒有 <車名>_Constants.java'
run=("${robots[@]}")
if [ $# -gt 0 ]; then
    [[ " ${robots[*]} " == *" $1 "* ]] || fail "沒有這台車：$1（有 ${robots[*]}）"
    run=("$1")
fi

# 1. 下載 jar：版本從 build.dependencies.gradle 讀，升級 SDK 時不用改這裡
version() {
    local found
    found=$(sed -nE "s/.*'$1:([^']+)'.*/\1/p" "$here/../../build.dependencies.gradle" | head -1)
    [ -n "$found" ] || fail "build.dependencies.gradle 裡找不到 $1"
    echo "$found"
}
fetch() {   # 群組 名稱 版本 副檔名 → 印出 jar 的路徑；aar 只取裡面的 classes.jar
    local jar="$lib/$2-$3.jar" temp="$lib/$2-$3.$$.tmp"
    if [ ! -s "$jar" ]; then
        curl -fsSL --retry 3 -o "$temp" "https://repo1.maven.org/maven2/${1//.//}/$2/$3/$2-$3.$4" || fail "下載失敗：$2 $3"
        if [ "$4" = aar ]; then unzip -p "$temp" classes.jar > "$temp.jar" && mv "$temp.jar" "$jar"; rm -f "$temp"; else mv "$temp" "$jar"; fi
    fi
    echo "$jar"
}
mkdir -p "$lib"
sdk=$(version org.firstinspires.ftc:RobotCore) ; pedro=$(version com.pedropathing:revhub)
robot_core=$(fetch org.firstinspires.ftc RobotCore "$sdk" aar)
hardware=$(fetch org.firstinspires.ftc Hardware "$sdk" aar)
revhub=$(fetch com.pedropathing revhub "$pedro" aar)
pedro_core=$(fetch com.pedropathing core "$pedro" jar)
org_json=$(fetch org.json json 20260814 jar)   # 手機內建，電腦上要另外拿
class_path="$robot_core:$hardware:$revhub:$pedro_core:$org_json"

# 2. 編譯
rm -rf "$out" && mkdir -p "$out"
# 2-1 車的清單：格式跟 TeamCode/build.gradle、run.ps1 一樣，內容沒變就不寫
news=$(printf ', new org.firstinspires.ftc.teamcode.robot.%s_Constants()' "${robots[@]}") ; news=${news:2}
cat > "$out/RobotList.java" <<EOF
package org.firstinspires.ftc.teamcode.robot.config;

// ! 自動產生，不要手改：照 robot/ 裡的 <車名>_Constants.java 寫出來
final class RobotList {
    static RobotConfig[] create() {
        return new RobotConfig[]{$news};
    }
}
EOF
list="$robot_dir/config/RobotList.java"
if ! [ -f "$list" ] || ! tr -d '\r' < "$list" | cmp -s - "$out/RobotList.java"; then cp "$out/RobotList.java" "$list"; fi
rm "$out/RobotList.java"
# 2-2 替身、檢查程式、全部的 OpMode
files=("$here/src/desktopsim/PhysicsCheck.java")
while IFS= read -r file; do files+=("$file"); done < <(
    find "$here/stub" -name '*.java'
    grep -rlE --include='*.java' '^[[:space:]]*(@TeleOp|@Autonomous|.*RegisterGlobalBehavior\(new )' "$java_dir")
"$jdk/javac" -encoding UTF-8 -nowarn -proc:none -implicit:class -cp "$class_path" \
    -sourcepath "$here/src:$here/stub:$java_dir" -d "$out" "${files[@]}" || fail '編譯失敗，請看上面的錯誤訊息'

# 3. 執行：每台車各開一個程式一起跑，跑完再照順序印
echo '檢查中，約 1 分鐘…'
pids=() ; failed=()
for name in "${run[@]}"; do
    "$jdk/java" "-Dsim.robot=$name" --enable-native-access=ALL-UNNAMED -Dstdout.encoding=UTF-8 -Dstderr.encoding=UTF-8 \
        -cp "$out:$class_path" desktopsim.PhysicsCheck "$main/assets" > "$out/$name.txt" 2>&1 &
    pids+=($!)
done
for i in "${!run[@]}"; do
    wait "${pids[$i]}" || failed+=("${run[$i]}")
    printf '\n########## 車 %s ##########\n' "${run[$i]}"
    cat "$out/${run[$i]}.txt"
done
[ ${#failed[@]} -eq 0 ] || fail "有不通過的車：${failed[*]}"
