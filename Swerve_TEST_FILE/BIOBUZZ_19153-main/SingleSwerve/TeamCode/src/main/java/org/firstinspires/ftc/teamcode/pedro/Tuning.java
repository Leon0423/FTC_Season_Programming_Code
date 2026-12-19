package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * Pedro 自動調參程序註冊
 *
 *   有 @Tuner 的 static 方法會被 TunerScanner 自動掃到，出現在 Pedro 調參網頁上。
 *   建議順序：Tests(Driving) → Pinpoint Tuner → Foresight Tuner → Tests(Line / Curve / Hold)
 *
 * 檔案分區：
 *   1. 定位調參
 *   2. 演算法調參
 *   3. 測試
 */
public class Tuning {

    // =====================================================================
    // 1. 定位調參
    // =====================================================================

    @Tuner(name = "Pinpoint Tuner")
    public static Procedure pinpoint() {
        return new PinpointTuner();
    }

    // =====================================================================
    // 2. 演算法調參
    // =====================================================================

    @Tuner(name = "Foresight Tuner")
    public static Procedure foresight() {
        return new ForesightTuner(Constants::createLocalizer, Constants::createDrivetrain);
    }

    // =====================================================================
    // 3. 測試
    // =====================================================================

    @Tuner(name = "Tests")
    public static Procedure tests() {
        return new Tests(Constants::createDrivetrain, Constants::createLocalizer,
                () -> new Foresight(Constants.getActiveForesightConfig()));
    }
}
