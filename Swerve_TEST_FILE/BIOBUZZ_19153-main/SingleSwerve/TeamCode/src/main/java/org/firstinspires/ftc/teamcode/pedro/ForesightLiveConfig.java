package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

/**
 * Foresight 即時調參設定（Panels @Configurable）
 *
 *   可透過 FTC 工具箱「Foresight 即時調參插件」或 Panels 網頁即時修改，
 *   呼叫 syncTo(config) 即可在不重啟 OpMode 的情況下即時套用到運行中的 ForesightConfig。
 */
@Configurable
public class ForesightLiveConfig {

    // 1. 平移位置回饋 (kP)
    public static double forwardTranslationalKP = 0.1;
    public static double strafeTranslationalKP = 0.1;

    // 2. 速度前饋 (kV)
    public static double coastKV = 0.01;
    public static double brakeKV = 0.01;

    // 3. 航向控制與旋轉煞車預測
    public static double headingKP = 0.3;
    public static double headingBrakeLinear = 0.1;
    public static double headingBrakeQuadratic = 0.0;

    // 4. 平移煞車距離預測
    public static double forwardBrakeLinear = 0.1;
    public static double strafeBrakeLinear = 0.1;
    public static double forwardBrakeQuadratic = 0.001;
    public static double strafeBrakeQuadratic = 0.001;

    // 5. 底盤物理極限 (in/s, in/s²)
    public static double maxForwardVelocity = 60.0;
    public static double maxStrafeVelocity = 60.0;
    public static double naturalForwardDecel = 60.0;
    public static double naturalStrafeDecel = 60.0;

    // 上次套用的快照，用來偵測是否有數值變動
    private static double lastFwdKP = Double.NaN;
    private static double lastStrKP = Double.NaN;
    private static double lastCoastKV = Double.NaN;
    private static double lastBrakeKV = Double.NaN;
    private static double lastHeadKP = Double.NaN;
    private static double lastHeadLin = Double.NaN;
    private static double lastHeadQuad = Double.NaN;
    private static double lastFwdLin = Double.NaN;
    private static double lastStrLin = Double.NaN;
    private static double lastFwdQuad = Double.NaN;
    private static double lastStrQuad = Double.NaN;
    private static double lastMaxFwdV = Double.NaN;
    private static double lastMaxStrV = Double.NaN;
    private static double lastNatFwdD = Double.NaN;
    private static double lastNatStrD = Double.NaN;

    /** 無條件把目前所有數值套用到指定的 ForesightConfig */
    public static void applyTo(ForesightConfig c) {
        if (c == null) return;
        c.forwardTranslational.set(Controller.proportional(forwardTranslationalKP));
        c.strafeTranslational.set(Controller.proportional(strafeTranslationalKP));

        c.coast.set(Controller.proportionalFeedforward(coastKV));
        c.brake.set(Controller.proportionalFeedforward(brakeKV));

        c.headingFeedback.set(Controller.proportional(headingKP));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(headingBrakeLinear, headingBrakeQuadratic));

        c.linearBrakeCoefficients.set(Matrix.diag(forwardBrakeLinear, strafeBrakeLinear));
        c.quadraticBrakeCoefficients.set(Matrix.diag(forwardBrakeQuadratic, strafeBrakeQuadratic));

        c.maxAchievableForwardVelocity.set(maxForwardVelocity);
        c.maxAchievableStrafeVelocity.set(maxStrafeVelocity);
        c.naturalForwardDeceleration.set(naturalForwardDecel);
        c.naturalStrafeDeceleration.set(naturalStrafeDecel);

        snapshot();
    }

    /** 若任何數值被 Panels 修改，才重新套用到 config（適合每圈 loop 呼叫） */
    public static boolean syncIfChanged(ForesightConfig c) {
        if (c == null) return false;
        if (forwardTranslationalKP == lastFwdKP
                && strafeTranslationalKP == lastStrKP
                && coastKV == lastCoastKV
                && brakeKV == lastBrakeKV
                && headingKP == lastHeadKP
                && headingBrakeLinear == lastHeadLin
                && headingBrakeQuadratic == lastHeadQuad
                && forwardBrakeLinear == lastFwdLin
                && strafeBrakeLinear == lastStrLin
                && forwardBrakeQuadratic == lastFwdQuad
                && strafeBrakeQuadratic == lastStrQuad
                && maxForwardVelocity == lastMaxFwdV
                && maxStrafeVelocity == lastMaxStrV
                && naturalForwardDecel == lastNatFwdD
                && naturalStrafeDecel == lastNatStrD) {
            return false;
        }
        applyTo(c);
        return true;
    }

    private static void snapshot() {
        lastFwdKP = forwardTranslationalKP;
        lastStrKP = strafeTranslationalKP;
        lastCoastKV = coastKV;
        lastBrakeKV = brakeKV;
        lastHeadKP = headingKP;
        lastHeadLin = headingBrakeLinear;
        lastHeadQuad = headingBrakeQuadratic;
        lastFwdLin = forwardBrakeLinear;
        lastStrLin = strafeBrakeLinear;
        lastFwdQuad = forwardBrakeQuadratic;
        lastStrQuad = strafeBrakeQuadratic;
        lastMaxFwdV = maxForwardVelocity;
        lastMaxStrV = maxStrafeVelocity;
        lastNatFwdD = naturalForwardDecel;
        lastNatStrD = naturalStrafeDecel;
    }
}
