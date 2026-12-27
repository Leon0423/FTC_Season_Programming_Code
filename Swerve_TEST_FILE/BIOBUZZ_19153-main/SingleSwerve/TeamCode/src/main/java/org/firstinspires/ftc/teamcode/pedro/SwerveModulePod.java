package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;

import java.util.Map;

/**
 * 把自己的 SwerveModule 包成 Pedro Pathing 的 SwervePod
 *
 *   Pedro 內建的 Swerve（Drivetrain）負責：DrivePowers → 每顆模組的「方向 + 功率」
 *   這個類別負責：把 Pedro 的角度慣例換成 SwerveModule 的慣例，再交給 SwerveModule 輸出。
 *
 * 角度慣例（從 Swerve.computePodPowers 推出）：
 *   Pedro 輪向空間：x = 機器右方、y = 機器前方 → θ = 0 朝右、θ = π/2 朝前，逆時針為正
 *   SwerveModule：  0 = 朝前，逆時針為正
 *   換算：模組角度 = θ − π/2；反過來 θ = 模組角度 + π/2
 *
 * 對 Pedro 的介面一律用「Pedro 輪向空間」：
 *   getAngle()、adjustThetaForEncoder()、move() 三者同一個慣例，只在這個類別內部換成模組角度。
 *   ! Pedro 的 Swerve.stop() 會呼叫 move(getAngle(), 0, true)，
 *   ! 所以 getAngle() 一定要回傳 Pedro 慣例，不然 move() 會多扣一次 π/2（目標角度差 90°）
 *
 * 模組位置（getOffset）慣例：
 *   x = 往前 (in)，y = 往「右」(in)（與 Pedro 旋轉向量公式配合推出）
 *   ⚠ 上機用 Tests → Driving Test 純旋轉確認：四輪要成切線、轉向要正確，
 *     不對就把 Constants.kPodOffsetYSign 改成 +1。
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 感測器讀取
 *   4. 控制輸出
 *   5. 除錯資料
 *   6. 內部計算
 */
public class SwerveModulePod implements SwervePod {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private final SwerveModule module;  // 自己的 Swerve 模組
    private final Vector2D offset;      // 模組相對機器中心的位置 (in)

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /**
     * @param module  已建立好的 SwerveModule
     * @param offset  模組位置 (in)，慣例見類別說明
     */
    public SwerveModulePod(SwerveModule module, Vector2D offset) {
        this.module = module;
        this.offset = offset;
    }

    // =====================================================================
    // 3. 感測器讀取
    // =====================================================================

    @Override
    public String name() {
        return module.getName();
    }

    @Override
    public Vector2D getOffset() {
        return offset;
    }

    /**
     * 目前輪向（Pedro 輪向空間，0 = 朝右、π/2 = 朝前）
     * * 回傳快取值，在 move() 裡每個 loop 更新一次（Pedro 算 cos 縮放時最多落後一個 loop）
     */
    @Override
    public double getAngle() {
        return toPedroAngle(module.getTurningPosition());
    }

    /**
     * Pedro 輪向空間 θ → 與 getAngle() 同一慣例（Swerve 用來算平均 cos 縮放）
     * * getAngle() 已經是 Pedro 慣例，所以這裡不用換算
     */
    @Override
    public double adjustThetaForEncoder(double wheelTheta) {
        return SwerveModule.angleWrap(wheelTheta);
    }

    // =====================================================================
    // 4. 控制輸出
    // =====================================================================

    /**
     * @param targetAngleRad     Pedro 輪向空間的目標角度 (rad)
     * @param drivePower         驅動功率 (0 ~ 1)
     * @param ignoreAngleChanges true = 轉向伺服不出力
     */
    @Override
    public void move(double targetAngleRad, double drivePower, boolean ignoreAngleChanges) {
        // 4-1 讀一次轉向編碼器（含合理檢查）；FAULT 時 setDesiredPower 會自己停
        // ? Pedro 不會「四顆一起停」，只停壞掉那一顆；比賽前若要更保守需另外處理
        module.update();

        // 4-2 輸出
        // ! 不要在這裡乘電壓補償：這時四輪已經正規化，個別放大會改變四輪比例（見 Constants.getVoltageScale）
        module.setDesiredPower(toModuleAngle(targetAngleRad), drivePower, ignoreAngleChanges);
    }

    @Override
    public void setToFloat() {
        module.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void setToBreak() {
        module.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // =====================================================================
    // 5. 除錯資料
    // =====================================================================

    @Override
    public Map<String, Object> debug() {
        return module.getDebugMap();
    }

    // =====================================================================
    // 6. 內部計算
    // =====================================================================

    /** Pedro 輪向空間（0 = 朝右）→ SwerveModule 角度（0 = 朝前），包到 -π ~ π */
    private static double toModuleAngle(double wheelTheta) {
        return SwerveModule.angleWrap(wheelTheta - Math.PI / 2.0);
    }

    /** SwerveModule 角度（0 = 朝前）→ Pedro 輪向空間（0 = 朝右），包到 -π ~ π */
    private static double toPedroAngle(double moduleRad) {
        return SwerveModule.angleWrap(moduleRad + Math.PI / 2.0);
    }
}
