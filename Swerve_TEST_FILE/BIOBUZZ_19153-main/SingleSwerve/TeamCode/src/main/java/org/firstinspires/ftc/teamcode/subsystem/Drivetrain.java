package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * 底盤：持有 Pedro 的 Follower，並負責每圈更新一次定位
 *
 *   一般模式（Auto）：Loop() 呼叫 follower.update()，由 Pedro 輸出馬達
 *   直驅模式（TeleOp）：OpMode 自己輸出 SwerveModule，這裡只更新定位
 *
 * 檔案分區：
 *   1. 單例
 *   2. 欄位
 *   3. 直驅模式
 *   4. 生命週期
 */
public class Drivetrain extends OpBehavior {

    // =====================================================================
    // 1. 單例
    // =====================================================================

    private static final Drivetrain m_instance = new Drivetrain();

    static {
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    private Drivetrain() {
    }

    public static Drivetrain getInstance() {
        return m_instance;
    }

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private Follower m_follower;
    private boolean m_directDriveMode = false;
    private boolean m_localizerUpdated = false; // 這個 loop 是否已更新過定位

    /** 底盤停用或初始化失敗時回傳 null */
    public Follower getFollower() {
        return m_follower;
    }

    // =====================================================================
    // 3. 直驅模式
    // =====================================================================

    /** TeleOp 直接控 SwerveModule 時開啟：Loop() 只更新定位器，不呼叫 follower.update() 覆蓋馬達 */
    public void setDirectDriveMode(boolean enabled) {
        m_directDriveMode = enabled;
        m_localizerUpdated = false;
    }

    /**
     * 直驅模式：在 OpMode 的 Loop() 開頭先更新定位，控制才會用到這一圈的朝向
     * ! OpObject 先跑 OpMode.Loop() 再跑子系統 Loop()，不先呼叫的話，朝向永遠慢一圈
     */
    public void updateLocalizerForDirectDrive() {
        if (!m_directDriveMode || m_follower == null || m_localizerUpdated) {
            return;
        }
        Localizer localizer = Constants.getLocalizer();
        if (localizer != null) {
            localizer.update();
            m_localizerUpdated = true;
        }
    }

    // =====================================================================
    // 4. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        m_follower = null;
        setDirectDriveMode(false);
        Constants.reset(m_object.hardwareMap);
        // * 啟用開關與底盤類型只在 INIT 讀一次。
        // * 行駛中從 Panels 改掉的話，停止更新卻沒有歸零的馬達會維持最後的功率
        if (!Config.isDrivetrainEnable) {
            return;
        }
        try {
            m_follower = Constants.create(m_object.hardwareMap);
            m_follower.update();
        } catch (RuntimeException e) {
            m_follower = null;
            m_object.reportHardwareWarning("Drivetrain", "初始化失敗（已略過）：" + e.getMessage());
        }
    }

    @Override
    public void Start() {
    }

    @Override
    public void Loop() {
        if (m_follower == null) {
            return;
        }
        if (m_directDriveMode) {
            // * OpMode 這圈已經更新過就不再讀一次 I2C
            updateLocalizerForDirectDrive();
            m_localizerUpdated = false;
        } else {
            m_follower.update();
        }
    }

    @Override
    public void Stop() {
        m_directDriveMode = false;
        if (m_follower != null) {
            m_follower.stop();
            // ! follower.stop() 只切換成 IDLE，要等下一次 update() 才會停馬達，這裡必須直接停
            m_follower.drivetrain.stop();
            // * Pedro 停止時會改成 FLOAT（滑行），改回 BRAKE 讓車子盡快停住，存檔位置才準
            SwerveModule[] modules = Constants.getSwerveModules();
            if (modules != null) {
                for (SwerveModule module : modules) {
                    module.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                }
            }
            m_follower = null;
        }
    }
}
