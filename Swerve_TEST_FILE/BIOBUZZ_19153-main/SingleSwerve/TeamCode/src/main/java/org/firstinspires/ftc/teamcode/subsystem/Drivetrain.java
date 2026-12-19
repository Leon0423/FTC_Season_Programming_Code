package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Drivetrain extends OpBehavior {
    private Drivetrain() {
    }

    private static Drivetrain m_instance;

    static {
        m_instance = new Drivetrain();
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    public static Drivetrain getInstance() {
        return m_instance;
    }

    private Follower m_follower;
    private boolean m_directDriveMode = false;

    public Follower getFollower() {
        return m_follower;
    }

    /** TeleOp 直接控 SwerveModule 時開啟：Loop() 只更新定位器，不呼叫 follower.update() 覆蓋馬達 */
    public void setDirectDriveMode(boolean enabled) {
        m_directDriveMode = enabled;
    }

    @Override
    public void Init() {
        m_follower = null;
        m_directDriveMode = false;
        if (!Config.isDrivetrainEnable) {
            return;
        }
        try {
            m_follower = Constants.create(m_object.hardwareMap);
            if (m_follower != null) {
                m_follower.update();
            }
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
        if (m_follower != null && Config.isDrivetrainEnable) {
            if (m_directDriveMode) {
                Localizer localizer = Constants.getLocalizer();
                if (localizer != null) {
                    localizer.update();
                }
            } else {
                m_follower.update();
            }
        }
    }

    @Override
    public void Stop() {
        m_directDriveMode = false;
        if (m_follower != null) {
            m_follower.stop();
            m_follower = null;
        }
    }
}
