package org.firstinspires.ftc.teamcode.config.util;

/**
 * Turret 參數（欄位與鏈式設定方法均依調適順序排列，詳見 tests/TUNING_GUIDE.md 階段 6）
 */
public class TurretConfig {
    public enum Mode {
        SERVO,
        CR
    }

    // ---------------------------------------------
    // 1. 共用基本設定（安裝幾何與模式）
    // ---------------------------------------------
    public Mode MODE = Mode.SERVO;
    // 砲台旋轉軸心相對機器人中心的安裝偏移（inch；車體座標：前為 +X、左為 +Y）
    public double TURRET_OFFSET_X = -1.5;
    public double TURRET_OFFSET_Y = 0.0;
    // 機器人距離目標點小於此距離（inch）時，不重新計算 atan2，避免在原點附近因雜訊抽搐
    public double MIN_AIM_DISTANCE = 1.0;
    // 旋轉輸出方向（+1.0 或 -1.0；逆時針 CCW 為正角方向）
    public double DIRECTION = -1.0;

    // ---------------------------------------------
    // 2. Servo Mode 調適順序：齒輪比/行程 → 中心點 → 限位
    // ---------------------------------------------
    public double GEAR_RATIO = 10.0 / 11.0; // 炮台齒數 ÷ Servo 齒數
    public double SERVO_RANGE_DEG = 350.0;
    public double TURRET_CENTER = 0.9;
    public double MIN_POSITION = 0.0;
    public double MAX_POSITION = 1.0;

    // ---------------------------------------------
    // 3. CR Mode 調適順序：編碼器電壓 → 方向與零點 → 死區/上限 → PIDF
    // ---------------------------------------------
    public String ENCODER_NAME = "turnEncoder";
    public double ANALOG_MIN_VOLTS = 0.0;
    public double ANALOG_MAX_VOLTS = 3.3;
    public double ENCODER_DIRECTION = 1.0;  // 逆時針為正；若方向相反設為 -1.0
    public double ENCODER_OFFSET_DEG = 0.0; // 砲台朝正前方（0°）時編碼器的原始角度（deg）
    public double CR_DEADBAND_DEG = 1.5;    // 誤差小於此角度（deg）時停止輸出
    public double CR_MAX_POWER = 1.0;       // CRServo 最大輸出功率（0 ~ 1）
    public double CR_KP = 0.02;             // power / deg
    public double CR_KI = 0.0;              // power / (deg * s)
    public double CR_KD = 0.0;              // power / (deg / s)
    public double CR_KF = 0.0;              // 靜摩擦前饋（power）
    // 目標速度前饋（power / (deg/s)）：底盤移動、旋轉時讓砲台跟得上目標；0 = 不使用
    // ! 直接改這裡，不要寫進 Config.turretConfig：工具貼上整段 turretConfig 時會把它洗掉
    // TODO: 量砲台滿功率轉速後填 1 / 轉速（例：360 deg/s → 0.0028）
    public double CR_KV = 0.0;

    // =============================================
    // Fluent setters（依調適順序）
    // =============================================
    public TurretConfig MODE(Mode MODE) {
        this.MODE = (MODE != null) ? MODE : Mode.SERVO;
        return this;
    }

    public TurretConfig TURRET_OFFSET_X(double TURRET_OFFSET_X) {
        this.TURRET_OFFSET_X = TURRET_OFFSET_X;
        return this;
    }

    public TurretConfig TURRET_OFFSET_Y(double TURRET_OFFSET_Y) {
        this.TURRET_OFFSET_Y = TURRET_OFFSET_Y;
        return this;
    }

    public TurretConfig MIN_AIM_DISTANCE(double MIN_AIM_DISTANCE) {
        this.MIN_AIM_DISTANCE = MIN_AIM_DISTANCE;
        return this;
    }

    public TurretConfig DIRECTION(double DIRECTION) {
        this.DIRECTION = DIRECTION;
        return this;
    }

    public TurretConfig GEAR_RATIO(double GEAR_RATIO) {
        this.GEAR_RATIO = GEAR_RATIO;
        return this;
    }

    public TurretConfig SERVO_RANGE_DEG(double SERVO_RANGE_DEG) {
        this.SERVO_RANGE_DEG = SERVO_RANGE_DEG;
        return this;
    }

    public TurretConfig TURRET_CENTER(double TURRET_CENTER) {
        this.TURRET_CENTER = TURRET_CENTER;
        return this;
    }

    public TurretConfig MIN_POSITION(double MIN_POSITION) {
        this.MIN_POSITION = MIN_POSITION;
        return this;
    }

    public TurretConfig MAX_POSITION(double MAX_POSITION) {
        this.MAX_POSITION = MAX_POSITION;
        return this;
    }

    public TurretConfig ENCODER_NAME(String ENCODER_NAME) {
        this.ENCODER_NAME = ENCODER_NAME;
        return this;
    }

    public TurretConfig ANALOG_MIN_VOLTS(double ANALOG_MIN_VOLTS) {
        this.ANALOG_MIN_VOLTS = ANALOG_MIN_VOLTS;
        return this;
    }

    public TurretConfig ANALOG_MAX_VOLTS(double ANALOG_MAX_VOLTS) {
        this.ANALOG_MAX_VOLTS = ANALOG_MAX_VOLTS;
        return this;
    }

    public TurretConfig ENCODER_DIRECTION(double ENCODER_DIRECTION) {
        this.ENCODER_DIRECTION = ENCODER_DIRECTION;
        return this;
    }

    public TurretConfig ENCODER_OFFSET_DEG(double ENCODER_OFFSET_DEG) {
        this.ENCODER_OFFSET_DEG = ENCODER_OFFSET_DEG;
        return this;
    }

    public TurretConfig CR_DEADBAND_DEG(double CR_DEADBAND_DEG) {
        this.CR_DEADBAND_DEG = CR_DEADBAND_DEG;
        return this;
    }

    public TurretConfig CR_MAX_POWER(double CR_MAX_POWER) {
        this.CR_MAX_POWER = CR_MAX_POWER;
        return this;
    }

    public TurretConfig CR_KP(double CR_KP) {
        this.CR_KP = CR_KP;
        return this;
    }

    public TurretConfig CR_KI(double CR_KI) {
        this.CR_KI = CR_KI;
        return this;
    }

    public TurretConfig CR_KD(double CR_KD) {
        this.CR_KD = CR_KD;
        return this;
    }

    public TurretConfig CR_KF(double CR_KF) {
        this.CR_KF = CR_KF;
        return this;
    }
}
