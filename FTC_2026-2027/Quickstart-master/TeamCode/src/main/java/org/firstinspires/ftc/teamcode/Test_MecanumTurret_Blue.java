package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;
import com.seattlesolvers.solverslib.hardware.RevIMU;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * 藍方麥輪 + 單 Servo 砲台 + 出射角 Servo + 飛輪測試 TeleOp。
 *
 * <p>這個 OpMode 刻意使用 iterative {@link OpMode}，讓 init、start、loop、stop
 * 的責任清楚分開：</p>
 * <ul>
 *     <li>{@code init()} 只取得硬體參照、設定方向與模式，不下馬達功率，也不移動 Servo。</li>
 *     <li>{@code start()} 將 Pinpoint 置於設定的起始姿態，並執行歸位動作。</li>
 *     <li>{@code loop()} 每一輪更新底盤、Pinpoint、砲台、出射角與飛輪。</li>
 * </ul>
 *
 * <p>硬體設定檔名稱預設為：</p>
 * <pre>
 * frontLeft, frontRight, backLeft, backRight, imu, pinpoint,
 * intakeL, intakeR, shovelL, shovelR, turret_servo (或 turret), hood_servo, flywheel
 * </pre>
 * 若 Robot Configuration 使用不同名稱，只需修改下方硬體名稱常數。
 *
 * <p><b>座標系先讀這裡：</b>本程式沿用 {@link FieldConstants} 的場地座標，場地中心是
 * (0, 0)，從觀眾視角看 X+ 向右、Y+ 遠離觀眾。Pinpoint 的 pose 是「Pinpoint 參考點」
 * 在這個場地座標中的位置；籃框座標是固定的場地座標，不會因為機器起始位置改變。
 * 起始位置的工作是告訴 Pinpoint「目前這個參考點在場地哪裡」。</p>
 */
@TeleOp(name = "TEST Mecanum Turret BLUE", group = "Test")
public class Test_MecanumTurret_Blue extends OpMode {

    // ===================== 硬體設定名稱 =====================
    private static final String FRONT_LEFT_NAME = "frontLeft";
    private static final String FRONT_RIGHT_NAME = "frontRight";
    private static final String BACK_LEFT_NAME = "backLeft";
    private static final String BACK_RIGHT_NAME = "backRight";
    private static final String IMU_NAME = "imu";
    private static final String PINPOINT_NAME = "pinpoint";
    private static final String INTAKE_LEFT_NAME = "intakeL";
    private static final String INTAKE_RIGHT_NAME = "intakeR";
    private static final String SHOVEL_LEFT_NAME = "shovelL";
    private static final String SHOVEL_RIGHT_NAME = "shovelR";
    private static final String TURRET_SERVO_NAME = "turret_servo";
    private static final String TURRET_SERVO_LEGACY_NAME = "turret";
    private static final String HOOD_SERVO_NAME = "hood_servo";
    private static final String FLYWHEEL_NAME = "flywheel";

    // ===================== 底盤 =====================
    private static final double SUB_DRIVER_SCALE = 0.10;
    private static final double STICK_DEADZONE = 0.05;
    private static final boolean FIELD_CENTRIC_ON_START = true;

    // * RevIMU.getHeading() 回傳度；SolversLib MecanumDrive 要求弧度。
    // * 若實機轉向後 telemetry 發現 heading 正負相反，才改為 -1.0；不要拿它代替
    // * Pinpoint pod offset，因為它是角度方向校正。
    private static final double IMU_HEADING_SIGN = 1.0;

    // ===================== Pinpoint 與場地 =====================

    /* *
     * Pinpoint pod offset 的正負定義（單位：英寸）：
     *
     * 1. PINPOINT_X_POD_OFFSET_IN：X/forward pod 相對於 Pinpoint 參考點的左右距離。
     *    pod 在機器左側 => 正值；pod 在機器右側 => 負值。
     *    這裡的 X pod 不是場地 X 軸，也不是「機器向前的讀值」，而是 Pinpoint
     *    手冊對該顆 odometry pod 的安裝偏移命名。
     *
     * 2. PINPOINT_Y_POD_OFFSET_IN：Y/strafe pod 相對於參考點的前後距離。
     *    pod 在機器前方 => 正值；pod 在機器後方 => 負值。
     *    這裡的 Y pod 不是場地 Y 軸；它是負責側向位移的那顆 pod。
     *
     * 量測條件：機器斷電或架高，先在機架上找出 Pinpoint 的參考中心，再量「參考中心
     * 到 pod 安裝中心線」的垂直距離。量的是機構位置，不是 encoder ticks，也不是
     * 機器移動後從 telemetry 讀出的數字。若使用官方 goBILDA 安裝架，應以 Pinpoint
     * tuner 量出的結果覆蓋下方 0.0；正負號仍依上面的左右／前後規則判斷。
     */
    private static final double PINPOINT_X_POD_OFFSET_IN = 0.0;
    private static final double PINPOINT_Y_POD_OFFSET_IN = 0.0;

    /*
     * 起始 pose 是 Pinpoint 參考點在場地中的絕對位置，不是籃框位置，也不是砲口位置。
     *
     * 推算方式：先以場地中心為 (0,0)，從觀眾視角量出機器中心（更精確地說是
     * Pinpoint 參考點）到場地中心的水平距離。向右為 START_X_IN 正值、向左為負值；
     * 遠離觀眾為 START_Y_IN 正值、靠近觀眾為負值。若以 tile 為單位，可先用
     *   X = 向右 tile 數 * 24 + 該 tile 內偏移量
     *   Y = 遠離觀眾 tile 數 * 24 + 該 tile 內偏移量
     * 再用捲尺修正。START_HEADING_DEG 的 0° 是機器朝場地 +Y，正角度依
     * TurretAiming 的定義逆時針增加。
     *
     * 量測條件：機器放在比賽實際起始姿態、Pinpoint 參考點對準場地標線後，先固定
     * START_X/Y，再把機器前進方向與 +Y 的夾角量成 START_HEADING_DEG。程式不會從
     * 籃框反推起始 pose；若起始 pose 填錯，Pinpoint 讀到的機器到籃框角度也會跟著錯。
     */
    private static final double START_X_IN = 0.0;
    private static final double START_Y_IN = 0.0;
    private static final double START_HEADING_DEG = 0.0;

    /*
     * 砲口 offset 是「砲口實際發射點」相對於 Pinpoint 參考點的機器人座標。
     * 不要把它和 pod offset 混用：pod offset 是 Pinpoint 用來修正 odometry 的硬體
     * 安裝位置；砲口 offset 是瞄準與射程計算要使用的幾何位置。
     *
     * forward：砲口在參考點前方為正、後方為負。
     * left：砲口在機器左方為正、右方為負。
     * 量測條件：以 Pinpoint 參考中心為起點，量到球真正離開機器的中心位置；不要量
     * 到砲管外殼或砲台旋轉軸，除非那就是你要代入的發射點。這兩個值通常用 CAD
     * 或捲尺量一次即可，程式再依機器 heading 把它轉成場地 X/Y。
     */
    private static final double MUZZLE_FORWARD_OFFSET_IN = 0.0;
    private static final double MUZZLE_LEFT_OFFSET_IN = 0.0;

    /*
     * true：每一輪比較 RED_CELL 與 BLUE_CELL 的實際距離，選較近的籃框。
     * 這讓機器跨過場地中線後能自動把 target 換到另一個籃框。
     * false：固定使用藍方籃框；如果比賽規則只允許某一個籃框，可改成 false。
     */
    private static final boolean AUTO_SELECT_NEAREST_HIVE = true;

    /*
     * 切換遲滯。機器在兩個籃框距離幾乎相同時，不要因 Pinpoint 雜訊每輪切換。
     * 例如設 3 英寸，只有新籃框至少近 3 英寸才會換 target。這不是場地 offset，
     * 而是控制邏輯的穩定化參數。
     */
    private static final double TARGET_SWITCH_HYSTERESIS_IN = 3.0;

    // ===================== 共通 Servo 設定 =====================
    private static final double SERVO_STEP = 0.01;

    // ===================== 鏟花 =====================
    private static final double SHOVEL_SERVO_RANGE_DEG = 355.0;
    private static final double SHOVEL_UP_DEG = 130.0;
    private static final double SHOVEL_DOWN_DEG = 250.0;
    private static final double SHOVEL_UP_POS = SHOVEL_UP_DEG / SHOVEL_SERVO_RANGE_DEG;
    private static final double SHOVEL_DOWN_POS = SHOVEL_DOWN_DEG / SHOVEL_SERVO_RANGE_DEG;

    // ===================== 砲台單 Servo =====================
    // SERVO_RANGE_DEG 是整個 Servo command 0..1 對應的總角度，不是中心到端點的角度。
    private static final double TURRET_SERVO_RANGE_DEG = 355.0;
    private static final double TURRET_CENTER_POS = 0.50;
    private static final double TURRET_SERVO_MIN_POS = 0.03;
    private static final double TURRET_SERVO_MAX_POS = 0.97;
    private static final double TURRET_MIN_ANGLE_DEG = -165.0;
    private static final double TURRET_MAX_ANGLE_DEG = 165.0;
    private static final double TURRET_HOME_ANGLE_DEG = 0.0;
    private static final double TURRET_MANUAL_STEP_DEG = 2.0;

    /*
     * Servo offset 校正方式：先讓機器固定在已知 heading，手動把砲台調到真正朝機器
     * 正前方，再觀察程式命令的 position。若 position 0.5 對應的實際方向偏右/偏左，
     * 以「需要補回的角度」填 TURRET_SERVO_OFFSET_DEG。方向若完全相反，才把
     * TURRET_SERVO_DIRECTION 改為 -1.0。這個 offset 是砲台的機械零點誤差，不是
     * Pinpoint 的位置誤差；應在砲台已安裝、連桿鎖緊、Servo 未超出軟體限位時量測。
     */
    private static final double TURRET_SERVO_DIRECTION = 1.0;
    private static final double TURRET_SERVO_OFFSET_DEG = 0.0;

    // ===================== 出射角 Servo =====================
    // 這些是機構的邏輯角度與 Servo 位置端點，需依實機連桿重新量測。
    private static final double HOOD_MIN_ANGLE_DEG = 20.0;
    private static final double HOOD_MAX_ANGLE_DEG = 55.0;
    private static final double HOOD_HOME_ANGLE_DEG = 35.0;
    private static final double HOOD_STEP_DEG = 1.0;
    private static final double HOOD_SERVO_MIN_POS = 0.20;
    private static final double HOOD_SERVO_MAX_POS = 0.80;
    /* *
     * 出射角 Servo offset 是 position 修正量；正值使最後命令 position 增加。
     * 量測條件：以量角器確認實際出射角，再和 telemetry 顯示的邏輯角比較，逐步調整。
     */
    private static final double HOOD_SERVO_OFFSET_POS = 0.0;

    // ===================== 飛輪與拋物線 RPM =====================
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double FLYWHEEL_MIN_RPM = 0.0;
    private static final double FLYWHEEL_MAX_RPM = 6000.0;

    // 可直接替換的拋物線校正係數：RPM = A*d^2 + B*d + C，d 單位為英寸。
    // d 是「砲口發射點到目前 target 的水平距離」，不是 Pinpoint 到 target 的距離。
    // 這是預設起始值，必須用實機不同距離的命中資料重新校正。
    private static final double RPM_DISTANCE_A = 0.15;
    private static final double RPM_DISTANCE_B = 28.0;
    private static final double RPM_DISTANCE_C = 2800.0;

    // 用拋體模型估算出射速度，供 telemetry 與之後的物理模型校正使用。
    private static final double GRAVITY_IN_PER_SEC2 = 386.09;
    private static final double EXIT_HEIGHT_IN = 15.0;
    private static final double TARGET_HEIGHT_IN = FieldConstants.HIVE_PIVOT_H;
    private static final double FLYWHEEL_RADIUS_IN = 1.50;
    private static final double FLYWHEEL_SLIP_FACTOR = 1.10;

    // ===================== 硬體物件 =====================
    private MecanumDrive drive;
    private RevIMU imu;
    private GoBildaPinpointDriver pinpoint;

    private DcMotorEx intakeL;
    private DcMotorEx intakeR;
    private DcMotorEx flywheel;
    private Servo shovelL;
    private Servo shovelR;
    private Servo turretServo;
    private Servo hoodServo;

    // ===================== 邏輯物件與狀態 =====================
    private final TurretAiming aiming = new TurretAiming();
    private boolean fieldCentric = FIELD_CENTRIC_ON_START;
    private boolean autoAimEnabled = true;
    private boolean flywheelOn = false;

    private double shovelPos = SHOVEL_UP_POS;
    private double manualTurretAngleDeg = TURRET_HOME_ANGLE_DEG;
    private double turretTrimDeg = 0.0;
    private double hoodAngleDeg = HOOD_HOME_ANGLE_DEG;

    private Pose2D robotPose;
    private double muzzleXIn;
    private double muzzleYIn;
    private double targetXIn;
    private double targetYIn;
    // true=目前瞄 BLUE_CELL，false=目前瞄 RED_CELL；不是隊伍顏色旗標，而是動態 target。
    private boolean targetIsBlueHive = true;
    private boolean targetSelectionInitialized = false;
    private double blueHiveDistanceIn;
    private double redHiveDistanceIn;
    private double turretTargetAngleDeg;
    private double shotDistanceIn;
    private double targetFlywheelRpm;
    private double targetFlywheelPower;
    private double requiredExitVelocityInPerSec;
    private double physicsFlywheelRpm;

    // ===================== 按鍵邊緣狀態 =====================
    private boolean lastDriveModeButton;
    private boolean lastAutoAimButton;
    private boolean lastTipButton;
    private boolean lastShovelToggle;
    private boolean lastShovelUp;
    private boolean lastShovelDown;
    private boolean lastTurretRight;
    private boolean lastTurretLeft;
    private boolean lastHoodUp;
    private boolean lastHoodDown;
    private boolean lastFlywheelOn;
    private boolean lastFlywheelOff;

    // ===================== OpMode 生命週期 =====================

    /**
     * 只做硬體取得與設定，不呼叫 setPower、setVelocity、drive 或 setPosition。
     */
    @Override
    public void init() {
        // init 可能在 Driver Station 等待很久，所以這裡只建立物件與設定方向；
        // 任何會讓輪子、飛輪或 Servo 動作的命令都留到 start()。
        initDriveHardware();
        initMechanismHardware();
        initPinpointHardware();

        fieldCentric = FIELD_CENTRIC_ON_START;
        autoAimEnabled = true;
        flywheelOn = false;
        targetIsBlueHive = true;
        targetSelectionInitialized = false;
        shovelPos = SHOVEL_UP_POS;
        manualTurretAngleDeg = TURRET_HOME_ANGLE_DEG;
        hoodAngleDeg = HOOD_HOME_ANGLE_DEG;

        telemetry.addLine("TEST Mecanum Turret BLUE ready");
        telemetry.addLine("Start 後才會執行砲台、出射角與其他機構歸位");
        telemetry.addData("Drive mode", fieldCentric ? "ABSOLUTE / FIELD" : "RELATIVE / ROBOT");
        telemetry.update();
    }

    /**
     * 啟動後才做 Pinpoint 歸零、姿態設定與 Servo 歸位。
     */
    @Override
    public void start() {
        // resetPosAndIMU 必須在機器靜止時執行；它把 Pinpoint 的 odometry 起點與 IMU
        // heading 校正好，接著 setPosition 將這個起點標記到 FieldConstants 座標系。
        pinpoint.resetPosAndIMU();
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH,
                START_X_IN,
                START_Y_IN,
                AngleUnit.DEGREES,
                START_HEADING_DEG
        ));
        imu.reset();
        aiming.reset();
        // 每次重新開始都從藍方作為初始 target；第一輪 updatePinpoint 會依實際位置
        // 比較兩個籃框並在需要時改成 RED。
        targetIsBlueHive = true;
        targetSelectionInitialized = false;

        // 這些是啟動後才允許的歸位動作。
        turretServo.setPosition(turretAngleToServoPosition(TURRET_HOME_ANGLE_DEG));
        hoodServo.setPosition(hoodAngleToServoPosition(HOOD_HOME_ANGLE_DEG));
        shovelL.setPosition(shovelPos);
        shovelR.setPosition(shovelPos);
        flywheel.setVelocity(0.0);
        intakeL.setPower(0.0);
        intakeR.setPower(0.0);

        resetButtonStates();
    }

    @Override
    public void loop() {
        // 先讀位置，再用同一輪的位置計算 target、砲台角度與飛輪距離。
        updatePinpoint();
        updateDriveMode();
        updateDrive();
        updateIntake();
        updateShovel();
        updateTurret();
        updateHood();
        updateFlywheel();
        updateTelemetry();
        updateButtonStates();
    }

    @Override
    public void stop() {
        // OpMode 結束時只關閉會持續輸出的馬達；Servo 保留最後位置，避免停止瞬間
        // 又額外移到未知位置。
        if (drive != null) drive.stop();
        if (intakeL != null) intakeL.setPower(0.0);
        if (intakeR != null) intakeR.setPower(0.0);
        if (flywheel != null) flywheel.setVelocity(0.0);
    }

    // ===================== 硬體初始化 =====================

    /**
     * 建立四顆麥輪、設定右側馬達方向與煞車模式，並初始化 Rev IMU。
     * 這裡故意不呼叫 drive、setPower 或 setVelocity，因此 init 階段不會驅動底盤。
     */
    private void initDriveHardware() {
        MotorEx frontLeft = new MotorEx(hardwareMap, FRONT_LEFT_NAME);
        MotorEx frontRight = new MotorEx(hardwareMap, FRONT_RIGHT_NAME);
        MotorEx backLeft = new MotorEx(hardwareMap, BACK_LEFT_NAME);
        MotorEx backRight = new MotorEx(hardwareMap, BACK_RIGHT_NAME);

        // 使用一種反轉來源：這裡由 MotorEx 設定右側反向，因此 MecanumDrive 關閉自動反轉。
        frontLeft.setInverted(false);
        backLeft.setInverted(false);
        frontRight.setInverted(true);
        backRight.setInverted(true);
        frontLeft.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        drive = new MecanumDrive(false, frontLeft, frontRight, backLeft, backRight);

        imu = new RevIMU(hardwareMap, IMU_NAME);
        imu.init();
    }

    /**
     * 取得 intake、鏟花、砲台、出射角與飛輪的硬體參照。
     * setDirection、setMode、setZeroPowerBehavior 都是控制器設定，不會主動讓機構運轉；
     * 真正的 Servo setPosition 與馬達輸出放在 start/loop。
     */
    private void initMechanismHardware() {
        intakeL = hardwareMap.get(DcMotorEx.class, INTAKE_LEFT_NAME);
        intakeR = hardwareMap.get(DcMotorEx.class, INTAKE_RIGHT_NAME);
        intakeR.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shovelL = hardwareMap.get(Servo.class, SHOVEL_LEFT_NAME);
        shovelR = hardwareMap.get(Servo.class, SHOVEL_RIGHT_NAME);
        shovelR.setDirection(Servo.Direction.REVERSE);

        // TeleOpMode 使用 turret_servo，而 Test_MainTeleOp 使用 turret；兩者都支援。
        turretServo = getTurretServo();
        hoodServo = hardwareMap.get(Servo.class, HOOD_SERVO_NAME);

        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /**
     * 優先尋找 turret_servo；若目前 Robot Configuration 沿用 Test_MainTeleOp 的 turret
     * 名稱，就使用 legacy 名稱。這只處理硬體命名差異，不改變 Servo 的方向或 offset。
     */
    private Servo getTurretServo() {
        try {
            return hardwareMap.get(Servo.class, TURRET_SERVO_NAME);
        } catch (RuntimeException missingPrimaryName) {
            return hardwareMap.get(Servo.class, TURRET_SERVO_LEGACY_NAME);
        }
    }

    /**
     * 設定 Pinpoint 的 pod 類型、pod 方向與幾何 offset。
     * offset 的正負定義請回到常數區的長註解；這裡只把已量測的數字交給 SDK。
     */
    private void initPinpointHardware() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        pinpoint.setOffsets(PINPOINT_X_POD_OFFSET_IN, PINPOINT_Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.setEncoderDirections(
                // X pod 正常時機器向前移動，讀值增加；Y pod 正常時機器向左移動，讀值增加。
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
    }

    // ===================== Pinpoint 與底盤 =====================

    /**
     * 讀取 Pinpoint pose，將砲口從機器人座標轉成場地座標，再更新最近籃框與射擊距離。
     *
     * <p>Pinpoint 回傳的 robotPose 是參考點位置；瞄準不能直接拿它當砲口位置，
     * 因為砲口可能在機器前方或側邊。這裡依 heading 旋轉 muzzle offset，最後才把
     * 砲口與 FieldConstants 的 target 做距離計算。</p>
     */
    private void updatePinpoint() {
        pinpoint.update();
        robotPose = pinpoint.getPosition();

        double robotX = robotPose.getX(DistanceUnit.INCH);
        double robotY = robotPose.getY(DistanceUnit.INCH);
        double robotHeadingDeg = robotPose.getHeading(AngleUnit.DEGREES);

        // 將砲口的機器人座標轉成場地座標，讓距離與瞄準都以砲口為參考。
        // TurretAiming 採用 0°=+Y；換成 Java atan2 使用的 math convention 時要 +90°。
        double headingMathRad = Math.toRadians(robotHeadingDeg + 90.0);
        double forwardX = Math.cos(headingMathRad);
        double forwardY = Math.sin(headingMathRad);
        double leftX = Math.cos(headingMathRad + Math.PI / 2.0);
        double leftY = Math.sin(headingMathRad + Math.PI / 2.0);
        muzzleXIn = robotX + MUZZLE_FORWARD_OFFSET_IN * forwardX + MUZZLE_LEFT_OFFSET_IN * leftX;
        muzzleYIn = robotY + MUZZLE_FORWARD_OFFSET_IN * forwardY + MUZZLE_LEFT_OFFSET_IN * leftY;

        updateTargetSelection();
        double[] target = getActiveTargetCell();
        targetXIn = target[0];
        targetYIn = target[1];
        shotDistanceIn = aiming.distanceTo(muzzleXIn, muzzleYIn, targetXIn, targetYIn);
        requiredExitVelocityInPerSec = calculateRequiredExitVelocity(shotDistanceIn, hoodAngleDeg);
        physicsFlywheelRpm = calculatePhysicsFlywheelRpm(requiredExitVelocityInPerSec);
    }

    /**
     * 比較兩個 HIVE 的「目前 active cell」距離，決定砲台要瞄哪一個籃框。
     *
     * <p>RED_CELL_A/B 與 BLUE_CELL_A/B 是 FieldConstants 中的絕對場地座標，不需要
     * 依起始 pose 平移。起始 pose 只影響 robot/muzzle 的當前位置，因此會影響兩個
     * 距離的比較結果。使用 hysteresis 是為了避免機器在中線附近因 Pinpoint 雜訊
     * 讓 target 每一輪反覆改變。</p>
     */
    private void updateTargetSelection() {
        // 兩邊都使用各自的 active A/B cell；若某一邊已經 TIP，該邊的 cell 會由
        // TurretAiming 自己切換，不需要在這裡複製 tip 計數。
        double[] blueCell = aiming.getActiveBlueCell();
        double[] redCell = aiming.getActiveRedCell();
        blueHiveDistanceIn = aiming.distanceTo(muzzleXIn, muzzleYIn, blueCell[0], blueCell[1]);
        redHiveDistanceIn = aiming.distanceTo(muzzleXIn, muzzleYIn, redCell[0], redCell[1]);

        if (!AUTO_SELECT_NEAREST_HIVE) {
            targetIsBlueHive = true;
            targetSelectionInitialized = true;
            return;
        }

        // 第一輪直接選真正較近的籃框，不套遲滯；遲滯只用在已經選定之後的跨中線切換。
        if (!targetSelectionInitialized) {
            targetIsBlueHive = blueHiveDistanceIn <= redHiveDistanceIn;
            targetSelectionInitialized = true;
            return;
        }

        if (targetIsBlueHive) {
            // 已經瞄藍方時，紅方必須明顯近一點才切換。
            if (redHiveDistanceIn + TARGET_SWITCH_HYSTERESIS_IN < blueHiveDistanceIn) {
                targetIsBlueHive = false;
            }
        } else {
            // 已經瞄紅方時，藍方必須明顯近一點才切換。
            if (blueHiveDistanceIn + TARGET_SWITCH_HYSTERESIS_IN < redHiveDistanceIn) {
                targetIsBlueHive = true;
            }
        }
    }

    /** 回傳目前選定 HIVE 的 active cell；A/B 由 TurretAiming 的 TIP 計數管理。 */
    private double[] getActiveTargetCell() {
        return targetIsBlueHive ? aiming.getActiveBlueCell() : aiming.getActiveRedCell();
    }

    private void updateDriveMode() {
        // Back 是邊緣觸發：按一下才切換一次，長按不會每一輪反覆切換。
        if (wasPressed(gamepad1.back, lastDriveModeButton)) {
            fieldCentric = !fieldCentric;
        }
    }

    /**
     * 讀取兩支手把的底盤輸入。Driver 1 是主要輸入，Driver 2 只以 10% 速度疊加，
     * 保持和 Test_MainTeleOp 相同的雙人操作習慣。fieldCentric=true 時，左搖桿方向
     * 以場地為基準；false 時，左搖桿方向以機器人車頭為基準。
     */
    private void updateDrive() {
        double strafe = deadzone(gamepad1.left_stick_x)
                + SUB_DRIVER_SCALE * deadzone(gamepad2.left_stick_x);
        double forward = deadzone(-gamepad1.left_stick_y)
                + SUB_DRIVER_SCALE * deadzone(-gamepad2.left_stick_y);
        double turn = deadzone(gamepad1.right_stick_x)
                + SUB_DRIVER_SCALE * deadzone(gamepad2.right_stick_x);

        strafe = Range.clip(strafe, -1.0, 1.0);
        forward = Range.clip(forward, -1.0, 1.0);
        turn = Range.clip(turn, -1.0, 1.0);

        if (fieldCentric) {
            double headingRad = Math.toRadians(IMU_HEADING_SIGN * imu.getHeading());
            drive.driveFieldCentric(strafe, forward, turn, headingRad);
        } else {
            drive.driveRobotCentric(strafe, forward, turn);
        }
    }

    private double deadzone(double value) {
        // 小於 deadzone 的搖桿雜訊直接視為 0，避免機器靜止時慢慢爬行。
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }

    // ===================== 額外機構 =====================

    /** 依 Driver 1 bumper 控制 intake；沒有按鍵時明確下 0，避免上一輪輸出殘留。 */
    private void updateIntake() {
        double power = 0.0;
        if (gamepad1.left_bumper) power = 1.0;
        else if (gamepad1.right_bumper) power = -1.0;
        intakeL.setPower(power);
        intakeR.setPower(power);
    }

    /**
     * 鏟花用端點切換加微調。G1 A 在舉高／放下間切換；G2 Y/A 以固定 Servo position
     * 步進微調。左右 Servo 的實體反向已在 initMechanismHardware() 設定。
     */
    private void updateShovel() {
        if (wasPressed(gamepad1.a, lastShovelToggle)) {
            shovelPos = isNear(shovelPos, SHOVEL_UP_POS) ? SHOVEL_DOWN_POS : SHOVEL_UP_POS;
        }
        if (wasPressed(gamepad2.y, lastShovelUp)) shovelPos -= SERVO_STEP;
        if (wasPressed(gamepad2.a, lastShovelDown)) shovelPos += SERVO_STEP;

        shovelPos = Range.clip(shovelPos, SHOVEL_UP_POS, SHOVEL_DOWN_POS);
        shovelL.setPosition(shovelPos);
        shovelR.setPosition(shovelPos);
    }

    /**
     * 更新自動瞄準與手動校正：
     * <ul>
     *     <li>G2 B 切換 auto aim。</li>
     *     <li>G2 X 記錄目前籃框已 TIP，讓該籃框的 A/B active cell 互換。</li>
     *     <li>G2 左右 D-pad 同時調整手動角度與自動瞄準 trim。</li>
     * </ul>
     * 自動模式使用砲口位置、Pinpoint heading 與目前選中的 FieldConstants target；
     * 最後才套用機械限位，再換算成單顆 Servo position。
     */
    private void updateTurret() {
        if (wasPressed(gamepad2.b, lastAutoAimButton)) autoAimEnabled = !autoAimEnabled;
        if (wasPressed(gamepad2.x, lastTipButton)) {
            if (targetIsBlueHive) aiming.onBlueHiveTip();
            else aiming.onRedHiveTip();
        }

        if (wasPressed(gamepad2.dpad_right, lastTurretRight)) {
            manualTurretAngleDeg += TURRET_MANUAL_STEP_DEG;
            turretTrimDeg += TURRET_MANUAL_STEP_DEG;
        }
        if (wasPressed(gamepad2.dpad_left, lastTurretLeft)) {
            manualTurretAngleDeg -= TURRET_MANUAL_STEP_DEG;
            turretTrimDeg -= TURRET_MANUAL_STEP_DEG;
        }

        manualTurretAngleDeg = Range.clip(
                manualTurretAngleDeg,
                TURRET_MIN_ANGLE_DEG,
                TURRET_MAX_ANGLE_DEG
        );

        double robotHeadingDeg = robotPose.getHeading(AngleUnit.DEGREES);
        if (autoAimEnabled) {
            turretTargetAngleDeg = aiming.calcTurretAngle(
                    muzzleXIn,
                    muzzleYIn,
                    robotHeadingDeg,
                    targetXIn,
                    targetYIn
            ) + turretTrimDeg;
        } else {
            turretTargetAngleDeg = manualTurretAngleDeg;
        }

        turretTargetAngleDeg = Range.clip(
                turretTargetAngleDeg,
                TURRET_MIN_ANGLE_DEG,
                TURRET_MAX_ANGLE_DEG
        );
        turretServo.setPosition(turretAngleToServoPosition(turretTargetAngleDeg));
    }

    /** 以邏輯出射角控制 hood Servo；角度會先限制在機構安全範圍。 */
    private void updateHood() {
        if (wasPressed(gamepad2.dpad_up, lastHoodUp)) hoodAngleDeg += HOOD_STEP_DEG;
        if (wasPressed(gamepad2.dpad_down, lastHoodDown)) hoodAngleDeg -= HOOD_STEP_DEG;
        hoodAngleDeg = Range.clip(hoodAngleDeg, HOOD_MIN_ANGLE_DEG, HOOD_MAX_ANGLE_DEG);
        hoodServo.setPosition(hoodAngleToServoPosition(hoodAngleDeg));
    }

    /**
     * 開啟飛輪時，每輪以砲口到 target 的距離更新目標 RPM；關閉時送出 0 ticks/s。
     * 使用 setVelocity 而不是 setPower，讓馬達控制器以 encoder 速度閉迴路追蹤 RPM。
     */
    private void updateFlywheel() {
        if (wasPressed(gamepad1.x, lastFlywheelOn)) flywheelOn = true;
        if (wasPressed(gamepad1.y, lastFlywheelOff)) flywheelOn = false;

        targetFlywheelRpm = calculateTargetFlywheelRpm(shotDistanceIn);
        // 速度控制仍以 RPM 為主；這個 normalized power 可作為日後 feed-forward 的替換點。
        targetFlywheelPower = Range.clip(targetFlywheelRpm / FLYWHEEL_MAX_RPM, 0.0, 1.0);
        if (flywheelOn) {
            flywheel.setVelocity(rpmToTicksPerSecond(targetFlywheelRpm));
        } else {
            flywheel.setVelocity(0.0);
        }
    }

    // ===================== 角度、RPM 與物理模型 =====================

    private double turretAngleToServoPosition(double angleDeg) {
        // desired angle -> 先加機械零點 offset，再套用 Servo 正反向，最後把 position
        // 限制在安全軟體端點，避免撞到 Servo 或砲台機械限位。
        double correctedAngle = TURRET_SERVO_OFFSET_DEG + TURRET_SERVO_DIRECTION * angleDeg;
        double position = TURRET_CENTER_POS + correctedAngle / TURRET_SERVO_RANGE_DEG;
        return Range.clip(position, TURRET_SERVO_MIN_POS, TURRET_SERVO_MAX_POS);
    }

    private double hoodAngleToServoPosition(double angleDeg) {
        // 先把邏輯角度線性映射到實機量出的 Servo 端點，再加入 position offset。
        double normalized = (angleDeg - HOOD_MIN_ANGLE_DEG)
                / (HOOD_MAX_ANGLE_DEG - HOOD_MIN_ANGLE_DEG);
        double position = HOOD_SERVO_MIN_POS
                + normalized * (HOOD_SERVO_MAX_POS - HOOD_SERVO_MIN_POS)
                + HOOD_SERVO_OFFSET_POS;
        return Range.clip(position, 0.0, 1.0);
    }

    /**
     * 砲口到目標的水平距離對應的預設 RPM。
     * 需要實機校正時，直接替換下方這一行即可：RPM = A*d² + B*d + C。
     */
    private double calculateTargetFlywheelRpm(double distanceIn) {
        // 這一行就是日後最常替換的校正公式；d 必須是砲口到 target 的水平距離。
        double d = Math.max(0.0, distanceIn);
        double targetRpm = RPM_DISTANCE_A * d * d + RPM_DISTANCE_B * d + RPM_DISTANCE_C;
        return Range.clip(targetRpm, FLYWHEEL_MIN_RPM, FLYWHEEL_MAX_RPM);
    }

    /**
     * 由拋物線 y = x tan(theta) - g x²/(2v²cos²(theta)) 反解所需出射速度。
     * 這個值先用於 telemetry；若實機資料吻合，可將它接到 RPM 換算取代校正多項式。
     */
    private double calculateRequiredExitVelocity(double distanceIn, double hoodAngleDeg) {
        // 將水平拋體方程反解成 v。當 d*tan(theta)-heightDelta <= 0 時，代表此角度
        // 在幾何上無法越過目標高度，因此回傳 0，避免 sqrt 負數造成 NaN。
        double d = Math.max(0.0, distanceIn);
        double theta = Math.toRadians(hoodAngleDeg);
        double cos = Math.cos(theta);
        double tan = Math.tan(theta);
        double heightDelta = TARGET_HEIGHT_IN - EXIT_HEIGHT_IN;
        double denominator = 2.0 * cos * cos * (d * tan - heightDelta);
        if (d < 1e-6 || denominator <= 1e-6) return 0.0;
        return Math.sqrt(GRAVITY_IN_PER_SEC2 * d * d / denominator);
    }

    /**
     * 將拋體模型得到的球速換成理想飛輪 RPM。實機會有滑差、球材質與壓輪變形，
     * 所以目前只做比較用 telemetry；實際控制仍使用上面的實測多項式 RPM。
     * wheelRPM = exitVelocity * slip / (2π * wheelRadius) * 60。
     */
    private double calculatePhysicsFlywheelRpm(double exitVelocityInPerSec) {
        if (exitVelocityInPerSec <= 0.0 || FLYWHEEL_RADIUS_IN <= 0.0) return 0.0;
        double wheelSurfaceSpeed = exitVelocityInPerSec * FLYWHEEL_SLIP_FACTOR;
        double rpm = wheelSurfaceSpeed / (2.0 * Math.PI * FLYWHEEL_RADIUS_IN) * 60.0;
        return Range.clip(rpm, FLYWHEEL_MIN_RPM, FLYWHEEL_MAX_RPM);
    }

    private double rpmToTicksPerSecond(double rpm) {
        // DcMotorEx.setVelocity 使用 encoder ticks/s；RPM 必須乘每轉 ticks 再除 60。
        return rpm * FLYWHEEL_TICKS_PER_REV / 60.0;
    }

    private double ticksPerSecondToRpm(double ticksPerSecond) {
        // telemetry 反向換算，方便把實際 encoder 速度和目標 RPM 比較。
        return ticksPerSecond * 60.0 / FLYWHEEL_TICKS_PER_REV;
    }

    // ===================== 按鍵與 telemetry =====================

    private boolean wasPressed(boolean current, boolean previous) {
        // 只有按鍵由 false -> true 的那一輪回傳 true，避免長按重複觸發 toggle/TIP。
        return current && !previous;
    }

    private boolean isNear(double value, double target) {
        // 只用於判斷鏟花是否已在端點附近，不把它當作 encoder 級的位置回授。
        return Math.abs(value - target) < SERVO_STEP / 2.0;
    }

    private void resetButtonStates() {
        // start() 時先記住當下按鍵，避免 waitForStart 前已按住的按鍵被誤判成新按下。
        lastDriveModeButton = gamepad1.back;
        lastAutoAimButton = gamepad2.b;
        lastTipButton = gamepad2.x;
        lastShovelToggle = gamepad1.a;
        lastShovelUp = gamepad2.y;
        lastShovelDown = gamepad2.a;
        lastTurretRight = gamepad2.dpad_right;
        lastTurretLeft = gamepad2.dpad_left;
        lastHoodUp = gamepad2.dpad_up;
        lastHoodDown = gamepad2.dpad_down;
        lastFlywheelOn = gamepad1.x;
        lastFlywheelOff = gamepad1.y;
    }

    private void updateButtonStates() {
        // 每輪處理完控制邏輯後，把本輪按鍵保存成下一輪的 previous state。
        resetButtonStates();
    }

    private void updateTelemetry() {
        double currentFlywheelRpm = ticksPerSecondToRpm(Math.abs(flywheel.getVelocity()));
        double[] target = getActiveTargetCell();

        telemetry.addData("Drive", fieldCentric ? "ABSOLUTE / FIELD" : "RELATIVE / ROBOT");
        telemetry.addData("Auto aim", autoAimEnabled);
        telemetry.addData("Pinpoint", "x %.1f, y %.1f, h %.1f deg",
                robotPose.getX(DistanceUnit.INCH),
                robotPose.getY(DistanceUnit.INCH),
                robotPose.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Start pose config", "x %.1f, y %.1f, h %.1f deg",
                START_X_IN, START_Y_IN, START_HEADING_DEG);
        telemetry.addData("Offsets", "pod X %.2f / pod Y %.2f / muzzle F %.2f / L %.2f in",
                PINPOINT_X_POD_OFFSET_IN, PINPOINT_Y_POD_OFFSET_IN,
                MUZZLE_FORWARD_OFFSET_IN, MUZZLE_LEFT_OFFSET_IN);
        telemetry.addData("Muzzle", "x %.1f, y %.1f", muzzleXIn, muzzleYIn);
        telemetry.addData("Target hive", targetIsBlueHive ? "BLUE" : "RED");
        telemetry.addData("Hive distance", "blue %.1f in / red %.1f in",
                blueHiveDistanceIn, redHiveDistanceIn);
        telemetry.addData("Target cell", "x %.1f, y %.1f", target[0], target[1]);
        telemetry.addData("Shot distance", "%.1f in", shotDistanceIn);

        telemetry.addData("Turret", "target %.1f deg, servo %.3f",
                turretTargetAngleDeg, turretServo.getPosition());
        telemetry.addData("Turret trim", "%.1f deg", turretTrimDeg);
        telemetry.addData("Hood", "%.1f deg, servo %.3f",
                hoodAngleDeg, hoodServo.getPosition());

        telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF");
        telemetry.addData("Flywheel RPM", "%.0f / %.0f", currentFlywheelRpm, targetFlywheelRpm);
        telemetry.addData("Estimated power", "%.2f", targetFlywheelPower);
        telemetry.addData("Projectile exit velocity", "%.1f in/s", requiredExitVelocityInPerSec);
        telemetry.addData("Physics RPM estimate", "%.0f", physicsFlywheelRpm);

        telemetry.addLine("G1: back=切換絕對/相對, X=飛輪開, Y=飛輪關, A=鏟花, LB/RB=吸吐");
        telemetry.addLine("G2: B=自動瞄準, X=目前籃框 TIP, D-pad L/R=砲台, U/D=出射角");
        telemetry.update();
    }
}
