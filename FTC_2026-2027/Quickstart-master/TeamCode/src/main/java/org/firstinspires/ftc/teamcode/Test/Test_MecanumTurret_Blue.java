package org.firstinspires.ftc.teamcode.Test;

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
import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.TurretAiming;

@TeleOp(name = "TEST Mecanum Turret BLUE", group = "Test")
public class Test_MecanumTurret_Blue extends OpMode {
    // 硬體設定名稱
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
    private static final String TURRET_SERVO_NAME = "turret";
    private static final String HOOD_SERVO_NAME = "hood_servo";
    private static final String FLYWHEEL_NAME = "flywheel";
    // 底盤
    private static final double SUB_DRIVER_SCALE = 0.10;
    private static final double STICK_DEADZONE = 0.05;
    private static final boolean FIELD_CENTRIC_ON_START = true;
    // RevIMU 回傳角度；送給 MecanumDrive 前轉成弧度。
    // TODO: 實機向前/向左轉動確認正負號；若 field-centric 方向相反才改這個值。
    private static final double IMU_HEADING_SIGN = 1.0;
    // Pinpoint 與場地
    // Pod offset 是參考中心到 pod 中心線的實際距離，單位為英寸；正負依安裝方向量測。
    // TODO: 用 Pinpoint tuner 或捲尺量測，不能長期使用 0.0 假設值。
    private static final double PINPOINT_X_POD_OFFSET_IN = 0.0;
    private static final double PINPOINT_Y_POD_OFFSET_IN = 0.0;

    // 起始 pose 是 Pinpoint 參考點在場地座標的位置；START_HEADING_DEG 的 0° 朝 +Y。
    // TODO: 依比賽起始格量測 Pinpoint 參考點相對場地中心的位置；這裡不能直接填機器外框中心。
    // TODO: 若起始朝向不是 +Y，也必須同步修改 START_HEADING_DEG；不要為了配合起點改 FieldConstants。
    // TODO: 用已知的 0°、90° 實機方向確認 Pinpoint heading 與這個 +Y/逆時針定義一致。
    private static final double START_X_IN = 0.0;
    private static final double START_Y_IN = 0.0;
    private static final double START_HEADING_DEG = 0.0;

    // 砲口相對 Pinpoint 參考點的機器人座標：前方與左方為正，單位為英寸。
    // TODO: 量測 Pinpoint 參考點到實際出射點的距離；不正確會同時影響角度與 RPM。
    private static final double MUZZLE_FORWARD_OFFSET_IN = 0.0;
    private static final double MUZZLE_LEFT_OFFSET_IN = 0.0;

    // 共通 Servo 設定
    private static final double SERVO_STEP = 0.01;
    // 每顆 Servo 的校正 offset。Position offset 以 0..1 的 command range 表示；
    // 0.01 約等於整個 Servo command range 的 1%。先用測試 OpMode 量出端點，再填入實測值。
    private static final double SHOVEL_LEFT_OFFSET_POS = 0.0;
    private static final double SHOVEL_RIGHT_OFFSET_POS = 0.0;
    // 鏟花
    private static final double SHOVEL_SERVO_RANGE_DEG = 355.0;
    private static final double SHOVEL_UP_DEG = 130.0;
    private static final double SHOVEL_DOWN_DEG = 250.0;
    private static final double SHOVEL_UP_POS = SHOVEL_UP_DEG / SHOVEL_SERVO_RANGE_DEG;
    private static final double SHOVEL_DOWN_POS = SHOVEL_DOWN_DEG / SHOVEL_SERVO_RANGE_DEG;
    // 砲台單 Servo
    // SERVO_RANGE_DEG 是整個 Servo command 0..1 對應的總角度，不是中心到端點的角度。
    private static final double TURRET_SERVO_RANGE_DEG = 355.0;
    private static final double TURRET_CENTER_POS = 0.50;
    private static final double TURRET_SERVO_MIN_POS = 0.03;
    private static final double TURRET_SERVO_MAX_POS = 0.97;
    private static final double TURRET_MIN_ANGLE_DEG = -165.0;
    private static final double TURRET_MAX_ANGLE_DEG = 165.0;
    private static final double TURRET_HOME_ANGLE_DEG = 0.0;
    private static final double TURRET_MANUAL_STEP_DEG = 2.0;

    // 砲台 offset 是機械零點校正；方向反轉才修改 TURRET_SERVO_DIRECTION。
    // TODO: 實機確認 Servo 正方向與砲台角度零點後校正這兩個值。
    private static final double TURRET_SERVO_DIRECTION = 1.0;
    private static final double TURRET_SERVO_OFFSET_DEG = 0.0;
    // 出射角 Servo
    // 這些是機構的邏輯角度與 Servo 位置端點，需依實機連桿重新量測。
    // TODO: 以實機安全行程與出射角量測結果取代目前的預設值。
    private static final double HOOD_MIN_ANGLE_DEG = 20.0;
    private static final double HOOD_MAX_ANGLE_DEG = 55.0;
    private static final double HOOD_HOME_ANGLE_DEG = 35.0;
    private static final double HOOD_STEP_DEG = 1.0;
    private static final double HOOD_SERVO_MIN_POS = 0.20;
    private static final double HOOD_SERVO_MAX_POS = 0.80;
    private static final double HOOD_SERVO_OFFSET_POS = 0.0;
    // 飛輪 PID 與拋物線 RPM
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double FLYWHEEL_MIN_RPM = 0.0;
    private static final double FLYWHEEL_MAX_RPM = 6000.0;
    private static final double TARGET_CELL_SWITCH_HYSTERESIS_IN = 3.0;

    private static final double FLYWHEEL_PID_KP = 0.00025;
    private static final double FLYWHEEL_PID_KI = 0.00004;
    private static final double FLYWHEEL_PID_KD = 0.0000005;
    private static final double FLYWHEEL_PID_INTEGRAL_LIMIT = 10000.0;
    private static final double FLYWHEEL_PID_MAX_DT_SEC = 0.25;
    // TODO: 用實機記錄「穩態 RPM / power」後取代這個近似值；6000 RPM 不一定等於滿功率實際轉速。
    private static final double FLYWHEEL_FEEDFORWARD_RPM_AT_FULL_POWER = FLYWHEEL_MAX_RPM;

    // 可直接替換的拋物線校正係數：RPM = A*d^2 + B*d + C，d 單位為英寸。
    // d 是「砲口發射點到目前 target 的水平距離」，不是 Pinpoint 到 target 的距離。
    // 這是預設起始值，必須用實機不同距離的命中資料重新校正。
    // TODO: 用至少 3 個實際距離、穩態 RPM 與命中結果重新擬合，勿直接視為比賽數值。
    private static final double RPM_DISTANCE_A = 0.15;
    private static final double RPM_DISTANCE_B = 28.0;
    private static final double RPM_DISTANCE_C = 2800.0;

    // 用拋體模型估算出射速度，供 telemetry 與之後的物理模型校正使用。
    private static final double GRAVITY_IN_PER_SEC2 = 386.09;
    // TODO: 量測飛輪/球離開機器時的實際高度。
    private static final double EXIT_HEIGHT_IN = 15.0;
    // TODO: 確認實際命中 Cell 的高度；轉軸高度不一定等於球的有效目標高度。
    private static final double TARGET_HEIGHT_IN = FieldConstants.HIVE_PIVOT_H;
    // TODO: 量測飛輪有效半徑與球面滑移；這兩項只供物理估算 telemetry。
    private static final double FLYWHEEL_RADIUS_IN = 1.50;
    private static final double FLYWHEEL_SLIP_FACTOR = 1.10;

    // * hardware objects
    private MecanumDrive drive;
    private RevIMU imu;
    private GoBildaPinpointDriver pinpoint;
    private DcMotor intakeL, intakeR;
    private DcMotorEx flywheel;
    private Servo shovelL, shovelR;
    private Servo turretServo, hoodServo;

    // 邏輯物件與狀態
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
    // Blue 版本永遠只在 BLUE_CELL_A 與 BLUE_CELL_B 之間選擇。
    // true 表示目前選 BLUE_CELL_A，false 表示目前選 BLUE_CELL_B。
    private boolean targetBlueCellA = true;
    private boolean targetSelectionInitialized;
    private double blueCellADistanceIn;
    private double blueCellBDistanceIn;
    private double turretTargetAngleDeg;
    private double shotDistanceIn;
    private double targetFlywheelRpm;
    private double targetFlywheelPower;
    private double currentFlywheelRpm;
    private double flywheelPidIntegral;
    private double flywheelPidLastMeasurementRpm;
    private double flywheelPidLastTimeSec;
    private boolean flywheelPidInitialized;
    private double requiredExitVelocityInPerSec;
    private double physicsFlywheelRpm;
    // OpMode 生命週期
    @Override
    public void init() {
        initDriveHardware();
        initMechanismHardware();
        initPinpointHardware();

        fieldCentric = FIELD_CENTRIC_ON_START;
        autoAimEnabled = true;
        flywheelOn = false;
        targetBlueCellA = true;
        targetSelectionInitialized = false;
        shovelPos = SHOVEL_UP_POS;
        manualTurretAngleDeg = TURRET_HOME_ANGLE_DEG;
        hoodAngleDeg = HOOD_HOME_ANGLE_DEG;

        telemetry.addLine("TEST Mecanum Turret BLUE ready");
        telemetry.addLine("Start 後才會執行機構歸位");
        telemetry.update();
    }

    @Override
    public void start() {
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
        targetBlueCellA = true;
        targetSelectionInitialized = false;

        turretServo.setPosition(turretAngleToServoPosition(TURRET_HOME_ANGLE_DEG));
        hoodServo.setPosition(hoodAngleToServoPosition(HOOD_HOME_ANGLE_DEG));
        updateShovelPosition();
        resetFlywheelPid();
        flywheel.setPower(0.0);
        intakeL.setPower(0.0);
        intakeR.setPower(0.0);
    }

    @Override
    public void loop() {
        // 位置資料先更新，後面的瞄準與飛輪都使用同一輪資料。
        updatePinpoint();

        // 底盤：loop 直接計算搖桿輸入，function 只負責輸出。
        if (gamepad1.backWasPressed()) {
            toggleDriveMode();
        }

        double strafe = deadzone(gamepad1.left_stick_x)  + SUB_DRIVER_SCALE * deadzone(gamepad2.left_stick_x);
        double forward = -deadzone(gamepad1.left_stick_y) + SUB_DRIVER_SCALE * -deadzone(gamepad2.left_stick_y);
        double turn = deadzone(gamepad1.right_stick_x) + SUB_DRIVER_SCALE * deadzone(gamepad2.right_stick_x);
        updateDrive(strafe, forward, turn);

        // * Intake
        if (gamepad1.left_bumper) {
            runIntakeIn();
        } else if (gamepad1.right_bumper) {
            runIntakeOut();
        } else {
            stopIntake();
        }

        // * 鏟花：A 切換端點，Y/A 每次按下移動一個固定步進。
        if (gamepad1.aWasPressed()) {
            toggleShovel();
        }
        if (gamepad2.yWasPressed()) {
            raiseShovelOneStep();
        }
        if (gamepad2.aWasPressed()) {
            lowerShovelOneStep();
        }

        // * 砲台：按鍵只改變控制狀態，最後由 updateTurret() 統一輸出。
        if (gamepad2.bWasPressed()) {
            toggleAutoAim();
        }
        if (gamepad2.xWasPressed()) {
            reselectNearestBlueCell();
        }
        if (gamepad2.dpadRightWasPressed()) {
            moveTurretRight();
        }
        if (gamepad2.dpadLeftWasPressed()) {
            moveTurretLeft();
        }
        updateTurret();

        // * 出射角：每次 D-pad 按下調整一個角度步進。
        if (gamepad2.dpadUpWasPressed()) {
            raiseHoodOneStep();
        }
        if (gamepad2.dpadDownWasPressed()) {
            lowerHoodOneStep();
        }
        updateHoodPosition();

        // * 飛輪：X/Y 改變開關狀態，PID 輸出集中在 updateFlywheel()。
        if (gamepad1.xWasPressed()) {
            turnFlywheelOn();
        } else if (gamepad1.yWasPressed()) {
            turnFlywheelOff();
        }
        updateFlywheel();
        updateTelemetry();
    }

    @Override
    public void stop() {
        if (drive != null) drive.stop();
        if (intakeL != null) intakeL.setPower(0.0);
        if (intakeR != null) intakeR.setPower(0.0);
        if (flywheel != null) flywheel.setPower(0.0);
    }

    // 硬體初始化
    private void initDriveHardware() {
        MotorEx frontLeft = new MotorEx(hardwareMap, FRONT_LEFT_NAME);
        MotorEx frontRight = new MotorEx(hardwareMap, FRONT_RIGHT_NAME);
        MotorEx backLeft = new MotorEx(hardwareMap, BACK_LEFT_NAME);
        MotorEx backRight = new MotorEx(hardwareMap, BACK_RIGHT_NAME);

        frontLeft.setInverted(false);
        backLeft.setInverted(false);
        frontRight.setInverted(true);
        backRight.setInverted(true);

        // * 底盤：使用 MecanumDrive
        frontLeft.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        drive = new MecanumDrive(false, frontLeft, frontRight, backLeft, backRight);

        imu = new RevIMU(hardwareMap, IMU_NAME);
        imu.init();
    }

    private void initMechanismHardware() {
        intakeL = hardwareMap.get(DcMotor.class, INTAKE_LEFT_NAME);
        intakeR = hardwareMap.get(DcMotor.class, INTAKE_RIGHT_NAME);
        intakeL.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeR.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shovelL = hardwareMap.get(Servo.class, SHOVEL_LEFT_NAME);
        shovelR = hardwareMap.get(Servo.class, SHOVEL_RIGHT_NAME);
        shovelR.setDirection(Servo.Direction.REVERSE);

        // 本 OpMode 使用 turret；若 Control Hub 配置名稱是 turret_servo，請修改
        // TURRET_SERVO_NAME，否則 init 會因 HardwareMap 找不到裝置而中止。
        turretServo = hardwareMap.get(Servo.class, TURRET_SERVO_NAME);
        hoodServo = hardwareMap.get(Servo.class, HOOD_SERVO_NAME);

        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    private void initPinpointHardware() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        pinpoint.setOffsets(PINPOINT_X_POD_OFFSET_IN, PINPOINT_Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.setEncoderDirections(
                // TODO: X pod 正常時機器向前移動，讀值增加；Y pod 正常時機器向左移動，讀值增加。
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
    }
    // Pinpoint 與底盤
    private void updatePinpoint() {
        pinpoint.update();
        robotPose = pinpoint.getPosition();

        double robotX = robotPose.getX(DistanceUnit.INCH);
        double robotY = robotPose.getY(DistanceUnit.INCH);
        double robotHeadingDeg = robotPose.getHeading(AngleUnit.DEGREES);

        // 先把砲口 offset 轉成場地座標，再計算目標距離；TurretAiming 的 0° 是 +Y。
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

    private void updateTargetSelection() {
        // Blue 版不比較 Red，也不使用 TurretAiming 內部的 TIP 計數。
        // 第一次選最近的 cell；之後要多出 hysteresis 才切換，避免機器在分界附近抖動。
        // TODO: 若比賽規則要求瞄準「目前可用/指定」Cell，而非最近 Cell，這裡應改成
        //       由 TIP/CV/操作員狀態決定，不能只靠距離。
        double[] blueCellA = FieldConstants.BLUE_CELL_A;
        double[] blueCellB = FieldConstants.BLUE_CELL_B;
        blueCellADistanceIn = aiming.distanceTo(
                muzzleXIn, muzzleYIn, blueCellA[0], blueCellA[1]);
        blueCellBDistanceIn = aiming.distanceTo(
                muzzleXIn, muzzleYIn, blueCellB[0], blueCellB[1]);
        boolean nearestIsA = blueCellADistanceIn <= blueCellBDistanceIn;
        if (!targetSelectionInitialized) {
            targetBlueCellA = nearestIsA;
            targetSelectionInitialized = true;
        } else if (targetBlueCellA
                && blueCellBDistanceIn + TARGET_CELL_SWITCH_HYSTERESIS_IN < blueCellADistanceIn) {
            targetBlueCellA = false;
        } else if (!targetBlueCellA
                && blueCellADistanceIn + TARGET_CELL_SWITCH_HYSTERESIS_IN < blueCellBDistanceIn) {
            targetBlueCellA = true;
        }
    }

    private double[] getActiveTargetCell() {
        return targetBlueCellA
                ? FieldConstants.BLUE_CELL_A
                : FieldConstants.BLUE_CELL_B;
    }

    private void toggleDriveMode() {
        fieldCentric = !fieldCentric;
    }

    private void updateDrive(double strafe, double forward, double turn) {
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
    // 額外機構
    private void runIntakeIn() {
        updateIntakePower(1.0);
    }

    private void runIntakeOut() {
        updateIntakePower(-1.0);
    }

    private void stopIntake() {
        updateIntakePower(0.0);
    }

    private void updateIntakePower(double power) {
        intakeL.setPower(power);
        intakeR.setPower(power);
    }

    private void toggleShovel() {
        shovelPos = isNear(shovelPos, SHOVEL_UP_POS) ? SHOVEL_DOWN_POS : SHOVEL_UP_POS;
        updateShovelPosition();
    }

    private void raiseShovelOneStep() {
        shovelPos -= SERVO_STEP;
        updateShovelPosition();
    }

    private void lowerShovelOneStep() {
        shovelPos += SERVO_STEP;
        updateShovelPosition();
    }

    private void updateShovelPosition() {
        shovelPos = Range.clip(shovelPos, SHOVEL_UP_POS, SHOVEL_DOWN_POS);
        // 左右 Servo 各自套用 offset；shovelR 的方向反轉仍由 hardware init 負責。
        shovelL.setPosition(Range.clip(shovelPos + SHOVEL_LEFT_OFFSET_POS, 0.0, 1.0));
        shovelR.setPosition(Range.clip(shovelPos + SHOVEL_RIGHT_OFFSET_POS, 0.0, 1.0));
    }

    private void toggleAutoAim() {
        if (autoAimEnabled) {
            // 關閉自動瞄準時從目前角度接手，避免按 B 瞬間跳回 0°。
            manualTurretAngleDeg = turretTargetAngleDeg;
            autoAimEnabled = false;
        } else {
            autoAimEnabled = true;
        }
    }

    private void reselectNearestBlueCell() {
        // 讓按鍵強制重新選擇最近的 cell；正常 loop 仍使用 3" hysteresis。
        targetSelectionInitialized = false;
        updateTargetSelection();
    }

    private void moveTurretRight() {
        moveTurretBy(TURRET_MANUAL_STEP_DEG);
    }

    private void moveTurretLeft() {
        moveTurretBy(-TURRET_MANUAL_STEP_DEG);
    }

    private void moveTurretBy(double deltaDeg) {
        if (autoAimEnabled) {
            turretTrimDeg = Range.clip(
                    turretTrimDeg + deltaDeg,
                    TURRET_MIN_ANGLE_DEG,
                    TURRET_MAX_ANGLE_DEG
            );
        } else {
            manualTurretAngleDeg = Range.clip(
                    manualTurretAngleDeg + deltaDeg,
                    TURRET_MIN_ANGLE_DEG,
                    TURRET_MAX_ANGLE_DEG
            );
        }
    }

    private void updateTurret() {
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

    private void raiseHoodOneStep() {
        hoodAngleDeg += HOOD_STEP_DEG;
    }

    private void lowerHoodOneStep() {
        hoodAngleDeg -= HOOD_STEP_DEG;
    }

    private void updateHoodPosition() {
        hoodAngleDeg = Range.clip(hoodAngleDeg, HOOD_MIN_ANGLE_DEG, HOOD_MAX_ANGLE_DEG);
        hoodServo.setPosition(hoodAngleToServoPosition(hoodAngleDeg));
    }

    private void turnFlywheelOn() {
        flywheelOn = true;
    }

    private void turnFlywheelOff() {
        flywheelOn = false;
    }

    private void updateFlywheel() {
        targetFlywheelRpm = calculateTargetFlywheelRpm(shotDistanceIn);
        currentFlywheelRpm = ticksPerSecondToRpm(Math.abs(flywheel.getVelocity()));

        if (!flywheelOn || targetFlywheelRpm <= FLYWHEEL_MIN_RPM) {
            resetFlywheelPid();
            targetFlywheelPower = 0.0;
            flywheel.setPower(0.0);
            return;
        }

        double nowSec = getRuntime();
        double dtSec = nowSec - flywheelPidLastTimeSec;
        if (!flywheelPidInitialized || dtSec <= 0.0 || dtSec > FLYWHEEL_PID_MAX_DT_SEC) {
            dtSec = 0.02;
            flywheelPidInitialized = true;
            flywheelPidLastMeasurementRpm = currentFlywheelRpm;
        }

        double errorRpm = targetFlywheelRpm - currentFlywheelRpm;
        // 對量測值微分而不是對 error 微分，避免距離/目標 RPM 改變造成 derivative kick。
        double derivativeRpmPerSec =
                -(currentFlywheelRpm - flywheelPidLastMeasurementRpm) / dtSec;
        double candidateIntegral = Range.clip(
                flywheelPidIntegral + errorRpm * dtSec,
                -FLYWHEEL_PID_INTEGRAL_LIMIT,
                FLYWHEEL_PID_INTEGRAL_LIMIT
        );
        double feedForward = targetFlywheelRpm / FLYWHEEL_FEEDFORWARD_RPM_AT_FULL_POWER;
        double candidatePower = feedForward
                + FLYWHEEL_PID_KP * errorRpm
                + FLYWHEEL_PID_KI * candidateIntegral
                + FLYWHEEL_PID_KD * derivativeRpmPerSec;

        // 飽和且 error 仍把輸出推向飽和端時暫停積分，避免 wind-up。
        boolean drivingIntoUpperLimit = candidatePower > 1.0 && errorRpm > 0.0;
        boolean drivingIntoLowerLimit = candidatePower < 0.0 && errorRpm < 0.0;
        if (!drivingIntoUpperLimit && !drivingIntoLowerLimit) {
            flywheelPidIntegral = candidateIntegral;
        }

        targetFlywheelPower = Range.clip(
                feedForward
                        + FLYWHEEL_PID_KP * errorRpm
                        + FLYWHEEL_PID_KI * flywheelPidIntegral
                        + FLYWHEEL_PID_KD * derivativeRpmPerSec,
                0.0,
                1.0
        );

        flywheel.setPower(targetFlywheelPower);
        flywheelPidLastMeasurementRpm = currentFlywheelRpm;
        flywheelPidLastTimeSec = nowSec;
    }

    private void resetFlywheelPid() {
        flywheelPidIntegral = 0.0;
        flywheelPidLastMeasurementRpm = 0.0;
        flywheelPidLastTimeSec = getRuntime();
        flywheelPidInitialized = false;
    }
    // 角度、RPM 與物理模型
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

    private double calculateTargetFlywheelRpm(double distanceIn) {
        // 實機命中資料校正時，替換這個多項式；d 是砲口到 target 的水平距離。
        double d = Math.max(0.0, distanceIn);
        double targetRpm = RPM_DISTANCE_A * d * d + RPM_DISTANCE_B * d + RPM_DISTANCE_C;
        return Range.clip(targetRpm, FLYWHEEL_MIN_RPM, FLYWHEEL_MAX_RPM);
    }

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

    private double calculatePhysicsFlywheelRpm(double exitVelocityInPerSec) {
        if (exitVelocityInPerSec <= 0.0 || FLYWHEEL_RADIUS_IN <= 0.0) return 0.0;
        double wheelSurfaceSpeed = exitVelocityInPerSec * FLYWHEEL_SLIP_FACTOR;
        double rpm = wheelSurfaceSpeed / (2.0 * Math.PI * FLYWHEEL_RADIUS_IN) * 60.0;
        return Range.clip(rpm, FLYWHEEL_MIN_RPM, FLYWHEEL_MAX_RPM);
    }

    private double ticksPerSecondToRpm(double ticksPerSecond) {
        // encoder ticks/s 轉成 RPM，作為 PID 的速度回授。
        return ticksPerSecond * 60.0 / FLYWHEEL_TICKS_PER_REV;
    }
    // 按鍵與 telemetry
    private boolean isNear(double value, double target) {
        // 只用於判斷鏟花是否已在端點附近，不把它當作 encoder 級的位置回授。
        return Math.abs(value - target) < SERVO_STEP / 2.0;
    }

    private void updateTelemetry() {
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
        telemetry.addData("Target hive", "BLUE");
        telemetry.addData("Blue cell distance", "A %.1f in / B %.1f in",
                blueCellADistanceIn, blueCellBDistanceIn);
        telemetry.addData("Target cell", "BLUE_%s, x %.1f, y %.1f",
                targetBlueCellA ? "A" : "B", target[0], target[1]);
        telemetry.addData("Shot distance", "%.1f in", shotDistanceIn);

        telemetry.addData("Turret", "target %.1f deg, servo %.3f",
                turretTargetAngleDeg, turretServo.getPosition());
        telemetry.addData("Turret trim", "%.1f deg", turretTrimDeg);
        telemetry.addData("Hood", "%.1f deg, servo %.3f",
                hoodAngleDeg, hoodServo.getPosition());
        telemetry.addData("Servo offsets", "shovelL %.3f / shovelR %.3f / turret %.1f deg / hood %.3f",
                SHOVEL_LEFT_OFFSET_POS, SHOVEL_RIGHT_OFFSET_POS,
                TURRET_SERVO_OFFSET_DEG, HOOD_SERVO_OFFSET_POS);

        telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF");
        telemetry.addData("Flywheel RPM", "%.0f / %.0f", currentFlywheelRpm, targetFlywheelRpm);
        telemetry.addData("Flywheel PID power", "%.3f", targetFlywheelPower);
        telemetry.addData("Projectile exit velocity", "%.1f in/s", requiredExitVelocityInPerSec);
        telemetry.addData("Physics RPM estimate", "%.0f", physicsFlywheelRpm);

        telemetry.addLine("G1: back=切換絕對/相對, X=飛輪開, Y=飛輪關, A=鏟花, LB/RB=吸吐");
        telemetry.addLine("G2: B=自動瞄準, X=重新選最近 Blue cell, D-pad L/R=砲台, U/D=出射角");
        telemetry.update();
    }
}
