package org.firstinspires.ftc.teamcode.Test;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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

/**
 * 量測四顆機構 Servo 有效行程、底盤方向與 Pinpoint 定位的測試程式。
 *
 * <p>這裡顯示的是 Servo command position 換算出的 command angle，不是 Servo 內部的
 * 實體角度回授。請慢慢靠近機械端點；按 X/Y 可以把目前值記成待填入程式的最小/最大值。</p>
 */
@TeleOp(name = "TEST Servo + Drive Tuner", group = "Test")
public class Test_ServoRangeTuner extends OpMode {
    private static final String FRONT_LEFT_NAME = "frontLeft";
    private static final String FRONT_RIGHT_NAME = "frontRight";
    private static final String BACK_LEFT_NAME = "backLeft";
    private static final String BACK_RIGHT_NAME = "backRight";
    private static final String IMU_NAME = "imu";
    private static final String PINPOINT_NAME = "pinpoint";

    private static final String SHOVEL_LEFT_NAME = "shovelL";
    private static final String SHOVEL_RIGHT_NAME = "shovelR";
    private static final String TURRET_NAME = "turret";
    private static final String HOOD_NAME = "hood_servo";

    // 目前專案以 355° 作為 Servo 0..1 command range 的換算基準。
    private static final double SERVO_RANGE_DEG = 355.0;
    private static final double FINE_STEP = 0.01;
    private static final double COARSE_STEP = 0.05;
    private static final double START_POSITION = 0.50;
    private static final double STICK_DEADZONE = 0.05;
    private static final double SUB_DRIVER_SCALE = 0.10;
    private static final boolean FIELD_CENTRIC_ON_START = true;
    private static final double IMU_HEADING_SIGN = 1.0;

    // Pinpoint offset 與起始 pose 必須依機器實際安裝位置填寫；這裡先沿用 Blue 測試的基準。
    private static final double PINPOINT_X_POD_OFFSET_IN = 0.0;
    private static final double PINPOINT_Y_POD_OFFSET_IN = 0.0;
    private static final double START_X_IN = 0.0;
    private static final double START_Y_IN = 0.0;
    private static final double START_HEADING_DEG = 0.0;
    private static final double MUZZLE_FORWARD_OFFSET_IN = 0.0;
    private static final double MUZZLE_LEFT_OFFSET_IN = 0.0;

    private enum Mechanism {
        SHOVEL("SHOVEL L/R"),
        TURRET("TURRET"),
        HOOD("HOOD");

        private final String displayName;

        Mechanism(String displayName) {
            this.displayName = displayName;
        }
    }

    private Servo shovelL;
    private Servo shovelR;
    private Servo turret;
    private Servo hood;

    private MecanumDrive drive;
    private RevIMU imu;
    private GoBildaPinpointDriver pinpoint;

    // 這些是 command position；實際可動端點由實機量測後記錄。
    private double shovelPosition;
    private double turretPosition;
    private double hoodPosition;

    private Mechanism selected = Mechanism.SHOVEL;
    private double shovelMin = Double.NaN;
    private double shovelMax = Double.NaN;
    private double turretMin = Double.NaN;
    private double turretMax = Double.NaN;
    private double hoodMin = Double.NaN;
    private double hoodMax = Double.NaN;

    private boolean fieldCentric = FIELD_CENTRIC_ON_START;
    private Pose2D robotPose;
    private double muzzleXIn;
    private double muzzleYIn;
    private double blueCellADistanceIn;
    private double blueCellBDistanceIn;

    @Override
    public void init() {
        initDriveHardware();
        initPinpointHardware();
        shovelL = hardwareMap.get(Servo.class, SHOVEL_LEFT_NAME);
        shovelR = hardwareMap.get(Servo.class, SHOVEL_RIGHT_NAME);
        shovelR.setDirection(Servo.Direction.REVERSE);
        turret = hardwareMap.get(Servo.class, TURRET_NAME);
        hood = hardwareMap.get(Servo.class, HOOD_NAME);

        // init 不主動移動機構；先把 SDK 目前保存的 command position 顯示出來。
        shovelPosition = Range.clip(shovelL.getPosition(), 0.0, 1.0);
        turretPosition = Range.clip(turret.getPosition(), 0.0, 1.0);
        hoodPosition = Range.clip(hood.getPosition(), 0.0, 1.0);
        updatePinpoint();
        telemetry.addLine("=== SERVO RANGE TUNER / INIT ===");
        telemetry.addLine("init 不寫入 Servo；以下是目前 command position");
        addCurrentServoTelemetry();
        addDriveTelemetry();
        telemetry.addLine("Start 後會先把三個機構放到 0.50，再開始量測");
        telemetry.update();
    }

    @Override
    public void start() {
        fieldCentric = FIELD_CENTRIC_ON_START;
        pinpoint.resetPosAndIMU();
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH,
                START_X_IN,
                START_Y_IN,
                AngleUnit.DEGREES,
                START_HEADING_DEG
        ));
        imu.reset();
        selected = Mechanism.SHOVEL;
        shovelMin = Double.NaN;
        shovelMax = Double.NaN;
        turretMin = Double.NaN;
        turretMax = Double.NaN;
        hoodMin = Double.NaN;
        hoodMax = Double.NaN;

        shovelPosition = START_POSITION;
        turretPosition = START_POSITION;
        hoodPosition = START_POSITION;
        updateAllServoPositions();
        updateTelemetry();
    }

    @Override
    public void loop() {
        updatePinpoint();

        if (gamepad1.backWasPressed()) {
            fieldCentric = !fieldCentric;
        }

        double strafe = deadzone(gamepad1.left_stick_x)
                + SUB_DRIVER_SCALE * deadzone(gamepad2.left_stick_x);
        double forward = -deadzone(gamepad1.left_stick_y)
                + SUB_DRIVER_SCALE * -deadzone(gamepad2.left_stick_y);
        double turn = deadzone(gamepad1.right_stick_x)
                + SUB_DRIVER_SCALE * deadzone(gamepad2.right_stick_x);
        updateDrive(strafe, forward, turn);

        // D-pad 左/右只切換目前量測的機構；上下則在目前機構上微調。
        if (gamepad1.dpadLeftWasPressed()) {
            selectPrevious();
        }
        if (gamepad1.dpadRightWasPressed()) {
            selectNext();
        }

        if (gamepad1.dpadUpWasPressed()) {
            adjustSelected(FINE_STEP);
        } else if (gamepad1.dpadDownWasPressed()) {
            adjustSelected(-FINE_STEP);
        }

        // 肩鍵提供較快的粗調，放開後仍保留最後位置。
        if (gamepad1.leftBumperWasPressed()) {
            adjustSelected(-COARSE_STEP);
        }
        if (gamepad1.rightBumperWasPressed()) {
            adjustSelected(COARSE_STEP);
        }

        // X/Y 將目前位置記錄成該機構的有效最小/最大候選值。
        if (gamepad1.xWasPressed()) {
            recordMinimum();
        }
        if (gamepad1.yWasPressed()) {
            recordMaximum();
        }

        updateTelemetry();
    }

    @Override
    public void stop() {
        if (drive != null) {
            drive.stop();
        }
        // Servo 停止時保持最後位置，不額外移動機構。
    }

    private void initDriveHardware() {
        MotorEx frontLeft = new MotorEx(hardwareMap, FRONT_LEFT_NAME);
        MotorEx frontRight = new MotorEx(hardwareMap, FRONT_RIGHT_NAME);
        MotorEx backLeft = new MotorEx(hardwareMap, BACK_LEFT_NAME);
        MotorEx backRight = new MotorEx(hardwareMap, BACK_RIGHT_NAME);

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

    private void initPinpointHardware() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        pinpoint.setOffsets(PINPOINT_X_POD_OFFSET_IN, PINPOINT_Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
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
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }

    private void updatePinpoint() {
        pinpoint.update();
        robotPose = pinpoint.getPosition();

        double robotX = robotPose.getX(DistanceUnit.INCH);
        double robotY = robotPose.getY(DistanceUnit.INCH);
        double robotHeadingDeg = robotPose.getHeading(AngleUnit.DEGREES);
        double headingMathRad = Math.toRadians(robotHeadingDeg + 90.0);
        double forwardX = Math.cos(headingMathRad);
        double forwardY = Math.sin(headingMathRad);
        double leftX = Math.cos(headingMathRad + Math.PI / 2.0);
        double leftY = Math.sin(headingMathRad + Math.PI / 2.0);

        muzzleXIn = robotX + MUZZLE_FORWARD_OFFSET_IN * forwardX + MUZZLE_LEFT_OFFSET_IN * leftX;
        muzzleYIn = robotY + MUZZLE_FORWARD_OFFSET_IN * forwardY + MUZZLE_LEFT_OFFSET_IN * leftY;
        blueCellADistanceIn = distanceTo(muzzleXIn, muzzleYIn, FieldConstants.BLUE_CELL_A);
        blueCellBDistanceIn = distanceTo(muzzleXIn, muzzleYIn, FieldConstants.BLUE_CELL_B);
    }

    private double distanceTo(double x, double y, double[] target) {
        return Math.hypot(target[0] - x, target[1] - y);
    }

    private void selectPrevious() {
        if (selected == Mechanism.SHOVEL) {
            selected = Mechanism.HOOD;
        } else if (selected == Mechanism.TURRET) {
            selected = Mechanism.SHOVEL;
        } else {
            selected = Mechanism.TURRET;
        }
    }

    private void selectNext() {
        if (selected == Mechanism.SHOVEL) {
            selected = Mechanism.TURRET;
        } else if (selected == Mechanism.TURRET) {
            selected = Mechanism.HOOD;
        } else {
            selected = Mechanism.SHOVEL;
        }
    }

    private void adjustSelected(double delta) {
        switch (selected) {
            case SHOVEL:
                shovelPosition = Range.clip(shovelPosition + delta, 0.0, 1.0);
                break;
            case TURRET:
                turretPosition = Range.clip(turretPosition + delta, 0.0, 1.0);
                break;
            case HOOD:
                hoodPosition = Range.clip(hoodPosition + delta, 0.0, 1.0);
                break;
            default:
                return;
        }
        updateSelectedServoPosition();
    }

    private void updateSelectedServoPosition() {
        switch (selected) {
            case SHOVEL:
                shovelL.setPosition(shovelPosition);
                shovelR.setPosition(shovelPosition);
                break;
            case TURRET:
                turret.setPosition(turretPosition);
                break;
            case HOOD:
                hood.setPosition(hoodPosition);
                break;
            default:
                break;
        }
    }

    private void updateAllServoPositions() {
        shovelL.setPosition(shovelPosition);
        shovelR.setPosition(shovelPosition);
        turret.setPosition(turretPosition);
        hood.setPosition(hoodPosition);
    }

    private double getSelectedPosition() {
        switch (selected) {
            case SHOVEL:
                return shovelPosition;
            case TURRET:
                return turretPosition;
            case HOOD:
                return hoodPosition;
            default:
                return 0.0;
        }
    }

    private void recordMinimum() {
        double position = getSelectedPosition();
        switch (selected) {
            case SHOVEL:
                shovelMin = position;
                break;
            case TURRET:
                turretMin = position;
                break;
            case HOOD:
                hoodMin = position;
                break;
            default:
                break;
        }
    }

    private void recordMaximum() {
        double position = getSelectedPosition();
        switch (selected) {
            case SHOVEL:
                shovelMax = position;
                break;
            case TURRET:
                turretMax = position;
                break;
            case HOOD:
                hoodMax = position;
                break;
            default:
                break;
        }
    }

    private double positionToAngle(double position) {
        return position * SERVO_RANGE_DEG;
    }

    private String formatRange(double min, double max) {
        String minText = Double.isNaN(min) ? "--" : String.format("%.3f (%.1f°)", min, positionToAngle(min));
        String maxText = Double.isNaN(max) ? "--" : String.format("%.3f (%.1f°)", max, positionToAngle(max));
        return "min " + minText + " / max " + maxText;
    }

    private void addCurrentServoTelemetry() {
        telemetry.addData("SHOVEL L", "pos %.3f / %.1f°", shovelL.getPosition(), positionToAngle(shovelL.getPosition()));
        telemetry.addData("SHOVEL R", "pos %.3f / %.1f°", shovelR.getPosition(), positionToAngle(shovelR.getPosition()));
        telemetry.addData("TURRET", "pos %.3f / %.1f°", turret.getPosition(), positionToAngle(turret.getPosition()));
        telemetry.addData("HOOD", "pos %.3f / %.1f°", hood.getPosition(), positionToAngle(hood.getPosition()));
    }

    private void addDriveTelemetry() {
        if (robotPose == null) {
            telemetry.addLine("Pinpoint: 尚未取得位置");
            return;
        }

        telemetry.addData("Drive mode", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
        telemetry.addData("Pinpoint", "x %.1f in, y %.1f in, heading %.1f°",
                robotPose.getX(DistanceUnit.INCH),
                robotPose.getY(DistanceUnit.INCH),
                robotPose.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Muzzle", "x %.1f in, y %.1f in", muzzleXIn, muzzleYIn);
        telemetry.addData("Pinpoint config", "pod X %.2f / pod Y %.2f in, start %.1f / %.1f / %.1f°",
                PINPOINT_X_POD_OFFSET_IN, PINPOINT_Y_POD_OFFSET_IN,
                START_X_IN, START_Y_IN, START_HEADING_DEG);
        telemetry.addData("Blue Cell A", "x %.1f, y %.1f, distance %.1f in",
                FieldConstants.BLUE_CELL_A[0], FieldConstants.BLUE_CELL_A[1], blueCellADistanceIn);
        telemetry.addData("Blue Cell B", "x %.1f, y %.1f, distance %.1f in",
                FieldConstants.BLUE_CELL_B[0], FieldConstants.BLUE_CELL_B[1], blueCellBDistanceIn);
        telemetry.addData("Nearest Blue Cell", blueCellADistanceIn <= blueCellBDistanceIn ? "A" : "B");
    }

    private void updateTelemetry() {
        telemetry.addLine("=== SERVO RANGE TUNER ===");
        telemetry.addData("Selected", "%s", selected.displayName);
        telemetry.addLine("D-pad L/R=選擇，D-pad U/D=0.01 微調，LB/RB=0.05 粗調");
        telemetry.addLine("X=記錄目前最小，Y=記錄目前最大；請靠近端點時慢慢操作");

        telemetry.addData("SHOVEL L/R", "pos %.3f / %.3f, angle %.1f° / %.1f°",
                shovelL.getPosition(), shovelR.getPosition(),
                positionToAngle(shovelL.getPosition()), positionToAngle(shovelR.getPosition()));
        telemetry.addData("SHOVEL measured", formatRange(shovelMin, shovelMax));
        telemetry.addData("TURRET", "pos %.3f, angle %.1f°", turret.getPosition(), positionToAngle(turret.getPosition()));
        telemetry.addData("TURRET measured", formatRange(turretMin, turretMax));
        telemetry.addData("HOOD", "pos %.3f, angle %.1f°", hood.getPosition(), positionToAngle(hood.getPosition()));
        telemetry.addData("HOOD measured", formatRange(hoodMin, hoodMax));
        addDriveTelemetry();
        telemetry.addLine("G1: back=切換底盤模式；左搖桿=平移，右搖桿 X=旋轉；G2 可用 10% 輔助底盤");
        telemetry.update();
    }
}
