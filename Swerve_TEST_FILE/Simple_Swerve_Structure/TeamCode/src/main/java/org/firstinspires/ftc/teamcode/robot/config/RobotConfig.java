package org.firstinspires.ftc.teamcode.robot.config;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PodConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.io.Writer;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;

/**
 * 每台車要填哪些參數，以及現在是哪一台；數值填在 robot/<車名>_Constants.java
 * 分區：1. 選車　2. 只給這台車的程式　3. 參數欄位　4. 每座砲台一段
 * * 新增一台：在 robot/ 複製一份 <車名>_Constants.java、類別一起改名、改數字就好，清單建置時自動產生
 */
public class RobotConfig {

    // =====================================================================
    // 1. 選車
    // =====================================================================

    // * Control Hub 上是 /sdcard/FIRST/robot.txt，重新安裝程式不會不見
    private static final File kFile = new File(AppUtil.FIRST_FOLDER, "robot.txt");
    public static final RobotConfig[] kRobots = RobotList.create();
    // ! 常數在 app 開著的期間只讀一次：換選之後要重開 Robot Controller app
    public static final RobotConfig current = find(readSelection());

    /**
     * 車的名稱 = 類別名稱去掉 _Constants
     * ! 改了類別名稱，每台車都要重跑一次 Swerve_選車
     */
    public final String name = getClass().getSimpleName().replace("_Constants", "");

    private static RobotConfig find(String name) {
        for (RobotConfig robot : kRobots) if (robot.name.equals(name)) return robot;
        return kRobots[0];
    }

    /** 存起來的車名；沒選過是 null */
    public static String readSelection() {
        try (BufferedReader reader = new BufferedReader(new FileReader(kFile))) {
            return reader.readLine();
        } catch (IOException e) {
            return null;
        }
    }

    public static void saveSelection(String name) throws IOException {
        File folder = kFile.getParentFile();
        if (!folder.isDirectory() && !folder.mkdirs()) throw new IOException("建不了資料夾 " + folder);
        try (Writer writer = new FileWriter(kFile)) {
            writer.write(name);
        }
    }

    /**
     * 動到硬體之前呼叫：不知道是哪一台就不准跑
     * ! 用錯別台的參數，砲台可能扯線、輪子會亂轉
     */
    public static void requireSelected() {
        String problem = problem(readSelection(), current.name, kRobots.length);
        if (problem != null) throw new IllegalStateException(problem);
    }

    /** null = 可以跑 */
    public static String problem(String selected, String loaded, int robots) {
        if (selected == null) return robots > 1 ? "還沒選這台車是哪一台：先跑 Swerve_選車" : null;
        return selected.equals(loaded) ? null : "選的是 " + selected + "，程式載入的是 " + loaded + "：重開 Robot Controller app；重開還是這樣，就再跑一次 Swerve_選車";
    }

    // =====================================================================
    // 2. 只給這台車的程式
    // =====================================================================

    /**
     * 只有這台車能跑的手動程式，在 <車名>_Constants.java 裡加
     * ! 加進來的類別要同時寫 @TeleOp 和 @Disabled：少了 @Disabled，每台車都會看到它
     */
    public final List<Class<? extends OpMode>> opModes = new ArrayList<>();

    /** SDK 開機時自動呼叫：Driver Hub 的選單只多出這台車的程式，別台的不會出現 */
    @OpModeRegistrar
    public static void registerOpModes(OpModeManager manager) {
        if (problem(readSelection(), current.name, kRobots.length) != null) return;   // 還沒選車：只看得到共用的程式
        for (Class<? extends OpMode> type : current.opModes) {
            TeleOp label = type.getAnnotation(TeleOp.class);
            manager.register(new OpModeMeta.Builder().setFlavor(OpModeMeta.Flavor.TELEOP)
                    .setName(label.name()).setGroup(label.group()).build(), type);
        }
    }

    // =====================================================================
    // 3. 參數欄位（用大寫型別，漏填會是 null，模擬器檢查抓得到）
    // =====================================================================

    public final Module module = new Module();
    public final Drive drive = new Drive();
    public final Gyro gyro = new Gyro();
    public final Auto auto = new Auto();
    public final Oi oi = new Oi();
    public final Pedro pedro = new Pedro();
    public final Intake intake = new Intake();
    public final Flywheel flywheel = new Flywheel();
    public final Aim aim = new Aim();
    public final Turret turret = new Turret();
    public final Limelight limelight = new Limelight();
    public final Autoshot autoshot = new Autoshot();

    // 底盤：輪子與轉向伺服
    public static final class Module {
        public Double kWheelDiameterMeters;
        public Double kDriveGearRatio;
        public Double kServoMaxRadPerSec;
    }

    // 底盤：尺寸、速度、四顆 pod
    public static final class Drive {
        public Double kMotorFreeSpeedRpm;
        public Double kTrackWidthMeters;
        public Double kWheelBaseMeters;
        public Double kRobotLengthMeters;
        public Double kRobotWidthMeters;
        public Double kDriveKsPower;
        public Double kDriveKvPowerPerMps;
        public Boolean kTeleOpVoltageCompensation;
        public Boolean kAutoVoltageCompensation;
        public PodConfig kFrontLeftPod;
        public PodConfig kFrontRightPod;
        public PodConfig kBackLeftPod;
        public PodConfig kBackRightPod;
    }

    // 里程計與 IMU
    public static final class Gyro {
        public String kPinpointName;
        public Boolean kUseControlHubImu;
        public String kControlHubImuName;
        public RevHubOrientationOnRobot.LogoFacingDirection kControlHubLogoFacing;
        public RevHubOrientationOnRobot.UsbFacingDirection kControlHubUsbFacing;
        public GoBildaPinpointDriver.GoBildaOdometryPods kPinpointPodType;
        public Double kPinpointXPodOffsetMm;
        public Double kPinpointYPodOffsetMm;
        public GoBildaPinpointDriver.EncoderDirection kPinpointXPodDirection;
        public GoBildaPinpointDriver.EncoderDirection kPinpointYPodDirection;
    }

    // 自寫自動
    public static final class Auto {
        public Double kMaxAccelerationMetersPerSecondSquared;
        public Double kMaxDecelMetersPerSecondSquared;
        public Double kPTranslation;
        public Double kPThetaController;
        public Double kMaxLateralAccelMps2;
    }

    // 手動手感
    public static final class Oi {
        public Double kDeadband;
        public Double kTeleMaxAccelMps2;
        public Double kTeleMaxDecelMps2;
        public Double kTeleMaxPushPower;
        public Double kDriveSpeedStartPercent;
        public Double kTurnSpeedStartPercent;
        public Double kSpeedStepPercent;
        public Double kSpeedMinPercent;
        public Double kSpeedMaxPercent;
        public Boolean kHeadingHoldEnabledDefault;
        public Double kHeadingHoldP;
        public Double kHeadingHoldMaxAngularSpeedRadiansPerSecond;
        public Double kHeadingHoldToleranceDeg;
    }

    // Pedro
    public static final class Pedro {
        public Double kMaxSpeedInPerSec;
        public Double kNaturalDecelInPerSec2;
        public Double kBrakeDelaySec;
        public Double kBrakeDecelInPerSec2;
        public Double kTurnBrakeDelaySec;
        public Double kTurnBrakeDecelRadPerSec2;
        public Double kTranslationP;
        public Double kHeadingP;
        public Double kHeadingDriveRatio;
        public Boolean kBrakeAtEnd;
        public Double kTranslationalDeviationToleranceIn;
        public Double kHeadingDeviationToleranceDeg;
        public Boolean kCosineScale;
    }

    // 進球
    public static final class Intake {
        public Boolean kInstalled;
        public String kRollerName;
        public String kFeederName;
        public DcMotorSimple.Direction kRollerDirection;
        public DcMotorSimple.Direction kFeederDirection;
        public Double kIdleRollerPower;
        public Double kIntakeRollerPower;
        public Double kShootFeederPower;
        public String kRakeName;
        public Double kRakeUpPosition;
        public Double kRakeDownPosition;
    }

    // 飛輪
    public static final class Flywheel {
        public Boolean kInstalled;
        public Double kTicksPerRev;
        public Double kP;
        public Double kI;
        public Double kD;
        public Double kF;
        public Double kReadyToleranceRpm;
        public double[] kAngleDeg;
        public Double kRpmOffset;
        public Double kShotDropRpm;
        public Double kShotRecoverRpm;
    }

    // 瞄準
    public static final class Aim {
        public Double kBallFlightSec;
        public Double kBallFlightInches;
        // * 整台車只有一份，有兩座砲台才用得到：單砲台車的檔案不用寫
        public Boolean kPairTwoPoints = true;
        public Double kPairGapInches = 5.4;
    }

    // 砲台
    public static final class Turret {
        public TurretConstants.Type kType;
        public Double kReadyToleranceDeg;
        public Double kGearRatio;
        public Double kServoRangeDeg;
        public Double kServoSpeedDegPerSec;
        public Double kMinPosition;
        public Double kMaxPosition;
        public Double kServoLeadSec;
        public Double kAnalogMinVolts;
        public Double kAnalogMaxVolts;
        public Double kEncoderGearRatio;
        public Double kMinAngleDeg;
        public Double kMaxAngleDeg;
        public Double kP;
        public Double kD;
        public Double kF;
        public Double kV;
        public Double kMaxPower;
        public Double kDeadbandDeg;
    }

    // 相機
    public static final class Limelight {
        public String kName;
        public Integer kBluePipeline;
        public Integer kRedPipeline;
    }

    // 自動的射球與吸球（單位 s）
    public static final class Autoshot {
        public Integer kBallsPerShot;
        public Double kReadyTimeoutSec;
        public Double kFeedTimeoutSec;
        public Double kCollectWaitSec;
        public Double kIntakeOffDelaySec;
        public Double kIntakeLeadSec;
    }

    // =====================================================================
    // 4. 每座砲台一段
    // =====================================================================

    public final List<ShooterUnit> shooters = new ArrayList<>();

    /** 加一座砲台（含它的飛輪）：幾段就是幾座。第一座叫 "A"，第二座叫 "B" */
    protected ShooterUnit addShooter(String name) {
        ShooterUnit unit = new ShooterUnit(name);
        shooters.add(unit);
        return unit;
    }

    /** null = 每座都填好了；不然是哪一台車、哪一座、少了什麼 */
    public String shooterProblem() {
        String car = "車 " + name + " 的";
        if (shooters.size() > 2) return car + "砲台有 " + shooters.size() + " 座：最多兩座";
        for (int i = 0; i < shooters.size(); i++) {
            ShooterUnit unit = shooters.get(i);
            String expected = i == 0 ? "A" : "B";   // 網頁、記錄檔、「寫進程式」都用 A、B 認
            if (!expected.equals(unit.name)) return car + "第 " + (i + 1) + " 座砲台要叫 " + expected + "，現在是 " + unit.name;
            List<String> missing = unit.missing();
            if (!missing.isEmpty()) return car + "砲台 " + unit.name + " 少了 " + missing;
        }
        return null;
    }

    /** 一座砲台自己的參數；兩座共用的（齒輪比、PID、容許誤差）在 Turret、Flywheel */
    public static final class ShooterUnit {
        public final String name;
        public String turretServoName;
        public Double turretDirection;
        public Double turretOffsetXInches;
        public Double turretOffsetYInches;
        public Double turretCenterPosition;
        public String turretEncoderName;
        public Double turretEncoderDirection;
        public Double turretEncoderOffsetDeg;
        public Double turretAngleTrimDeg;
        public String flywheelMotorName;
        public DcMotorSimple.Direction flywheelDirection;
        public double[] distanceInches;
        public double[] rpm;
        public double[] angleRpm;

        public ShooterUnit(String name) {
            this.name = name;
        }

        /** 還沒填的欄位 */
        private List<String> missing() {
            List<String> missing = new ArrayList<>();
            try {
                for (Field field : ShooterUnit.class.getFields()) if (field.get(this) == null) missing.add(field.getName());
            } catch (IllegalAccessException e) {
                throw new IllegalStateException(e);
            }
            return missing;
        }
    }
}
