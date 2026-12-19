# FTC #19153 — SingleSwerve 專案總覽

本專案包含 FTC #19153 隊伍的 **SingleSwerve 機器人端 Java 程式碼**（`SingleSwerve/`）與 **全機離線調適與賽前診斷工具箱**（`tools/`）。

---

## 目錄結構

```text
SingleSwerveMain/
├── SingleSwerve/                    # Android Studio / Gradle FTC 專案
│   └── TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
│       ├── arch/                    # OpObject / OpBehavior / StateMachine 核心框架
│       ├── config/                  # Config、PoseConfig、PathConfig 等設定
│       ├── opmode/                  # 比賽用 OpMode（ManualControl、AutoBase、BlueScoreAuto）
│       ├── pedro/                   # Pedro Pathing 與 Pinpoint / Foresight 整合
│       ├── state/                   # 自動狀態機元件（To、IntakeMode、TurretHeading）
│       ├── subsystem/               # Drivetrain、Flywheel、Intake、Limelight、Turret、AimTarget
│       ├── Swerve/                  # SwerveModule、SwerveSubsystem、Constants、精簡版 SolversLib
│       └── tests/                   # Test 1 ~ 8 調參 OpMode 與 TUNING_GUIDE.md
└── tools/                           # FTC #19153 機械工程風格調適工具箱
    ├── index.html                   # 總覽首頁（4 大分類）
    ├── FTC工具箱.bat                 # 一鍵啟動工具箱
    ├── _shared/                     # 共用樣式（ftc-theme.css）與導覽列/特效（ftc-shell.js）
    ├── swerve-setup-tuner/          # 01-03 底盤前置校正
    ├── swerve-pidf-manual/          # 04 Swerve 手動 PIDF（支援自動抓取 / 貼上程式碼更新）
    ├── turret-tuner/                # 05 砲台 Turret 調適
    ├── pidf-autotuner/              # 06A 飛輪 PIDF 調參
    ├── shooter-lookup-tuner/        # 06B 射球查表 & 掉速
    ├── intake-tuner/                # 07 Intake 測試
    ├── foresight-tuner/             # 08 Foresight 即時調參
    ├── teleop-tuner/                # 09 TeleOp 手感與 OIConstants 調校
    ├── limelight-tuner/             # 10 Limelight 視覺瞄準與座標校正
    ├── auto-planner/                # 自動路徑規劃器（Pedro / To）
    ├── auto-telemetry/              # 自動軌跡回放與耗時分析（Panels 即時錄製 / CSV & JSON 匯入）
    ├── prematch-check/              # 賽前整機一鍵點檢
    ├── power-monitor/               # 電池壓降與馬達電流監控
    ├── opmode-manager/              # 比賽選單管理（一鍵為測試 OpMode 切換 @Disabled）
    ├── driver-station/              # Web Driver Station
    ├── code-sync/                   # 本機程式碼自動更新服務（:8765）
    └── hub-manager/                 # Control Hub ADB / APK 管理腳本
```

---

## 工具箱 4 大分類

| 分類 | 包含工具 |
| :--- | :--- |
| **底盤與操控** | `01-03` 底盤前置校正、`04` Swerve 手動 PIDF、`08` Foresight 即時調參、`09` TeleOp 手感調校 |
| **上層與視覺** | `05` 砲台 Turret、`06A` 飛輪 PIDF、`06B` 射球查表 & 掉速、`07` Intake 測試、`10` Limelight 視覺瞄準 |
| **自動與診斷** | 自動路徑規劃器、自動軌跡回放與耗時分析、賽前整機一鍵點檢、電池壓降與電流監控 |
| **駕駛與開發** | Web Driver Station、比賽選單管理（`@Disabled`）、程式碼自動更新、Control Hub 腳本（一鍵執行）、Panels / Pedro AutoTune |

---

## 效能與架構重點（`SingleSwerve`）

- **高頻迴圈架構**：`OpObject` 統一管理 `BulkCachingMode.MANUAL` 與單圈 `clearBulkCache()`；`SwerveModule` 內建硬體寫入快取、單圈感測器快取與零物件配置。
- **降頻遙測與外部輪詢**：Telemetry（`Debug.isLogCycle()`）固定 10 Hz、Limelight 輪詢 25 Hz、電池電壓讀取 250 ms 降頻快取。
- **遙測即時串接**：`AutoBase` 與 `ManualControl` 已於 10 Hz 降頻週期推送 `poseX`、`poseY`、`headingDeg`、`state` 與 `batteryVolts` 至 Panels，可直接對接 `auto-telemetry` 與 `power-monitor`。
- **精簡相依**：`Swerve/SolversLib/` 已移除 76 個未使用類別（保留 74 個核心類別），加快 Gradle 編譯速度。
- **集中設定**：TeleOp 手感與加減速參數集中管理於 `Swerve/Constants.java` 的 `OIConstants`。

---

## 比賽前建議流程

1. 執行 `tools/FTC工具箱.bat` 開啟工具箱，並點擊右上角 **「🔗 綁定程式碼」** 啟動本機服務（`:8765`）。
2. 確認調參完成後，開啟 **「比賽選單管理（`opmode-manager`）」** 點擊 **「🏆 比賽模式」**，一鍵隱藏 `tests/` 下所有測試 OpMode。
3. 使用 Android Studio 或 Gradle（`.\gradlew.bat :TeamCode:compileDebugJavaWithJavac`）編譯並部署至 Control Hub。
4. 上場前開啟 **「賽前整機一鍵點檢（`prematch-check`）」** 完成硬體與實體檢核。

詳細調參步驟請參閱 [TUNING_GUIDE.md](SingleSwerve/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tests/TUNING_GUIDE.md)。
