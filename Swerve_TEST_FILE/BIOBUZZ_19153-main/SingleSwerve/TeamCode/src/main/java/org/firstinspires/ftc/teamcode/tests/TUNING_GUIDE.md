# 整機調適流程指南（Full Robot Tuning Guide）

本文件列出整台 SingleSwerve 機器人從零到上場比賽的**完整調適順序**。所有調適 OpMode 均集中於 `teamcode/tests/`，各設定檔內的參數也已依照本文件的先後順序由上往下排列。

---

## 調適總覽與參數順序總表

| 階段 | 調適項目 | 使用工具 / OpMode | 填入檔案 | 對應參數（依序填入） |
| :--- | :--- | :--- | :--- | :--- |
| **階段 0** | 硬體命名與規格核對 | Robot Configuration | `Swerve/Constants.java`、`config/Config.java` | 硬體名稱、輪徑、齒輪比、輪距、子系統開關 |
| **階段 1** | Swerve 轉向方向與編碼器電壓 | `Test_1_ServoDirection_Voltage` | `Swerve/Constants.java` (`DriveConstants 2-2`) | `k...TurnServoReversed`、`k...AbsoluteEncoderReversed`、`k...AnalogMinVolts` / `MaxVolts` |
| **階段 2** | Swerve 零點 Offset 與驅動方向 | `Test_2_AutoSetOffset` | Control Hub 存檔 + `Swerve/Constants.java` (`DriveConstants 2-3`) | SharedPreferences、`k...FallbackOffsetDeg`、`k...DriveMotorReversed` |
| **階段 3** | Pinpoint 方向與 Offset | `Test_3_Pinpoint` → [Pedro AutoTune](http://192.168.43.1:10158)（執行 **`Pinpoint Tuner`**） | `Swerve/Constants.java` (`GyroConstants 3-2, 3-3`) | `kPinpointXPodDirection` / `YPodDirection` → `kPinpointXPodOffsetMm` / `YPodOffsetMm` |
| **階段 4** | Swerve 轉向 PIDF | `Test_4_TurnPID`（或 `Test_4b_TurnPID_LiveTuner`） | `Swerve/Constants.java` (`DriveConstants 2-4`) | `kFrontLeft/Right/BackLeft/RightTurnPidf` |
| **階段 5** | Pedro Pathing 路徑追蹤 | [Pedro AutoTune](http://192.168.43.1:10158)（依序執行 **`Tests`** → **`Foresight Tuner`** → **`Tests`**） | `pedro/Constants.java` | `kPodOffsetYSign` / `mecanumConfig`、`foresightConfig` / `mecanumForesightConfig` |
| **階段 6** | Turret 砲台（Servo / CR 雙模式） | `Test_5_Turret_Tuner` | `config/Config.java` (`turretConfig`) | 共用幾何 → Servo (`TURRET_CENTER`, 限位) 或 CR (`ANALOG_MIN/MAX_VOLTS`, `ENCODER_OFFSET_DEG`, `CR_KP/I/D/F`) |
| **階段 7** | Flywheel 飛輪 PIDF 與距離表 | `Test_6_Flywheel_PIDF`、`Test_6b_Shooter_Lookup` | `config/Config.java`、`subsystem/Flywheel.java` | `flywheelPIDF`、`DIST_TABLE` / `RPM_TABLE` |
| **階段 8** | Intake 馬達方向與模式 | `Test_7_Intake_Test` | `config/Config.java` | `intake1.direction`、`intake2.direction` |
| **階段 9** | 整機 TeleOp / Auto 驗證 | `TeleOp` (`ManualControl`)、`ExampleAuto` | `Swerve/Constants.java` (`2-5`)、`config/Config.java`、`config/PoseConfig.java` | 加速限制、`teleopHeadingPID`、場地座標 |

> **座標系慣例**：全專案一律以機器人中心為原點，**往前 = +X、往左 = +Y、從上往下看逆時針 (CCW) = 正角 (+)**。

---

## 階段 0：前置檢查（構型切換、硬體命名與基本規格）

調適前請先於 `config/Config.java` 最上方設定本次使用的**底盤與砲台 Enum**：
- `Config.drivetrainType`：`DrivetrainType.SWERVE` 或 `DrivetrainType.MECANUM`（Pedro Pathing `Drivetrain`、`Foresight` 與 `ManualControl` / `AutoBase` / `Tuning` 皆會自動同步切換）
- `Config.turretType`：`TurretType.SERVO` 或 `TurretType.CR`（`Turret` 與 `Test_5_Turret_Tuner` 自動同步切換）

> **Mecanum 快速路線**：若選用 `DrivetrainType.MECANUM`，請在 `pedro/Constants.java` 的 `mecanumConfig` 確認四顆馬達名稱與方向，即可**略過階段 1、2、4（Swerve 專用）**，直接進行**階段 3（Pinpoint）→ 階段 5（開啟 [Pedro AutoTune](http://192.168.43.1:10158) 執行 `Tests` → `Foresight Tuner`，結果貼入 `mecanumForesightConfig`）→ 階段 6~9**。

> **Pedro AutoTune 網頁入口**：連上 Control Hub Wi-Fi 後，瀏覽器開啟 **[`http://192.168.43.1:10158`](http://192.168.43.1:10158)**（由 `com.pedropathing:tuning:1.0.3` 隨 Robot Controller 開機自動啟動，不需先在 DS 手動啟 OpMode；可選項目註冊於 `pedro/Tuning.java`）。

並確認 Driver Station 的 Robot Configuration 與程式碼一致，測試底盤時先將車架高（輪子離地）。

### 1. Swerve 底盤硬體（`Swerve/Constants.java` → `DriveConstants 2-1`、`GyroConstants 3-1`）
| 位置 | 驅動馬達 (`DcMotor`) | 轉向伺服 (`CRServo`) | 類比絕對編碼器 (`AnalogInput`) |
| :--- | :--- | :--- | :--- |
| 左前 (FL) | `lf` | `lfTurn` | `lfTurnEncoder` |
| 右前 (FR) | `rf` | `rfTurn` | `rfTurnEncoder` |
| 左後 (BL) | `lb` | `lbTurn` | `lbTurnEncoder` |
| 右後 (BR) | `rb` | `rbTurn` | `rbTurnEncoder` |
| 定位器 | `pinpoint`（`GoBildaPinpointDriver`） | — | — |

同時核對機構實測規格：
- `ModuleConstants.kWheelDiameterMeters`（輪徑 m）
- `ModuleConstants.kDriveGearRatio`（輪子轉數 ÷ 馬達轉數）
- `DriveConstants.kTrackWidthMeters`（左右輪距 m）、`kWheelBaseMeters`（前後輪距 m）
- `GyroConstants.kPinpointPodType`（輪型）

### 2. 上層機構硬體（`config/Config.java`）
| 機構 | 類型 | 預設名稱 | 備註 |
| :--- | :--- | :--- | :--- |
| Turret 砲台 | `Servo`（Servo Mode）或 `CRServo`（CR Mode） | `turn` | CR Mode 需額外接 `AnalogInput`：`turnEncoder` |
| Flywheel 飛輪 | `DcMotorEx` | `shooter` | 需接編碼器線（`ENCODER_TICKS_PER_REV = 28.0`） |
| Intake 進球 | `DcMotorEx` × 2 | `intake 1`、`intake 2` | — |
| Limelight | `Limelight3A` | `limelight` | 未接時不影響開機（已改為 `tryGet`） |

> 單獨測試某個機構時，可在 `Config.java` 頂部將其他子系統開關（`isDrivetrainEnable`、`isTurretEnable`、`isFlywheelEnable`、`isIntakeEnable`、`isLimelightEnable`）暫時設為 `false`。

---

## 階段 1：Swerve 轉向方向與編碼器電壓範圍

- **OpMode**：`Test_1_ServoDirection_Voltage`（`_1_ServoDirectionVoltageTest.java`）
- **目的**：確認 4 顆轉向伺服方向、編碼器回授方向，並量測每顆編碼器的實際 `minVolts` / `maxVolts`。

### 操作步驟
1. 車子架高 → 選 `Test_1_ServoDirection_Voltage` → `INIT` → `START`。
2. `dpad ← / →` 選擇單顆 pod 或 `ALL`；按 `Y` 可重設電壓紀錄。
3. 按住 **`RB`** 正轉（`LB` 反轉），讓每顆輪子完整轉 **2 圈以上**：
   - 從上往下看應為**逆時針 (CCW)**；若是順時針，將對應的 `k...TurnServoReversed` 反轉。
   - 確認畫面上「回授」顯示 **`OK`**；若顯示錯誤，單獨把對應的 `k...AbsoluteEncoderReversed` 反轉。
4. 抄下畫面顯示的 4 組電壓範圍與方向，填入 `Swerve/Constants.java` → **`DriveConstants 2-2`**：
   - `kFrontLeft/Right/BackLeft/RightTurnServoReversed`
   - `kFrontLeft/Right/BackLeft/RightAbsoluteEncoderReversed`
   - `kFrontLeft/Right/BackLeft/RightAnalogMinVolts` / `AnalogMaxVolts`
5. 重新部署後再進入階段 2（Offset 計算依賴正確電壓範圍）。

---

## 階段 2：Swerve 零點 Offset 與驅動馬達方向

- **OpMode**：`Test_2_AutoSetOffset`（`_2_AutoSetOffset.java`）
- **目的**：將四輪朝正前方的零點存進 Control Hub，並確認 4 顆驅動馬達皆為往前滾。

### 操作步驟
1. 車子架高 → 選 `Test_2_AutoSetOffset` → 按 `INIT`（此步驟不必按 START）。
2. 用直尺或靠齊底盤邊緣，把 4 顆輪子全部擺正朝**正前方**。
3. 按 **`A`** 將 4 顆零點寫入 Control Hub SharedPreferences（斷電會保留）；按 `X` 可清除存檔。
   - 確認畫面上 4 顆「角度」都接近 **`0.0°`**。
   - 同步把畫面上的 `k...FallbackOffsetDeg` 抄入 `Swerve/Constants.java` → **`DriveConstants 2-3`** 當備用值。
4. 按 **`START`**，按住 **`B`** 讓 4 顆驅動馬達以低功率（`0.3`）一起正轉：
   - 用眼睛觀察每顆輪子是否**往前滾**。
   - 往後滾的那顆，把 `Swerve/Constants.java` → **`DriveConstants 2-3`** 中對應的 `k...DriveMotorReversed` 反過來。
5. 重新部署。

---

## 階段 3：Pinpoint 方向與 Pod Offset 校正

### 3-1 確認里程計輪方向
- **OpMode**：`Test_3_Pinpoint`（`_3_PinpointTest.java`）
- **操作步驟**：
  1. 機器人放地上靜止 → `INIT` → `START` → 按 **`B`** 歸零（歸零時勿碰機器人）。
  2. 用手往**正前方**推約 30 cm → 抄下 `kPinpointXPodDirection`。
  3. 用手往**正左方**推約 30 cm → 抄下 `kPinpointYPodDirection`。
  4. 原地**逆時針**轉 90° → 確認朝向顯示接近 `+90°`。
  5. 填入 `Swerve/Constants.java` → **`GyroConstants 3-2`** 並重新部署。

### 3-2 量測 Pinpoint Pod Offset
- **Pedro AutoTune 連結**：[`http://192.168.43.1:10158`](http://192.168.43.1:10158)（連上 Control Hub Wi-Fi 後開啟）
- **要執行的 AutoTune**：**`Pinpoint Tuner`**（對應 `pedro/Tuning.java` → `pedro/procedures/PinpointTuner.java`）
- **操作步驟**：
  1. 在網頁選擇 **`Pinpoint Tuner`**，輸入 Pinpoint 硬體名稱（預設 `pinpoint`）與輪型（`FOUR_BAR` / `SWING_ARM` / `CUSTOM`）。
  2. 依網頁步驟依序執行前進方向、橫移方向與原地逆時針旋轉 180° 量測。
  3. **注意單位換算**：`Pinpoint Tuner` 輸出之 `xPodOffset`、`yPodOffset` 單位為 **inch**；本專案 `Swerve/Constants.java` → **`GyroConstants 3-3`** 採用 **mm**，請將結果 **`× 25.4`** 後填入 `kPinpointXPodOffsetMm` / `kPinpointYPodOffsetMm`（`pedro/Constants.java` 會自動共用此值，不必重複填）。

---

## 階段 4：Swerve 轉向 PIDF 調校

提供兩種方式，二擇一即可（皆位於 `tests/`）：

### 方式 A：手把直接調參（推薦快速上手）
- **OpMode**：`Test_4_TurnPID`（`_4_TurnPidTest.java`）
- **按鍵**：
  - `dpad ← / →`：選 pod（`FL / FR / BL / BR / ALL`）
  - `dpad ↑ / ↓`：選增益（`P / I / D / F`）
  - `RB / LB`：增益 `+ / -`（按住 `RT` 步進 ×10）
  - `A / B / Y / X`：目標 `0° / 90° / 180° / -90°`；`START`：自動 0° ↔ 90° 來回切換
- **調參口訣**：
  1. 先歸零 `I/D/F`，調大 **`kP`** 直到轉向迅速到位但開始輕微過衝。
  2. 若有明顯過衝或震盪，少量增加 **`kD`**（或略降 `kP`）。
  3. 若停下來後常差 1°~3° 推不動，補一點靜摩擦前饋 **`kF`**（0.02~0.10）。
  4. 抄回 `Swerve/Constants.java` → **`DriveConstants 2-4`**（`k...TurnPidf`）。

### 方式 B：電腦網頁／Python 自動調參
- **OpMode**：`Test_4b_TurnPID_LiveTuner`（`_4b_PidfLiveTuner.java` + `TunerHttpServer.java`）
- 連上 Control Hub Wi-Fi，開啟 `tools/swerve-pidf-manual/index.html`（Swerve 手動 PIDF 插件，支援自動抓取或貼上 `Swerve/Constants.java` 數值）進行來回轉與波形調適，最後將結果寫回 `DriveConstants 2-4`。

---

## 階段 5：Pedro Pathing 路徑追蹤調校（Swerve / Mecanum 通用）

- **Pedro AutoTune 連結**：[`http://192.168.43.1:10158`](http://192.168.43.1:10158)（連上 Control Hub Wi-Fi 後開啟，自動依 `Config.drivetrainType` 使用 Swerve 或 Mecanum）
- **依序執行的 AutoTune（皆註冊於 `pedro/Tuning.java`）**：
  1. **執行 `Tests` → 選擇 `Driving Test`**（`pedro/procedures/Tests.java`）：驗證純平移與純旋轉方向。
     - **Swerve**：若純旋轉時四輪沒成切線或方向相反，將 `pedro/Constants.java` 的 `kPodOffsetYSign` 從 `-1.0` 改成 `+1.0`。
     - **Mecanum**：若前進／橫移／旋轉方向有誤，調整 `pedro/Constants.java` → `mecanumConfig` 中各馬達的 `FORWARD` / `REVERSE`。
     - 可順便跑 `Tests` → **`Localization Test` / `Odometry Test`** 確認 Pinpoint 座標與朝向無漂移。
  2. **執行 `Foresight Tuner`**（`pedro/procedures/ForesightTuner.java`）：
     - 依網頁引導自動完成 Forward/Strafe 最大速度 → 自然減速度 → 航向煞車與 Heading kP → 前進/橫移煞車係數 → 平移 PID 辨識。
  3. **貼回程式碼**：
     - 若為 **Swerve**：將產出的 `ForesightConfig` 貼入 `pedro/Constants.java` 的 **`foresightConfig`**。
     - 若為 **Mecanum**：將產出的 `ForesightConfig` 貼入 `pedro/Constants.java` 的 **`mecanumForesightConfig`**。
     - `ForesightLiveConfig` 只給 `Test_8` 即時調參用，不會影響自動模式；用 `Test_8` 調好的數值也要貼到這裡才會生效。
  4. **執行 `Tests` → 依序選擇 `Line Test` / `Curve Test` / `Hold Test`**（`pedro/procedures/Tests.java`）：
     - 實跑直線、曲線與定點保持，確認無明顯超調、震盪或偏離。

---

## 階段 6：Turret 砲台調校（Servo Mode / CR Mode）

- **OpMode**：`Test_5_Turret_Tuner`（`_5_TurretTuner.java`，支援 FullPanels `@Configurable` 與手把操作）
- **前置設定**：先在 `config/Config.java` 最上方設定 `Config.turretType = TurretType.SERVO` 或 `TurretType.CR`，並在 `turretConfig`（**6-0 共用基本設定**）填入：
  - `.TURRET_OFFSET_X(...)`、`.TURRET_OFFSET_Y(...)`（砲台軸心相對機器人中心偏移，單位 inch，前 `+X`、左 `+Y`）
  - `.MIN_AIM_DISTANCE(...)`（預設 `1.0` inch）

### 路線 6-A：Servo Mode（位置伺服模式）
1. 在 `Config.java` 填入機構參數：`GEAR_RATIO`（砲台齒數 ÷ Servo 齒數）、`SERVO_RANGE_DEG`（例如 350°）。
2. 執行 `Test_5_Turret_Tuner`：
   - 用 Panels 修改 `servoPosition`，或用 gamepad1 `dpad ↑/↓`（按住 `RT` 步進 ×5）。
3. 確認以下數值並依序填入 `Config.java`（**6-A**）：
   - **中心點 `TURRET_CENTER`**：把砲台調到正前方（0°）時的位置值。
   - **方向 `DIRECTION`**：增加 `servoPosition` 時若砲台往逆時針轉則設 `+1.0`，往順時針轉則設 `-1.0`。
   - **限位 `MIN_POSITION` / `MAX_POSITION`**：分別測試不撞機構／不扯線的最小與最大安全位置。

### 路線 6-B：CR Mode（連續旋轉伺服 + `AnalogInput` 類比絕對編碼器，無限制 360°）
1. 確認 `Config.java` 中 `turretType = TurretType.CR` 與 `.ENCODER_NAME("turnEncoder")` 正確並部署。
2. 執行 `Test_5_Turret_Tuner`（預設為 `CR (MANUAL)` 手動模式）：
   - **步驟 B1（電壓範圍）**：按 `Y` 重設紀錄，按住 `RB` / `LB` 讓砲台完整轉 1~2 圈，抄下 `minVolts` / `maxVolts` 填入 `ANALOG_MIN_VOLTS`、`ANALOG_MAX_VOLTS`。
   - **步驟 B2（旋轉與編碼器方向）**：
     - 按住 **`RB`** 時，砲台從上往下看應為**逆時針 (CCW)**；若為順時針，把 `DIRECTION` 反號（`+1.0` ↔ `-1.0`）。
     - 逆時針轉動時，畫面上的 `currentDeg` 應增加（`+`）；若減少，把 `ENCODER_DIRECTION` 反號。
   - **步驟 B3（零點 Offset）**：先重新部署已填好電壓範圍的程式，再手動把砲台對準**正前方（0°）**，抄下畫面上的 `rawDeg (ENCODER_OFFSET_DEG)` 填入 `ENCODER_OFFSET_DEG`。重新部署後確認正前方時 `currentDeg ≈ 0.0°`。
   - **步驟 B4（死區、功率上限與 PIDF）**：
     - 按 **`START`**（或在 Panels 開啟 `enablePidTest`）切入 `CR (PID TEST)`。
     - 用 `A (0°)`、`B (90°)`、`X (-90°)`、`dpad ↑ (180°)` 或 Panels `targetDeg` 做階躍測試。
     - 在 Panels 即時微調 `crDeadbandDeg`、`crMaxPower`、`crKp` → `crKd` → `crKf`（靜摩擦補償）→ `crKi`，確認跨過 `±180°` 邊界時會走最短路徑且不抖動。
     - 將結果抄回 `Config.java`（**6-B**）。
   - **步驟 B5（目標速度前饋 `CR_KV`）**：量砲台滿功率時的轉速（deg/s），把 `1 / 轉速` 填入 `config/util/TurretConfig.java` 的 `CR_KV`（例：360 deg/s → `0.0028`）。沒填的話，底盤旋轉時砲台會落後目標。

---

## 階段 7：Flywheel 飛輪 PIDF 與距離-轉速表調校

- **OpMode**：
  - `Test_6_Flywheel_PIDF`（`_6_FlywheelPIDFTuner.java`，支援 Panels `@Configurable`）
  - `Test_6b_Shooter_Lookup`（`_6b_ShooterLookupTuner.java`，搭配 `tools/shooter-lookup-tuner` 查表插件）

### 7-A. 飛輪 Velocity PIDF 調校
1. 確認 `Config.flywheel.direction` 正確（給低轉速測試出球方向，方向相反則改 `FORWARD` / `REVERSE`）。
2. 執行 `Test_6_Flywheel_PIDF`，在 Panels 或用 `dpad ↑/↓`（`RT` ×5、`B` 停止）設定常用目標轉速（例如 `3400 RPM`）：
   - 先調 **`kf`** 讓空載穩態轉速接近目標（`errorRPM ≈ 0`）。
   - 再調 **`kp`** 讓射球掉速後能快速回速且不劇烈震盪；視需要補少量 `ki / kd`。
3. 將調好的值填入 `config/Config.java` → **`flywheelPIDF`**。

### 7-B. 距離-轉速查表與射球掉速實測（推薦搭配 `tools/shooter-lookup-tuner`）
1. 開啟 `tools/shooter-lookup-tuner/index.html` 並連線 Panels（`192.168.43.1:8002`）。
2. 執行 **`Test_6b_Shooter_Lookup`**（可直接在插件點 `▶ 啟動 Test_6b`）：
   - **自由遙控**：與 `ManualControl` 相同操作（左搖桿平移、右搖桿旋轉、`A` 重設朝向、`LT` 吸球、`RT` 射球、`LB` 吐球）。
   - **即時調速**：手把 `dpad ↑/↓` 調整 `targetRPM`（`±50 RPM`，按住 `RB` 微調 `±10 RPM`）、`B` 開關飛輪，或直接在網頁插件點 `-50 / +50 / 套用`。
   - **射球掉速監測**：射球後主迴圈會高頻追蹤並透過 Panels 即時回報 `lastDropRPM`、`lastDropPct`、`lastMinRPM`、`lastRecoveryMs`、`maxDropRPM` 與 `shotCount`（按 `dpad ←` 或網頁「重設掉速」可歸零）。
   - **一鍵寫入查表**：確認進球後，按網頁「⚡ 寫入數據」或手把 **`X` 鍵**，插件會自動讀取 Panels 的 `targetDistance` 與 `targetRPM`（並可自動把該球掉速寫入備註）加入查表。
3. 測完各距離後，複製插件產出的 `DIST_TABLE` / `RPM_TABLE`（或用 `tools/code-sync` 自動更新插件一鍵寫入 `subsystem/Flywheel.java`）。
   - 若臨時要以固定轉速測試，也可在 Panels 設定 `Config.targetRPM`（非 `0` 即覆蓋距離查表；正式比賽前記得改回 `0`）。

---

## 階段 8：Intake 進球／射球馬達方向確認

- **OpMode**：`Test_7_Intake_Test`（`_7_IntakeTest.java`）

### 操作步驟
1. 執行 `Test_7_Intake_Test` → `START`。
2. 先單獨測試馬達方向：
   - 按住 **`dpad ↑`**：單測 `intake 1` 正轉（`+0.5`），應往「吸球／送球」方向轉；相反則改 `Config.intake1.direction`。
   - 按住 **`dpad ↓`**：單測 `intake 2` 正轉（`+0.5`），應往「送進飛輪射球」方向轉；相反則改 `Config.intake2.direction`。
3. 測試完整四種模式：
   - **`LT` (`INTAKE`)**：球可順利吸入且不會誤進飛輪。
   - **`RT` (`SHOOT`)**：球可順暢送入飛輪射出。
   - **`LB` (`OUT`)**：卡球時可順利吐出。
   - **`A` (`IDLE`)**：待機防掉球。

---

## 階段 9：整機整合與賽前驗證

1. **TeleOp 手感微調**：
   - 執行 `TeleOp`（`opmode/ManualControl.java`），視場地表現調整 `Config.teleopHeadingPID`；若使用 `Swerve_TeleOp`，可於 `Swerve/Constants.java` → **`DriveConstants 2-5`** 調整加速限制。
2. **自動模式座標與路徑確認**：
   - 在 `config/PoseConfig.java` 與 `config/PathConfig.java` 核對場地座標（`targetPose`、`startPose`、`bluePark`、`redPark`、`flower`）。
   - 以 `opmode/util/AutoBase.java` 與 `opmode/auto/ExampleAuto.java` 為範本撰寫比賽用自動程式。
3. **賽前快速檢查清單**：
   - [ ] `Config.java` 五個 `is...Enable` 開關皆為 `true`
   - [ ] `Config.targetRPM` 已設回 `0`（啟用距離查表）
   - [ ] `Config.drivetrainType`（`SWERVE` / `MECANUM`）與 `Config.turretType`（`SERVO` / `CR`）與實體機器一致
   - [ ] 確認四顆 Swerve 輪子開機後 `Test_2_AutoSetOffset` 擺正為 `0°`
   - [ ] 確認電池滿電（> 12.5 V）與 Pinpoint 狀態為 `READY`
