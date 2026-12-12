# 自寫 Swerve Auto 路徑：實作計畫（v6）

> 專案：`Swerve_TEST_FILE/Simple_Swerve_Structure`（FTC SDK 12.0）
> 程式碼根目錄：`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`（下文路徑都相對於這裡）
> 實作時請遵守專案根目錄的 `CLAUDE.md`（繁體中文、分區編號、單位命名、Better Comments 標記）。

## Context

目前自動階段（`Swerve_Autonomous.java`）完全靠 Pedro Pathing（`pedro/Constants.create()` → `Follower`），
自寫的 `Swerve/SwerveSubsystem` 只用在 TeleOp。目標是不依賴 Pedro，用自己的底盤程式跑自動路徑。

**使用者需求**：
- 每一段路徑指定「**速度上限 + 終點位置 + 終點車頭角度**」（起點 = 目前位置 / 上一段終點）
- 路徑可以是**曲線**（用 Pedro Visualizer 畫控制點），但**每段終點都會停下來做動作**
- **不要用時間參數化的軌跡**：曲線進度用「沿曲線走了多遠」計算
- 沒有每段逾時

參考範例：SeanSun6814/FRC0ToAutonomous `#6 Swerve Drive Auto`（我們的 SwerveSubsystem / Constants 是從它移植的）。
只借用它的「朝向用 ProfiledPID」與「Command 串段」寫法，不採用它的時間軌跡。

### 版本紀錄

| 版本 | 變更重點 |
| --- | --- |
| v2 | 修正盤點；前饋與電壓補償順序重排；減速度、settle、邊轉邊走補償 |
| v3 | 朝向用 `ProfiledPIDController` + 連續朝向；Command 包裝 |
| v4 | 刪除時間軌跡與逾時；每段速度上限；不用輪子 encoder 里程計，Pinpoint 掉線就停車 |
| v5 | 曲線改為距離參數化 Bézier 跟隨；取消「經過點不停車」；控制點用 Pedro Visualizer |
| v6 | 邏輯複查修正 11 項，見下表 |

### v6 邏輯複查修正

| # | 問題 | 修正位置 |
| --- | --- | --- |
| L1 | 電壓補償放在 normalize 之後，低電壓時單輪功率會 > 1 被各自 clamp，方向又歪掉 | 0-d：normalize 改用「**目前電壓下**的可達速度」 |
| L2 | 「TeleOp 新舊功率相同」不成立：補償公式從 Pedro 換成 12/V | 驗證 2：改成「12 V 時相同 / 關補償時相同」 |
| L3 | 前饋量測寫「速度換算回 12 V」，物理上應換算的是功率 | 0-b：`等效 12 V 功率 = p × V / 12` |
| L4 | ! SolversLib `Debouncer` 註解寫秒，程式卻用 `debounce × 1e6` 比奈秒 = **毫秒**；傳 0.15 只等 0.15 ms | 1-1：不用 Debouncer，改用 dt 累加的 settle 計時 |
| L5 | `ProfiledPIDController` 只有 P 追 setpoint，沒加 setpoint 速度前饋，轉動時會落後 ω / kP（ω = 1.5、kP = 3 → 落後約 29°） | 規則 A：`omega = setpoint.velocity + kP × 誤差` |
| L6 | 朝向目標每圈重新展開，誤差接近 180° 時可能切換分支、半路反轉 | 規則 A：目標只在每段開始展開**一次** |
| L7 | kPTranslation = 1.5 時，√(2ad) 和 kP·d 的交叉點在 0.89 m，最後近 1 m 是指數收斂，2 cm 要約 2.5 秒 | 1-3：kPTranslation 用交叉距離來定，預設約 6 |
| L8 | 曲線只用「目前點」的曲率降速，車子會全速衝進急彎才煞車 | 2-1：建立時預先算速度表（反向掃描，提前減速） |
| L9 | 曲線交接 DriveToPose：曲線速度 √(2a·0.1) ≈ 0.45 m/s，DriveToPose 的 kP·d 只有 0.15 m/s，交接瞬間掉速；朝向控制器 reset 也會讓角速度歸零 | 2-2：兩邊用同一條速度公式，且**共用同一個朝向控制器** |
| L10 | Pinpoint 單一圈讀取異常（I2C 偶發）就結束整個 Auto | 規則 C：連續 N 圈不是 READY 才停 |
| L11 | 帶 Auto 結束朝向進 TeleOp 後，field-centric 的「前」變成場地 +x，不一定是駕駛手的前方 | 1-6：新增駕駛視角 offset |

---

## 已確認的決策

| # | 問題 | 決定 |
| --- | --- | --- |
| 1 | 路徑型式 | 不用時間軌跡。直線段 = DriveToPose；曲線段 = 距離參數化 Bézier 跟隨，最後交給 DriveToPose 停穩 |
| 2 | 逾時 | 不做每段逾時 |
| 3 | Pinpoint 掉線 | 不考慮備援。連續 N 圈不是 `READY` → telemetry 顯示原因 → `stopModules()`，Auto 結束 |
| 4 | 輪子 encoder 里程計 | ! 驅動 DC 馬達**沒裝 encoder**，輪子里程計位置無效，Auto 不可使用 |
| 5 | 中途經過點不停車 | 不做（每段終點都要停下做動作） |
| 6 | 控制點工具 | Pedro Pathing Visualizer；場地座標直接用 Pedro 的（英寸、逆時針為正） |

---

## 現況盤點（已對照程式碼確認）

| 項目 | 狀態 | 位置 |
| --- | --- | --- |
| 底盤速度輸出 | ✅ `drive(vx, vy, omega, fieldRelative)`、`setChassisSpeeds()`、`setModuleStates()` | `Swerve/SwerveSubsystem.java` 7 區 |
| 里程計 | ⚠️ Pinpoint 正常時用 Pinpoint；不正常時**自動退回輪子 encoder**（沒裝 encoder → 位置凍結） | `SwerveSubsystem.java` 6 區 |
| 重設起點 | ✅ `resetOdometry(x, y, heading)`（會一起寫回 Pinpoint） | `SwerveSubsystem.java:184` |
| 安全機制 | ✅ 編碼器 FAULT 四輪全停 | `setModuleStates()` 7-3 |
| 電壓補償 | ⚠️ 乘在**速度**上（Pedro 公式，內含 `kStaticFrictionCoefficient = 0.1`），在 normalize 之前 | `setModuleStates()` 7-4 |
| 速度 → 功率 | ⚠️ `power = v / kPhysicalMaxSpeed`（理論值 2.09 m/s），之後再 × cos(輪向誤差) | `SwerveModule.setDesiredState()` 9-2、`applyState()` 9-4 |
| 原始功率輸出 | ✅ `setDesiredPower(angleRad, power, ignoreAngle)`：不經過速度換算、不乘 cos | `SwerveModule.java:441` |
| Auto 常數 | ⚠️ `AutoConstants` 已定義，**沒有任何程式使用**（已 grep，含 DesktopSim） | `Swerve/Constants.java` 4 區 |
| 前饋類別 | ✅ `SimpleMotorFeedforward(ks, kv)`；`calculate(v) = ks·sign(v) + kv·v`，是奇函數，optimize 翻正負號不受影響 | `SolversLib/controller/wpilibcontroller/` |
| 朝向 Profiled PID | ⚠️ 沒有 `enableContinuousInput`；只有 P 追 setpoint（無速度前饋）；profile 步進用 `System.nanoTime()` 量的上一圈週期；`reset(pos)` 會一起重設計時 | `SolversLib/controller/wpilibcontroller/ProfiledPIDController.java` |
| `Debouncer` | ! 單位 bug：註解寫秒，實際是毫秒（`nanoTime 差 ≥ debounce × 1e6`）。**本計畫不使用** | `SolversLib/util/Debouncer.java:85` |
| `P2PController` | ⚠️ 對稱 `SlewRateLimiter` 會限制減速 → 衝過頭；只參考向量寫法 | `SolversLib/p2p/P2PController.java` |
| Command 框架 | ✅ `CommandBase`、`SequentialCommandGroup`、`InstantCommand`、`WaitCommand`；`SwerveSubsystem` 已繼承 `SubsystemBase` | `SolversLib/command/` |
| 桌面模擬 | ✅ DesktopSim 已有即時（`nanoTime`）的底盤位置積分模型，可直接接 DriveToPose 輸出 | `DesktopSim/src/desktopsim/SwerveDesktopSim.java` 8-4 |
| 硬體參數 | ⚠️ Pinpoint 方向 / offset 還是 TODO，**Auto 位置準度完全依賴 Pinpoint** | `Constants.java` 3 區 |
| 調參工具 | ✅ `tuning/PidfLiveTuner` + `TunerHttpServer` | `tuning/` |

! 自寫 Auto 和 Pedro Auto 不能同時建立（兩邊都會搶 Pinpoint），新 OpMode 只建 `SwerveSubsystem`。

---

## 共用規則

### A. 朝向控制：`ProfiledPIDController` + 連續朝向 + 速度前饋

```java
// 每段開始（setTarget）時做一次：
// 1. 連續朝向從目前朝向開始
continuousHeadingRad = headingRad;
lastHeadingRad = headingRad;
// 2. 目標只展開一次（走最短邊）；之後整段都用這個 goal，不再重新展開
goalRad = continuousHeadingRad + SwerveModule.angleWrap(targetRad - continuousHeadingRad);
thetaController.reset(continuousHeadingRad);

// 每圈：
// * 連續朝向：跨過 ±π 時不會跳 2π，profile 內部的 setpoint 才不會突然差一整圈
continuousHeadingRad += SwerveModule.angleWrap(headingRad - lastHeadingRad);
lastHeadingRad = headingRad;
double feedbackRadPerSec = thetaController.calculate(continuousHeadingRad, goalRad);
// * 加上 profile 的 setpoint 速度當前饋，不然轉動時會落後 ω / kP
double omegaRadPerSec = thetaController.getSetpoint().velocity + feedbackRadPerSec;
```

- `ProfiledPIDController(kPThetaController, 0, 0, kThetaControllerConstraints)`
- ! 不能直接拿 `getHeading()`（已 wrap）當 measurement：跨過 180° 時從 +π 跳到 −π，誤差瞬間變 2π
- ! 目標每圈重新展開的話，誤差接近 180° 時可能換到另一邊，車子半路反轉（L6）
- ! profile 步進用的是真實時間（`nanoTime`），DesktopSim 必須即時跑（目前就是），不能快轉
- |目標 − 目前| < kHeadingDeadbandRad（停止輸出死區，比到點容許 kHeadingToleranceRad 小）且 profile 走完時，`omega` 輸出 0

### B. 輸出路徑

- 控制器輸出 field-relative (vx, vy, omega) → `swerve.drive(vx, vy, omega, true, dt)`（1-2 的邊轉邊走補償）

### C. Pinpoint 健康檢查

- 每圈 `swerve.isPinpointReady()`；**連續 `kPinpointFaultSamples`（例如 3）圈**不是 READY → telemetry 顯示「Pinpoint 掉線：狀態 = XXX，Auto 已停止」→ `stopModules()` → 結束 Auto
- * 跟轉向編碼器的 FAULT 判定（`kEncoderFaultSamples`）同樣作法，避免單一圈 I2C 異常就結束整場 Auto
- 未達 N 圈之前：這圈照常輸出（位置是上一圈的值，最多延遲幾十 ms）
- ! 不退回輪子 encoder 里程計：沒裝 encoder，退回後位置凍結，車子會一直往前推

---

## 階段 0：前置（硬體量測 + 前饋）

### 0-a Pinpoint 確認

- 用 `tests/_3_PinpointTest.java` 推前 / 推左確認方向，量 pod offset，填入 `GyroConstants` 3-2-1。

### 0-b 新增 `tests/_5_DriveFeedforwardTest.java`

- 用 `SwerveModule.setDesiredPower(0, power, false)` 直接給**原始功率**（不經過前饋、不乘 cos、沒有電壓補償）
- 四輪朝前，heading 保持 0（`getVelX` 是場地座標）
- 依序跑功率 0.2 / 0.3 / … / 0.8，每段等速度穩定後，取 Pinpoint 平均速度，同時記錄電池電壓 V
- 每筆換算成**等效 12 V 功率**：`p12 = p × V / 12`
- 線性回歸 `p12 = kS + kV · v`：截距 = kS、斜率 = kV；telemetry 顯示建議值與 R²，人工抄回 Constants
- ! 場地 144 in ≈ 3.66 m，每個功率要能跑到速度穩定；不夠長就降低最高測試功率，或來回跑

### 0-c `Constants.DriveConstants` 新增前饋常數（預設值讓 TeleOp 行為不變）

- `kDriveKsPower = 0.0`（靜摩擦，單位 power，範圍 0 ~ 1，12 V 下的值）
- `kDriveKvPowerPerMps = 1.0 / kPhysicalMaxSpeedMetersPerSecond`（單位 power / (m/s)，12 V 下的值）
- `kMaxAchievableSpeedMps = (1 − kDriveKsPower) / kDriveKvPowerPerMps`（12 V 時功率 1.0 跑得到的速度，給 Auto 速度上限參考）

### 0-d 輸出流程重排（`SwerveSubsystem.setModuleStates()` + `SwerveModule.setDesiredState()`）

舊：速度 × voltageScale（Pedro 公式）→ normalize(kPhysicalMax) → `v / kPhysicalMax` → × cos

新：

```
7-4 目前電壓下的可達速度 = (batteryVolts / 12 − kS) / kV          // 電壓越低，可達速度越低
    normalizeWheelSpeeds(states, 目前電壓下的可達速度)            // ! 先縮，之後功率一定 ≤ 1，不會單輪 clamp 讓方向歪掉
9-2 power12 = SimpleMotorFeedforward.calculate(v)                   // 12 V 下需要的功率（kS 在 normalize 之後才加）
    power   = power12 × (12 / batteryVolts)                          // 電壓補償包住整個功率（含 kS）
9-4 power × cos(輪向誤差)                                            // 原本的流程不變
```

- 補償關閉時（`kTeleOpVoltageCompensation` / `kAutoVoltageCompensation` = false），batteryVolts 固定當 12 V；TeleOp 預設關、Auto 預設開
- ! 可達速度 ≤ 0（電壓極低）時當成 0.1 m/s 下限，避免除以 0 或負值
- ! kS 跟 Pedro 公式的 `kStaticFrictionCoefficient` 都在補靜摩擦；自寫路徑改用上面的補償，`voltageScale` 與 Pedro 公式不再用於 `setModuleStates()`
- * Pedro 的 `setDesiredPower()` 走自己的路徑，不受影響
- batteryVolts 從 `SwerveSubsystem` 傳給模組（例如 `setDesiredState(state, batteryVolts)`）

---

## 階段 1：點對點 driveToPose

### 1-1 新檔 `Swerve/auto/DriveToPoseController.java`

純計算類別（不碰硬體、不讀時鐘，時間都從 dt 進來，可放進 DesktopSim 測）。

**每段輸入**
- 終點 `Pose2d`（m, rad）：位置 + 車頭角度
- 速度上限 `maxSpeedMps`（每段各自設定；! 邊走邊轉的段建議 ≤ 可達速度 80%，留輪速給旋轉）
- `setTarget(target, maxSpeedMps, keepHeadingController)`：曲線交接時 `keepHeadingController = true`（見 2-2）

**每圈輸入 / 輸出**
- 輸入：目前 `Pose2d`、dt（先 `clamp(dt, 0, 0.05)`）
- 輸出：field-relative vx, vy (m/s)、omega (rad/s)

**平移速度（共用公式，2-2 也用同一個）**

```
目標速度 = min(kPTranslation × d,              // 最後幾公分的收斂
              √(2 × kMaxDecel × d),            // 減速曲線
              maxSpeedMps)
目標速度 = min(目標速度, 上次速度 + kMaxAccel × dt)   // 只限制往上，減速交給 √(2ad)
方向     = (dx, dy) / d                          // 向量算，不分 x / y 各自 P
d < kPositionDeadbandMeters → 平移輸出 0        // ! 避免 kS 在目標附近來回推；死區 < 到點容許 kPositionToleranceMeters
```

- 換新目標時「上次速度」**沿用**，不歸零
- 這個公式抽成 static 方法 `approachSpeedMps(d, lastSpeed, maxSpeed, dt)`，給 CurveFollower 共用

**朝向**：共用規則 A

**到點判定（不用 Debouncer，L4）**

```
在容許範圍內（d < 位置容許 且 |朝向誤差| < 朝向容許）→ settleSec += dt
否則 → settleSec = 0
atTarget() = settleSec ≥ kSettleTimeSec
```

- 這是唯一的換段條件

### 1-2 `SwerveSubsystem` 修改

- 新增 `drive(vx, vy, omega, fieldRelative, dtSec)` 多載：座標轉換用 `heading + omega × dt / 2`（DesktopSim 8-4 也是這樣積分）
  - 原本的 4 參數版本保留（dt = 0，行為不變）
- 新增 `isPinpointReady()`：`gyroType == PINPOINT` 且狀態 `READY`
- 新增 `getPinpointStatus()`：給 telemetry 顯示掉線原因
- 新增 `getBatteryVolts()`（已有欄位 `batteryVolts`）

### 1-3 `Constants.AutoConstants` 整理

| 常數 | 動作 | 單位 / 說明 |
| --- | --- | --- |
| `kPXController` / `kPYController` | 合併成 `kPTranslation` | (m/s) / m |
| `kPTranslation` | 預設約 **6.0**（L7） | 交叉距離 d* = 2 × kMaxDecel / kP²；kMaxDecel = 1 時 kP = 6 → d* ≈ 5.6 cm。kP 太小，最後一段會變成慢慢爬 |
| `kMaxSpeedMetersPerSecond` | 改名 `kDefaultSegmentSpeedMps` | 每段沒指定速度時的預設值（`PathBuilder.line(x, y, heading)` / `curve(cp, x, y, heading)` 不帶速度的多載），從 `kMaxAchievableSpeedMps` 打折 |
| `kMaxAccelerationMetersPerSecondSquared` | 保留 | m/s² |
| `kMaxDecelMetersPerSecondSquared` | 新增 | m/s²，通常比加速度小 |
| `kPThetaController`、`kThetaControllerConstraints` | 保留 | 規則 A |
| `kPositionToleranceMeters`、`kHeadingToleranceRad` | 保留 | m、rad：到點（settle）容許 |
| `kPositionDeadbandMeters`、`kHeadingDeadbandRad` | 新增 | m、rad：停止輸出死區（0.5 cm / 0.5°），必須小於到點容許，車子才不會停在容許邊緣 |
| `kSettleTimeSec` | 新增 | s，例如 0.15 |
| `kPinpointFaultSamples` | 新增 | 圈數，例如 3 |

- ! kPTranslation 大時，kS 一定要先量（0-b），不然最後幾公分的小速度推不動車

### 1-4 位置點常數

- 場地座標用 Pedro 的（英寸 / deg），名稱結尾 `Inches` / `Deg`；速度 `Mps`
- 英寸 / deg → m / rad 只在 `line()` / `curve()` 工具方法裡換算一次（`DistanceUnit.INCH.toMeters()`、`Math.toRadians()`）
- 寫法見 2-4

### 1-5 新 OpMode `Swerve_PoseAuto.java`（`@Autonomous`，LinearOpMode）

**init**
1. 建 `SwerveSubsystem`；所有路徑段（含曲線取樣、速度表）在 init 建好
2. init 迴圈持續 `periodic()`，Pinpoint 不是 READY 時 telemetry 顯示「尚未就緒」

**start**
1. `waitForStart()` 之後**再呼叫一次** `resetOdometry(起點)`
2. 下一圈 `periodic()` 後檢查位置離起點 < 1 cm、朝向 < 1°；不符就再 reset 一次（Pinpoint 寫入可能慢一圈）

**每圈**
1. `swerve.periodic()`
2. 規則 C：Pinpoint 檢查
3. 目前這段的 controller / follower 算速度 → `swerve.drive(vx, vy, omega, true, dt)`
4. `atTarget()` → `stopModules()` → 做動作 → 下一段；最後一段到點後結束

**Telemetry**
- 第幾段、目標、誤差（deg 顯示）、輸出速度、曲線進度（s / 總長）、Pinpoint 狀態、`swerve.addTelemetry()`

### 1-6 Auto → TeleOp 位置交接（選做）

- 新增 `Swerve/PoseStorage.java`：static `Pose2d lastPose` + `long savedAtMillis`，Auto 每圈寫入
- `SwerveSubsystem` 建構子 4-5：有存值且未超過有效時間（例如 2 分鐘）才用，否則用 `TeleOpStartConstants`
- ! 交接後 heading 是 Pedro 場地朝向，field-centric 的「搖桿往前」= 場地 +x，不一定是駕駛手的前方（L11）
  - 新增 `kDriverForwardHeadingDeg`（單位 deg：駕駛手「往前」對應的場地朝向），TeleOp 做 field-centric 轉換時減掉它
  - 紅 / 藍聯盟方向不同時，要分兩個值或在 TeleOp 選

### 1-7 調參與模擬

- DesktopSim：已有即時底盤模型（8-4 位置積分），新增模式把 DriveToPose / CurveFollower 的輸出接到模擬底盤，網頁畫出目標、路徑、實際軌跡
- 調參：kPTranslation、kPThetaController、加 / 減速度、kPCrossTrack、側向加速度 → 新 OpMode `tuning/AutoLiveTuner`（共用 `TunerHttpServer`，port 8099）
  - 不直接改 `PidfLiveTuner`：它自己建四顆 `SwerveModule`、只做轉向，跟 `SwerveSubsystem` 會搶同一組硬體
  - 電腦端用 `tools/auto_tuner/auto_tuner.py`：`gains --set` → `run <路徑>` → 印出每段終點誤差、過衝、最高速度、曲線偏離
  - 測試路徑以按下 run 那一刻的車子為原點（車子座標），預設跑完開回起點
  - 執行中不能改調參值；每段有 15 s 安全逾時（只有調參工具有）
  - 每段的 Command 包裝抽成共用的 `Swerve/auto/SegmentRunner`，`Swerve_PoseAuto` 與調參工具共用

### 1-8 Command 包裝

純計算類別不變，另外包一層 SolversLib `CommandBase`：`Swerve/auto/DriveToPoseCommand.java`、`Swerve/auto/FollowCurveCommand.java`

| 方法 | 內容 |
| --- | --- |
| `initialize()` | 設目標與速度上限、reset 朝向控制器 |
| `execute()` | Pinpoint 檢查 → 算速度 → `drive()` |
| `isFinished()` | `atTarget()`，或 Pinpoint 掉線 |
| `end()` | `stopModules()` |

- `addRequirements(swerve)`
- 用法 A（`CommandOpMode`）：`SequentialCommandGroup(InstantCommand(resetOdometry), DriveToPoseCommand…, 動作 Command…, InstantCommand(stopModules))`
- 用法 B（`LinearOpMode` 狀態機）：每段自己呼叫 `initialize()` / `execute()` / `isFinished()` / `end()`
- ! 用法 A 時 `swerve.periodic()` 由 `CommandScheduler` 呼叫，OpMode 迴圈**不要再呼叫一次**
- ! Pinpoint 掉線要停整個 group：Command 提供 `wasAborted()`，外層檢查後 `CommandScheduler.cancelAll()`

---

## 階段 2：曲線路徑（距離參數化，不計時）

### 2-0 概念

| | 時間參數化（不採用） | 距離參數化（採用） |
| --- | --- | --- |
| 進度怎麼算 | 過了幾秒 → 查表該在哪 | 曲線上離車子最近的點 → 還剩多遠 |
| 車子被擋住 / 變慢 | 目標照樣往前跑，越落越遠 | 進度跟著車子實際位置 |
| 速度怎麼決定 | 時間表 | 速度表（彎道 + 終點減速）+ 每段速度上限 |

直線段直接用 DriveToPose，不經過這裡。

### 2-1 新檔 `Swerve/auto/BezierCurve.java`（純計算，init 時建好）

**曲線**
- 輸入：起點（上一段終點）、**任意數量**控制點、終點（m）
- 用 de Casteljau 演算法算點；切線 = 最後一層兩點相減

**取樣表（建立時算一次）**
- 取樣 N = `kCurveSampleCount`（例如 100）點：位置、切線單位向量、曲率、累積弧長 s
- 速度表 `vMax[i]`（L8）：
  1. 彎道上限：`vMax[i] = √(kMaxLateralAccelMps2 / |曲率|)`；! |曲率| < 1e-3 時不限制（避免除以接近 0）
  2. 終點：`vMax[N−1] = 0`
  3. **反向掃描**：`vMax[i] = min(vMax[i], √(vMax[i+1]² + 2 × kMaxDecel × Δs))`
  - * 反向掃描讓車子在進急彎「之前」就開始減速，不會衝進彎道才煞車

**提供的方法**
- `getLength()`
- `findClosest(robotXY, lastS)`：只在 `[lastS, lastS + kClosestSearchWindowMeters]`（例如 0.3 m）範圍找；在最近的兩個取樣點之間做線段投影，進度才平滑
  - ! 只往前找：避免 S / U 形曲線上跳到另一段彎，或往回跳
- `getPoint(s)`、`getTangent(s)`、`getMaxSpeed(s)`：用 s 在取樣表裡內插

### 2-2 新檔 `Swerve/auto/CurveFollower.java`（純計算）

**結構**：CurveFollower **內含一個 DriveToPoseController**，兩者共用同一個朝向控制器（L9）

**每段輸入**：`BezierCurve`、終點車頭角度、速度上限

**每圈計算**

```
2-2-1 s      = curve.findClosest(目前位置, 上一圈的 s)
2-2-2 剩餘   = curve.getLength() − s
2-2-3 速度   = min(curve.getMaxSpeed(s),                       // 彎道 + 終點減速（速度表）
                   DriveToPoseController.approachSpeedMps(剩餘, 上次速度, 這段速度上限, dt))
              // * 跟 DriveToPose 同一條公式，交接時速度連續
2-2-4 平移   = 速度 × 切線方向
             + kPCrossTrack × (曲線上最近點 − 目前位置)          // 偏離曲線就拉回來
             整體向量長度 clamp 到「這段速度上限」
2-2-5 朝向   = 共用規則 A，目標 = 這段的終點車頭角度（整段慢慢轉過去）
```

**交接給 DriveToPose（停穩）**
- 剩餘 < `kCurveHandoffMeters`（例如 0.10 m）→ 內部的 DriveToPoseController `setTarget(終點 pose, 速度上限, keepHeadingController = true)`
  - 「上次速度」沿用、朝向控制器不 reset → 速度與角速度都連續
- 之後每圈交給 DriveToPose；`atTarget()` → 換段、做動作

### 2-3 `Swerve/auto/FollowCurveCommand.java`

- 同 1-8 結構；`initialize()` 重設 s = 0 與朝向控制器

### 2-4 路徑段寫法

```java
// 直線段：到 (24, 0)、車頭 90°、最快 0.8 m/s（單位英寸 / deg / m/s）
line(24.0, 0.0, 90.0, 0.8);
// 曲線段：控制點 (36, 24)，到 (24, 48)、車頭 180°、最快 0.6 m/s；控制點可以有多個
curve(new double[][]{{36.0, 24.0}}, 24.0, 48.0, 180.0, 0.6);
```

**從 Pedro Visualizer 抄點**
1. Visualizer 畫好路線，匯出程式碼
2. 每段 `new BezierCurve(起點, 控制點…, 終點)`：起點不抄（自動接上一段終點）；中間的 Pose 照順序抄成控制點；最後一個 Pose 抄成終點；`BezierLine` 抄成 `line()`
3. 車頭角度：抄該段 heading interpolation 的**終點角度**，轉成 deg
   - * 我們的車頭是「整段慢慢轉到終點角度」，最接近 Pedro 的 linear；tangential（車頭跟著切線）不支援
4. 速度：Visualizer 沒有，每段自己填
5. 起點 pose 抄到 `Swerve_PoseAuto` 的起點常數

**座標慣例**
- 自寫 Auto 的場地座標 = Pedro 場地座標（英寸，逆時針為正，heading 0 = 朝 +x）
- * `resetOdometry(Pedro 起點)` 後 Pinpoint 用同一套座標回報，不需要換軸；`TeleOpStartConstants` 原本也是 Pedro 座標
- ! 「+x 往前、+y 往左」是**車子座標**，只有 heading = 0 時跟場地軸重合，不要拿來換算 Visualizer 的點

### 2-5 新增常數（`AutoConstants`）

| 常數 | 單位 | 用途 |
| --- | --- | --- |
| `kPCrossTrack` | (m/s) / m | 偏離曲線時拉回來的力道 |
| `kMaxLateralAccelMps2` | m/s² | 彎道降速（越小彎道越慢） |
| `kCurveHandoffMeters` | m | 剩多少距離交給 DriveToPose |
| `kCurveSampleCount` | 個 | 曲線取樣點數 |
| `kClosestSearchWindowMeters` | m | `findClosest` 往前找的範圍 |

---

## 實作順序

| 步驟 | 內容 | 依賴 |
| --- | --- | --- |
| 0-a | Pinpoint 方向 / offset | — |
| 0-b | `_5_DriveFeedforwardTest`（回歸求 kS、kV） | 0-a |
| 0-c / 0-d | 前饋常數 + 輸出流程重排（先用 kS = 0、kV = 1 / kPhysicalMax 上線） | — |
| 1-1 | `DriveToPoseController`（含規則 A）+ DesktopSim 模式 | 可與 0-a / 0-b **同時進行** |
| 1-2 / 1-3 | `SwerveSubsystem` 修改、AutoConstants 整理 | — |
| 1-5 | `Swerve_PoseAuto`（直線段） | 1-1、1-2、0-d |
| 1-8 | `DriveToPoseCommand`（用法 A 需要時再做） | 1-1 |
| 1-6 | PoseStorage + 駕駛視角 offset（選做） | 1-5 |
| 2-1 | `BezierCurve` + DesktopSim 畫出取樣點與速度表 | 可與階段 1 同時進行 |
| 2-2 / 2-3 | `CurveFollower` + `FollowCurveCommand` | 1-1、2-1 |
| 2-4 | `Swerve_PoseAuto` 加入曲線段 | 1-5、2-2 |

---

## 要修改 / 新增的檔案

| 檔案 | 動作 | 步驟 |
| --- | --- | --- |
| `Swerve/Constants.java` | 前饋常數、整理 AutoConstants、新增曲線常數、（選做）`kDriverForwardHeadingDeg` | 0-c、1-3、2-5、1-6 |
| `Swerve/SwerveModule.java` | `setDesiredState()` 改用 `SimpleMotorFeedforward` + 電壓補償 | 0-d |
| `Swerve/SwerveSubsystem.java` | 7-4 改用目前電壓可達速度 normalize、傳電壓給模組、`drive()` dt 多載、`isPinpointReady()` / `getPinpointStatus()` / `getBatteryVolts()`、（選做）建構子讀 PoseStorage | 0-d、1-2、1-6 |
| `Swerve/SwerveJoystickCmd.java` | （選做）field-centric 減掉駕駛視角 offset | 1-6 |
| `tests/_5_DriveFeedforwardTest.java` | 新增 | 0-b |
| `Swerve/auto/DriveToPoseController.java` | 新增 | 1-1 |
| `Swerve/auto/DriveToPoseCommand.java` | 新增 | 1-8 |
| `Swerve/auto/BezierCurve.java` | 新增 | 2-1 |
| `Swerve/auto/CurveFollower.java` | 新增 | 2-2 |
| `Swerve/auto/FollowCurveCommand.java` | 新增 | 2-3 |
| `Swerve_PoseAuto.java` | 新增 | 1-5、2-4 |
| `Swerve/PoseStorage.java` | 新增（選做） | 1-6 |
| `DesktopSim/src/desktopsim/SwerveDesktopSim.java`（+ `web/index.html`） | DriveToPose / 曲線模擬模式 | 1-7、2-1 |
| `Swerve/auto/SegmentRunner.java` | 新增（從 `Swerve_PoseAuto` 抽出） | 1-5、1-7 |
| `tuning/AutoLiveTuner.java` | 新增：實車 Auto 即時調參 OpMode | 1-7 |
| `tools/auto_tuner/auto_tuner.py` | 新增：電腦端指令工具 | 1-7 |

---

## 驗證

1. **編譯**（在 `Swerve_TEST_FILE/Simple_Swerve_Structure`）：
   `JAVA_HOME="C:/Program Files/Android/Android Studio/jbr" ./gradlew :TeamCode:compileDebugJavaWithJavac --offline -q`
2. **TeleOp 不變**（kS = 0、kV = 1 / kPhysicalMax）：
   - 補償關閉時（TeleOp 預設），新舊流程功率完全相同
   - 開補償、電壓 12 V 時相同；其他電壓只差在補償公式（12 / V vs Pedro 公式），手感應接近
3. **DesktopSim**：
   - 從各種起點收斂、不過衝；最後 10 cm 不會慢慢爬（kPTranslation 交叉距離正確）
   - 不同速度上限（0.3 / 0.8 m/s）都不會超速
   - 朝向 170° → −170° 走 20° 短邊；0° → 179° 不會半路反轉；轉動時朝向不會明顯落後 profile
   - settle：在容許範圍內停滿 kSettleTimeSec 才換段
4. **前饋量測**：回歸 R² > 0.95；套用 kS 後，0.05 m/s 指令車子能穩定慢速移動。
5. **實車點對點**（地上貼膠帶量）：
   - 往前 1 m → 往左 1 m → 原地轉 90° → 邊走邊轉 90° → 轉到 180° 再到 −170° → 正方形回原點
   - 誤差 < 2 cm / 2°；到點不抖、不過衝
   - 低電量電池（< 12 V）跑同一條：路線方向不歪
   - 故障測試：跑到一半拔 Pinpoint 線 → 幾圈內停止、telemetry 顯示原因、後面的段不再跑
6. **Command 版本**（若做用法 A）：跟用法 B 結果一致；沒有重複呼叫 `periodic()`；Pinpoint 掉線會停整個 group。
7. **曲線**：
   - DesktopSim：S 形曲線偏離 < 5 cm；**進急彎前**就減速；`findClosest` 不跳段、不往回跳
   - DesktopSim：途中把車推開 20 cm，會拉回曲線繼續走
   - DesktopSim / 實車：交接 DriveToPose 時速度與角速度沒有斷層；終點誤差 < 2 cm / 2°
8. **Pedro 座標確認**（第一次用 Visualizer 點位前）：
   - 起點設成 Visualizer 起點，跑「往 +x 24 in → 往 +y 24 in → 車頭轉到 90°」，方向要跟 Visualizer 畫面一致
   - 同一條路線用舊的 `Swerve_Autonomous`（Pedro）跑一次對照，兩邊終點差 < 2 in
