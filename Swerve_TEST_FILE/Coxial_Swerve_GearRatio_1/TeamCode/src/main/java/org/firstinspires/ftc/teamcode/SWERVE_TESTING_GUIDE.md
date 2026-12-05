# 齒輪比 1 Swerve 測試指南

## Panels / 圖表

1. 部署機器人程式碼。
2. 將電腦連線至機器人 Wi-Fi。
3. 開啟 `http://192.168.43.1:8001`。
4. 執行 `Swerve_TeleOp` 或 `Swerve Encoder Reader`。
5. 在 Panels Graph 中選取常用數據序列：
    - `FL.angle.currentDeg`、`FL.angle.targetDeg`、`FL.turn.errorDeg`、`FL.turn.output`
    - `FR`、`BL`、`BR` 同樣選取
    - `*.encoder.voltage`
    - `*.drive.output`、`*.drive.velocityMps`
    - `*.state`、`*.samples.invalid`
    - `loop.ms`、`loop.hz`、`heading.source`（0=Pinpoint、1=IMU、2=None）
    - 使用 Pinpoint 時：`pinpoint.headingDeg`、`pinpoint.xM`、`pinpoint.yM`；使用 Control Hub IMU 時：`imu.headingDeg`（IMU 沒有位置）

`SwerveTuning` 已標記為可在 Panels 中調整。從保守數值開始，每次只更改一個參數。

## 步驟 0：手動連續輸入與故障測試

先將驅動輪架空，再執行 `Swerve_TeleOp`。維持較低的平移與旋轉倍率，每個輸入持續數秒，並直接切換至下一個輸入：

1. 前進、後退、左平移、右平移；
2. 逆時針旋轉與順時針旋轉；
3. 前進＋平移、前進＋旋轉，再來平移＋旋轉；
4. 三軸同時輸入，然後放開所有搖桿；
5. 切換場地導向／機器人導向模式，並重複相同流程。

預期行為：

- 每次切換皆維持有限數值，且斜率限制器（slew limiter）避免單一迴圈內的指令跳變；
- 放開搖桿後，各模組維持當前角度；需要 X 姿態時，啟用明確的 X-lock 選項；
- 平移與旋轉混合時，經等比縮放後，四個輪速皆維持在設定的最大值以內；
- 單一異常類比取樣會被剔除，連續三次異常取樣則使該模組進入 `FAULT`，並停止整個底盤；
- 編碼器恢復後，需連續三次有效取樣才會重新啟用驅動輸出。第一次有效的恢復取樣會建立新的角度錨點，因此不與過期角度比較。

使用顯示的 `state`、`bad`、`drive` 欄位確認這些狀態轉換。
此為手動感測器測試：Robot Controller 無法以軟體注入類比電壓，因此僅在機器人架空且有人監督時，才可刻意晃動或拔除單一編碼器訊號線。

## 步驟 1：數學與編碼器基本檢查

執行 `Swerve Kinematics Self Test`。

檢查：
- 前進：所有模組角度接近 `0 deg`，速度相等。
- 平移：所有模組角度接近 `+/-90 deg`，速度相等。
- 旋轉：輪子角度圍繞機器人形成旋轉圖樣。
- `angleDifferenceRad(-178, 178)` 應顯示約 `+4 deg`。
- `angleDifferenceRad(178, -178)` 應顯示約 `-4 deg`。

接著執行 `Swerve Encoder Reader`。

檢查：
- 每個模組的狀態變為 `OK`。
- 電壓維持在各編碼器設定的最小／最大範圍內。
- 緩慢跨越 0/360 度時不會產生 FAULT。
- 此讀取程式不輸出任何驅動或轉向指令。

行駛前，先執行 `Swerve Analog Min Max Tuner`，並以手轉動每個模組完整旋轉數圈。將各模組記錄到的 `min` 與 `max` 複製至各自的 `DriveConstants.k...AnalogMinVolts` 與 `k...AnalogMaxVolts` 欄位，然後重新部署。執行期的角度換算獨立使用這四組範圍。

編碼器讀取、方向、齒輪比、偏移量、轉向 PID 與 AutoTune 診斷皆不使用航向（heading）。這些程式刻意以 `SwerveSubsystem(hardwareMap, false)` 建構，因此測試這些模組路徑不需要設定 IMU。`Swerve_TeleOp` 的場地導向駕駛會依 `DriveConstants.kUsePinpoint` 自動選擇陀螺儀：`true` 時優先使用偵測到的 Pinpoint（位置 + 角度），找不到或行進中失效時自動改用 Control Hub IMU；`false` 時只使用 Control Hub IMU。兩者都無法使用時只能 Robot Mode。

## 步驟 2：齒輪比與偏移量校正

執行 `Swerve Gear Ratio 1 Verifier`。

以手將單一模組轉動一整圈實體轉向旋轉。

預期：
- 顯示的差值應接近 `+/-360 deg`。
- 若未接近，停止並先確認機構齒輪比，再進行行駛。

執行 `Swerve Auto Set Offset`。

流程：
- 以實體方式將四個輪子全部對準正前方。
- 按一次 `A` 儲存偏移量。
- 重新啟動 OpMode。
- 確認校正後的角度接近 `0 deg`。

## 步驟 3：轉向 PID

在機器人架空或驅動輪安全卸載的狀態下，執行 `Swerve_TeleOp`。

使用 Panels Graph：
- 比較 `*.angle.currentDeg` 與 `*.angle.targetDeg`。
- 觀察 `*.turn.errorDeg` 與 `*.turn.output`。
- 觀察 `*.state` 與 `*.samples.invalid`。

在 `SwerveTuning` 中調整：
- 提高 `turnP`，直到輪子快速到達目標。
- 若出現震盪，降低 `turnP`。
- 先將 `turnI` 維持在 `0`。
- 僅在 `turnP` 接近理想值後仍有過衝時，才加入小幅 `turnD`。
- 將 `turnInitMaxOutput` 維持在保守值，使初始化對齊動作平緩。

## 步驟 4：行駛方向與場地導向控制

初期維持低速度倍率。

檢查：
- 左搖桿向前推：機器人前進。
- 左搖桿向側邊推：機器人側向平移。
- 右搖桿 X 軸：機器人旋轉。
- 按 `A`：航向重設。
- 按左肩鍵：切換場地導向／機器人導向。
- 停止驅動後按 `B`：重新載入已儲存的偏移量；下一次電壓有效的取樣會成為新的角度錨點，不進行突波剔除。移動中按 `B` 會被忽略。

若動作不正確：
- 若某個輪子驅動方向相反，在 `Constants` 中更改該模組的驅動反向設定。
- 若某個輪子轉向方向相反，更改該模組的 CRServo 反向設定。
- 若角度增加方向與預期相反，更改該模組的類比編碼器反向設定。
- 若所有場地導向動作皆被旋轉或鏡像，先檢查 IMU 方向常數。

## 步驟 5：Pinpoint 定位與自動階段

1. 在 Robot Controller 中，將 GoBilda Pinpoint 裝置設定為 `pinpoint`。
2. 測量 X 軸輪（pod）相對於追蹤點的側向偏移，以及 Y 軸輪相對於追蹤點的前後偏移，並以毫米為單位填入 `Constants.PinpointConstants`。
3. 以手推動機器人，同時執行 `Pinpoint Localization Test`：
    - 向前移動必須使 `+X` 增加；
    - 向左移動必須使 `+Y` 增加；
    - 逆時針旋轉必須使航向增加。
4. 僅在確認機構安裝無誤後，才修正 `kForwardEncoderReversed`、`kStrafeEncoderReversed` 或 `kYawScalar`。
5. 先在機器人架空狀態下以低速使用 `Swerve Pinpoint Path Demo`，待姿態與模組方向皆正確後，再於地面重複測試。

原生路徑類別位於 `pathing/` 之下。路徑可由 `PathSequence.line(...)`、`bezier(...)`、航向插值、速度限制與具名距離事件組合而成。離線編輯器為 `tools/swerve-path-editor/index.html`；其 Java 輸出使用公尺與弧度。