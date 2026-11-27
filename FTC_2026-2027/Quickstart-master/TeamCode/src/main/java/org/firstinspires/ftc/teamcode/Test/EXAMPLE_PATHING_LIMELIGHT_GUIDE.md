# Pedro Pathing + Pinpoint + Limelight 範例

本資料夾新增兩個可直接放進 Driver Station 的範例：

- `PedroPinpointAutoExample.java`：四輪麥輪、goBILDA Pinpoint、Pedro Pathing 3.x。
- `LimelightDetectorExample.java`：Limelight3A 的 detector pipeline 讀取與最佳目標選擇。

## 先確認硬體名稱

Pedro 範例使用下列 HardwareMap 名稱，必須和 Robot Configuration 完全相同：

| 硬體 | 預設名稱 |
|---|---|
| 左前馬達 | `frontLeft` |
| 右前馬達 | `frontRight` |
| 左後馬達 | `backLeft` |
| 右後馬達 | `backRight` |
| goBILDA Pinpoint | `pinpoint` |
| Limelight3A | `limelight` |

如果你的設定不同，直接修改兩個 Java 檔案最上方的常數。

## Pedro 範例怎麼跑

`runOpMode()` 先建立三個物件：

1. `Mecanum`：把四顆馬達和方向設定交給 Pedro。
2. `PinpointLocalizer`：由 Pinpoint 提供目前的 `(x, y, heading)`。
3. `Foresight`：根據路徑誤差計算麥輪的前進、側移、旋轉功率。

`curve(...)` 與 `line(...)` 是 Pedro 3.x 的路徑 API。範例先走一段 Bézier 曲線，再走到停車點；`follower.update()` 必須在迴圈中持續呼叫，否則 follower 不會更新馬達輸出。

## 上場前一定要調的項目

- `START` 和路徑座標：單位是英寸，heading 是弧度。
- `xPodOffset`、`yPodOffset`：目前是 `0.0` 佔位值，請用專案已有的 `PinpointTuner` 取得實際數值。
- `xPodDirection`、`yPodDirection`：讓機器人向前、向右移動時，Pinpoint 的座標增加方向正確。
- 四顆馬達的 `FORWARD/REVERSE`：先把機器架起來測試，確認機器人前進時四輪方向正確。
- `Foresight` 的速度、減速度和控制器：目前是保守的起始值，不是這台機器的校正結果。完成 Pedro 的 Foresight tuner 後替換 `createExampleForesight()` 內的數值。

第一次測試時，先把機器架離地面，再用低速、短距離路徑確認方向和 Pinpoint 讀值。

## Limelight 範例怎麼改

`PIPELINE_INDEX` 要改成 Limelight Web UI 的 pipeline 編號；`TARGET_CLASS` 要完全等於模型回傳的 class label。程式會列出所有 detector 結果，並在相同 class 中選擇面積最大的目標，輸出：

- `getTargetXDegrees()`：水平偏角 `tx`
- `getTargetYDegrees()`：垂直偏角 `ty`
- `getTargetArea()`：影像面積比例

這個範例先只做辨識與 telemetry，不會自行把相機角度換算成場地座標。要把辨識結果交給 Pedro，還需要提供相機安裝高度、俯仰角、鏡頭中心偏移，以及你使用的場地座標原點；資料齊全後可以在 `bestTarget` 產生一個 `Pose`，再呼叫 `follower.follow(...)`。

## 依賴版本

目前專案已經使用：

- `com.pedropathing:core:3.0.2`
- `com.pedropathing:revhub:3.0.2`
- FTC SDK `12.0.0`

因此範例使用的是目前專案的 `Follower(Localizer, Drivetrain, Algorithm)` API，而不是貼上文字中較舊的 `new Follower(hardwareMap, FConstants.class, LConstants.class)` 寫法。貼上的 `Weaver`/`marrow` 依賴目前沒有出現在這個 Quickstart 專案，所以這版先以 Pedro 原生路徑 API 完成可編譯範例。
