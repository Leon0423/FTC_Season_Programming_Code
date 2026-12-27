# Swerve 專案說明

FTC SDK 12.0，四輪 swerve。手動、自寫自動、Pedro 自動共用同一組輪子程式。

**第一次看，先開教學**（不用連機器，也不用網路）：

- Android Studio 上方選「DesktopSim」按 ▶，再選「模擬練習」（或點兩下 [`tools/DesktopSim/run.bat`](../../../../../../../../tools/DesktopSim/run.bat)）
- 或直接用瀏覽器打開 [`index.html`](../../../../../assets/swerve_tuner/index.html)

教學和調參步驟在同一頁：首頁往下捲是教學，點開想看的就好。

---

## 1. 資料夾

```text
專案最外層
├─ TeamCode/
│  └─ src/main/
│     ├─ java/org/firstinspires/ftc/teamcode/   ← 你在這裡
│     │  ├─ Swerve_TeleOp          手動
│     │  ├─ Swerve_PathTeleOp      手動（路線修正版）：偏了會自己走回來，按 X 開 / 關，其他按鍵一樣
│     │  ├─ Swerve_PoseAuto        自寫自動
│     │  ├─ Swerve_Autonomous      Pedro 自動
│     │  ├─ Swerve/            底盤
│     │  │  ├─ Constants       平常只改這個檔
│     │  │  ├─ pedro/          Pedro Pathing 的設定
│     │  │  └─ core/           平常不用打開：輪子與底盤的計算
│     │  │     ├─ teleop/      手動的零件
│     │  │     ├─ auto/        自寫自動的零件
│     │  │     └─ tuning/      調參用的 OpMode「Swerve_Tuner」與 Test_1 ~ Test_4
│     │  ├─ subsystem/         進球、飛輪、砲台、瞄準、Limelight（功能表見第 5 節）
│     │  └─ arch/              OpMode 的底層，加新機構看這裡
│     └─ assets/swerve_tuner/  調參網頁與教學（一個檔）
├─ .run/                    Android Studio 執行選單裡的「DesktopSim」
└─ tools/                   電腦端工具，不會裝到車上
   ├─ DesktopSim/           電腦模擬器
   └─ auto_tuner/、pidf_tuner/   較早的 Python 調參工具，留著備用
```

---

## 2. 最常打開的檔

| 想做的事 | 打開 | 看哪裡 |
| --- | --- | --- |
| 改名稱、尺寸、速度、P / D / F | [`Swerve/Constants.java`](Swerve/Constants.java) | 最上面有分區目錄 |
| 改按鍵、掛新機構 | [`Swerve_TeleOp.java`](Swerve_TeleOp.java) | 最上面是按鍵表；`Loop()` 從上往下就是每圈流程 |
| 改自寫自動的路線 | [`Swerve_PoseAuto.java`](Swerve_PoseAuto.java) | `buildPath()` |
| 改 Pedro 自動的路線 | [`Swerve_Autonomous.java`](Swerve_Autonomous.java) | `buildSteps()` |
| 改 Pedro 的數字與路線選項 | [`Swerve/pedro/PedroConstants.java`](Swerve/pedro/PedroConstants.java) | 有 `TODO:` 的那幾行；選項在 3-1-1 |
| 寫一個新機構 | [`arch/op/OpBehavior.java`](arch/op/OpBehavior.java) | 最上面有範例和注意事項 |

---

## 3. 用模擬（不用機器）

第一次用之前：用 Android Studio 打開這個專案，選 Build → Assemble Project 編譯一次。

之後每次：**Android Studio 上方的執行選單（平常寫 TeamCode）選「DesktopSim」，按綠色 ▶**。不想開 Android Studio 時，在檔案總管點兩下 `tools/DesktopSim/run.bat` 也一樣。

要裝程式到車上時，記得把選單換回「TeamCode」。

會一次全部打開，瀏覽器自動開 <http://localhost:8099>，再選要做什麼：

| 選 | 做什麼 |
| --- | --- |
| 模擬練習 | 跟實車一樣的調參網頁，車子是模擬的 |
| 接真的機器 | 見第 4 節 |
| Driver Hub | 選 OpMode，按 INIT / START / STOP，在模擬的車子上跑；網頁上方也有按鈕，會開成可以拖動的小視窗 |
| 遙控模擬器 | 開車、看四個輪子的圖表、放故障；「Driver Hub」分頁可以選 OpMode，按 INIT / START / STOP |
| 自動路徑 | 用滑鼠拖出路線和曲線，按「複製 Java」，貼進 `Swerve_PoseAuto` 取代整個 `buildPath()` |

按紅色 ■（或關掉黑色視窗）就全部停了。改過程式要停掉再開，才會用到新的。

新寫的 OpMode 有 `@TeleOp` 或 `@Autonomous`，就會自動出現在「Driver Hub」分頁。有程式編譯不過時，選單只會列出一部分，看執行視窗的訊息。

選 `Swerve_Tuner` 按 INIT、START 之後，調參網頁的「模擬練習」會改接 Driver Hub 裡的這台車，停掉就換回原本練習用的車。

手把插上 USB，按上面任何一個鍵就能開車；第一支是 gamepad1，第二支是 gamepad2。

模擬器跑的是真正的程式，但有三件事看不到：

1. 機構真的動起來的樣子：按鍵有沒有反應看 OpMode 顯示的文字，畫面上只有底盤會動
2. 接線、名稱、馬達方向的錯
3. 真正的摩擦與伺服反應，所以**練習調出來的數字不要抄進程式**

改完程式，執行選單選「DesktopSim 檢查」按 ▶。最後寫「0 項不通過」再裝到車上。用 Terminal 的話是：

```powershell
powershell -ExecutionPolicy Bypass -File tools\DesktopSim\run.ps1 check
```

---

## 4. 調整（要連機器）

**第一次裝程式**，先做這兩步，還用不到網頁：

- 用 Android Studio 把程式裝進 Control Hub，在 Driver Station 設好 Robot Configuration 的名稱。
- 跑 `Test_1_ServoDirection_Voltage`，確認線沒插錯。詳細做法直接點開 [`index.html`](../../../../../assets/swerve_tuner/index.html) 看前兩步。

**之後每次調整**：

1. 接上機器，選一種。機器人的電池都要開：
   - **USB 線**：電腦接 Control Hub 的 USB-C，電腦照樣用 Wi-Fi 上網。
   - **Wi-Fi**：電腦連機器人的 Wi-Fi，上網改用網路線。車子會開走的測試用這種，才不會扯到線。
2. Driver Station 選 `Swerve_Tuner`，按 INIT，車子不要動，再按 START。
3. Android Studio 上方選「DesktopSim」按 ▶，選「接真的機器」，照順序做。平板直接開 <http://192.168.43.1:8099>。
4. 最後一步會列出要改的行，也會寫是哪個檔。抄回去，重新安裝。大多在 `Constants.java`，Pedro 的在 `PedroConstants.java`，飛輪與砲台的在 `SubsystemConstants.java`。

| 順序 | 內容 | 只用手動 |
| --- | --- | --- |
| 1 | 裝程式、設名稱、開機檢查 | 要做 |
| 2 | 輪子零點、輪子方向、里程計方向、車頭方向（Pinpoint 或 Control Hub IMU） | 要做 |
| 3 | 輪子轉向：先 F，再 P、D | 要做 |
| 4 | 直走與車頭 | 要做 |
| 5 | 自寫自動，或 Pedro | 可以跳過 |
| 6 | 飛輪：量 F → 調 P → 距離與轉速 | 有裝才做 |
| 7 | 砲台：量正中間與兩端 → 量 F、V → 調 P、D → 跟著目標轉 | 有裝才做 |

飛輪、砲台跟底盤互不影響，想先調哪個都可以；Robot Configuration 裡找不到名稱的，網頁會自動跳過。

「距離與轉速」：量 4 個距離，其他距離要轉多快由程式算。

1. 車停好，量砲台中心到目標中心的水平距離，把「距離」拉到一樣（單位 cm）。
2. 按「飛輪開始轉」，拖拉桿改轉速，按「送一顆球」或「按住連射」。
3. 進了就按「進了，記下」。同一個距離找出最低會進、最高會進的轉速，會自動取中間。
4. 照最近、最遠、中間、另一個中間的順序換距離。打開「開底盤」可以直接把車開過去，飛輪可以繼續轉。
5. 把列出來的 `kDistanceInches`、`kRpm` 抄回 `FlywheelConstants`。這兩行已經換算成 in。

曲線是 `RPM = 1000 × d ÷ √(a + b × d + c × d²)`，d 的單位是 cm。最後一項是球帶旋轉（undershoot）或空氣阻力多掉、少掉的部分。

射球時會自動數每顆讓轉速掉多少、多久恢復。幾顆都可以，間隔不用一樣；兩顆隔得比恢復時間短，後一顆會射得比較近。

SERVO 型砲台（目前的設定）沒有 PID，網頁會跳過這一章，改用 OpMode「Test_4_TurretServo」：

1. 十字鍵轉砲台，正前方按 Y、最左端按 X、最右端按 B；兩端要在碰到機構、扯到線之前就停。
2. 按 A 三次，量從右端轉到左端要幾秒。
3. 用量角器量兩端的角度（左正右負），跟畫面最下面那一行一起抄回 `TurretConstants` 5-2。

CR 型砲台要先做「量正中間與兩端」，後面的測試才能開始：

1. 用手把砲台拉到正前方，按「記正中間」。
2. 轉到其中一端，按「記這一端」；再轉到另一端記一次。用手拉，或按 ±3°、±15° 的按鈕慢慢轉都可以，先量哪一端也都可以。
3. 程式算出哪一端是最小、哪一端是最大。之後的測試與比賽的 `Turret` 都只在這兩端之間轉。
4. 抄回 `TurretConstants` 的 `kEncoderOffsetDeg`、`kMinAngleDeg`、`kMaxAngleDeg`。拆裝過砲台或編碼器就要重量。

按「開始自動調」會自己換數字、自己重測，最後留下最快又穩的一組。輪子的「調 P、D」約 100 輪、15 分鐘；砲台約 50 輪、飛輪約 25 輪，只有機構會動；其他約 25 輪，車子會一直來回動。

中途要換電池、讓路，按空白鍵或中間的「暫停」：測過的都留著，按「繼續」用同樣的數字重跑那一輪。暫停時可以搜尋、開設定、去別的步驟檢查輪子，再按「回去繼續」；要先結束這個測試，才能開始別的測試或改參數。右上角紅色的 `STOP` 是整個結束。網頁不能關、不能重新整理，不然還是要從頭跑。

右下角「問 AI」可以邊測邊問，選 Claude 或 Codex。它在你的電腦上執行，用你電腦裡已經設定好的帳號或金鑰，而且電腦要能上網。

- 每則回答上面會寫是誰回的、用哪個模型。
- 按「連線」看有沒有連上；沒連上的話，那裡會寫要怎麼做。
- 按「聊天紀錄」把現在的聊天收起來、翻以前的；按「＋ 新對話」重新開始。紀錄只存在這台電腦的瀏覽器裡。

第一次確認輪子方向要把車架高；量 F、調 P 和 D 要放回地墊。旁邊要有人拿著 Driver Station，隨時能按 STOP。

---

## 5. 加新機構

1. 在 `teamcode` 底下新增一個檔，`extends OpBehavior`。
2. 在 `Swerve_TeleOp` 的 `Init()` 加 `RegisterBehavior(new 你的機構());`。名稱變成紅字時，按 Alt+Enter 加上 `import`。
3. 自動也要用的話，在自動的 `Init()` 也加一次。

| 不要 | 改成 |
| --- | --- |
| `sleep()`、`while` 等待 | 用 `StateMachine` |
| 再建立一個 `SwerveSubsystem` | 從 OpMode 傳進來 |
| 用 `gamepad1`（按鍵幾乎都用掉了） | 用 `gamepad2` |
| 自己呼叫 `clearBulkCache()` | 不用做，`OpObject` 每圈會清 |
| `telemetry.addLine()` | `Debug.Log("名稱", 數值)` |

### 已經寫好的機構（`subsystem/`）

**手動已經全部掛上**（`Limelight` 除外），按 START 後飛輪、滾輪就會轉。自動還沒掛，寫法在 [`SubsystemConstants.java`](subsystem/SubsystemConstants.java) 最上面，名稱與數字也在同一個檔。

| 機構 | 功能 | 每圈做什麼 | 要接的硬體 | 第一次跑之前 |
| --- | --- | --- | --- | --- |
| `Intake` | 吸球、送球 | 模式有變才寫兩顆馬達的功率 | 馬達 `intake 1`、`intake 2` | 確認方向：吸球時兩顆都是正轉，射球時 `intake 2` 要反過來把球送進飛輪 |
| `Flywheel` | 飛輪轉速 | 算目標轉速，交給馬達內建 PIDF；停止時斷電滑行 | 馬達 `shooter`（要接編碼器線） | 確認方向，用調參網頁的「飛輪」那一章調；目標座標沒填時用固定的 `kNoTargetRpm`，填了才依距離查表 |
| `AimTarget` | 算目標距離與每座砲台的角度 | 讀底盤位置與速度，照各座砲台的 offset 算角度、角度變化速度；位置不能相信時沒有結果 | 無 | 填 `kBlueTargetXInches`、`kBlueTargetYInches` 與起點，座標跟模擬器一樣（原點在場地角落，0 ~ 144 in）；要第一個掛 |
| `Turret` | 一座砲台轉向；雙砲台就 new 兩座 | SERVO：角度 → 三個量測點內插成 position；CR：讀編碼器 → 檢查卡住 → PD 加速度前饋。都只在兩端極限之間轉 | 伺服 `turn`；CR 型另外要類比 `turnEncoder` | 在 `TurretConstants` 用 `kType` 選 SERVO / CR、用 `kTurrets` 選單 / 雙砲台。SERVO 用「Test_4_TurretServo」量，沒量之前不會動；CR 用調參網頁的「砲台」那一章，編碼器要跟砲台 1:1，兩端沒量之前會走最短方向、一直轉 |
| `Limelight` | 相機的左右、上下偏角 | 背景抓影像，要用時拿最新一筆 | Limelight 3A `limelight` | 確認紅藍 pipeline；目前沒有機構在用它 |

全部接上會多 3 顆馬達，Control Hub 的 4 個馬達埠已經給底盤，所以需要 Expansion Hub。

---

## 6. 搬到別的專案

| 複製 | 說明 |
| --- | --- |
| `teamcode/Swerve/`、`teamcode/arch/` | 整個資料夾。套件名稱不要改 |
| `teamcode/Swerve_*.java`、`teamcode/subsystem/` | 四個比賽 OpMode 與機構（手動與調參都會用到），放在 `Swerve/` 旁邊 |
| `TeamCode/src/main/assets/swerve_tuner/` | 調參網頁與教學，只有 `index.html` 一個檔 |
| `build.dependencies.gradle` 的幾行 | `mavenCentral`、`repo.dairy.foundation`、`mymaven.bylazar.com` 三個來源，`pedropathing`、`fullpanels` 兩行。dairy 是 Panels 要用的，不能省 |
| `tools/DesktopSim/`、`.run/` | 想用模擬才要帶，兩樣要一起，位置不要變。`.run` 放在專案最外層，Android Studio 的執行選單才會出現 |

輪子零點存在 Control Hub 裡，換一台就要重存。旁邊有 `TODO:` 的數字，換車子都要重新確認。

---

## 7. 單位

- 角度：給人抄的用 deg（名稱結尾 `Deg`），程式裡計算用 rad（結尾 `Rad`）。
- 長度：看名稱結尾，`Meters` 是公尺、`Inches` 是英寸、`Mm` 是公釐。路線的點用 in。
- 方向：+x 往前，+y 往左，逆時針為正。
