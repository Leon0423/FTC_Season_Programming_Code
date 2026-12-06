# CLAUDE.md

## 回覆語言

- 一律用**繁體中文**回覆與解釋。
- 程式碼註解也用繁體中文。

## 回覆格式

- 解釋內容要**一區一區**整理，不要東寫西寫。
- 優先用表格或編號分區，每區只講一件事。

## 程式平台

- 這是 **FTC** 專案（FTC SDK 12.0），不是 FRC。
- 不要使用 WPILib 的 API（`SmartDashboard`、`RobotController`、`SwerveModuleState`、`Rotation2d`、`PIDController` 等）。
- 硬體用 `HardwareMap` 加名稱字串取得，名稱要跟 Robot Configuration 一致。
- 要顯示資料用 `Telemetry`，不要用 SmartDashboard。
- 從 FRC 範例移植時，要換成 FTC 對應的寫法，例如：

| FRC | FTC |
|---|---|
| `setInverted` | `setDirection` |
| `set()` | `setPower()` |
| `getVoltage5V()` | `getMaxVoltage()`（3.3V） |

## 程式碼結構

- 類別內容要**分區排列**，每區用分隔線加編號標題：

```java
// =====================================================================
// 1. 欄位：硬體
// =====================================================================
```

- 類別最上方的註解要列出**分區目錄**。
- 較長的方法內部用 `// 6-1`、`// 6-2` 這種子編號標出步驟。
- 重複的程式碼抽成共用方法（例如 `resetTurnPID()`）。
- 建議的分區順序：
  1. 欄位
  2. 建構子
  3. 感測器讀取
  4. 控制輸出
  5. Telemetry
  6. 內部計算
  7. 工具方法
  8. 內部類別

## 編譯檢查

- 修改程式後用 Android Studio 內建的 JDK 編譯，確認可以通過：

```bash
JAVA_HOME="C:/Program Files/Android/Android Studio/jbr" ./gradlew :TeamCode:compileDebugJavaWithJavac --offline -q
```

- 這個指令要在各子專案的資料夾裡執行，例如 `Swerve_TEST_FILE/Simple_Swerve_Structure`。
