# Simple_Swerve_Structure

## 目標

- 手動反應快、loop 時間低、轉向伺服盡快到位，速度上限留給我調。
- 自動同時支援 Pedro Pathing 與自製演算法。
- 優化模擬器的UI、UX使用體驗

## 調參

- deadband、濾波等小參數直接寫死，不做成可調項目。
- 可調的 PID 與路徑要能在調參網頁畫圖、比較、調整。

## 結構

- **`teamcode/arch/` 整個資料夾不能動**：程式、註解、檔案都不可以修改、刪除或重構，沒人用到的也要保留；真的需要改時先問我。
- 檔案數要少，新功能寫進既有檔案。
- 之後會加其他機構，不要把 Swerve 封裝死。

## 做事方式

- 搖桿正負號這類小事，查程式碼自己決定，不用問我。
- 射球只信實車數據，不用模擬成功率下結論。

## 驗證

- 改完 Swerve 要跑模擬器檢查（非重大更改檔案結構無須檢查）。
- 模擬器只有 `tools/DesktopSim` 這一份，不要複製到 TeamCode。
- 當最初的目的接近完成時，可以開始做重構，並提醒我該換session

## Skill 主動使用

使用者提到下列事情時，**不用等指名**，先呼叫對應的 Skill 再動手。小問答或一行修改不用。

### 1. 網頁與介面（調參網頁、模擬器 UI/UX）

| 提到的事                   | Skill                             |
| -------------------------- | --------------------------------- |
| 設計、改版、美化、檢查介面 | `impeccable:impeccable`           |
| 從零做新頁面、要定視覺風格 | `frontend-design:frontend-design` |
| 畫圖表、曲線、儀表板       | `dataviz`                         |

### 2. 程式設計

| 提到的事               | Skill                                                                           |
| ---------------------- | ------------------------------------------------------------------------------- |
| 寫、改、重構程式       | `ponytail:ponytail`                                                             |
| 改完 Swerve 程式要驗證 | `swerve-edit-verify:swerve-edit-verify`（依子專案規則，非重大的檔案結構更改免） |
| 有錯誤、行為不對       | `engineering:debug`                                                             |
| 審查這次的修改         | `ponytail:ponytail-review`                                                      |
| 測試要怎麼做           | `engineering:testing-strategy`                                                  |
| 實際啟動程式、截圖確認 | `run`                                                                           |

### 3. 整體專案設計

| 提到的事                   | Skill                       |
| -------------------------- | --------------------------- |
| 新功能或新機構的架構規劃   | `engineering:system-design` |
| 兩種做法要選一個、記錄決定 | `engineering:architecture`  |
| 整理、重構的優先順序       | `engineering:tech-debt`     |
| 整個專案健檢、找可刪的東西 | `ponytail:ponytail-audit`   |

### 4. 文件與文字

| 提到的事                 | Skill                       |
| ------------------------ | --------------------------- |
| 寫 README、操作說明      | `engineering:documentation` |
| 潤稿、去 AI 味、介面文案 | `speak-human-tw`            |
