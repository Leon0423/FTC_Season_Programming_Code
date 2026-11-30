# Pedro Pathing Visualizer（離線版）

Open `index.html` directly in a modern browser.  The editor is self-contained
(`editor.js` is loaded locally) and does not need a web server or network access.

- Drag red endpoints and orange Bézier／Through control points on the field.
- Select Tangent、Reverse Tangent、Constant、Linear、Facing Point 或 Piecewise heading。
- Add named distance events、等待節點、矩形障礙物與機器人 footprint。
- Download the canonical `.pp.json`，或儲存至瀏覽器 `localStorage`；也可以載入舊版 v1（必須帶有可確認的座標描述）。
- 匯出 Pedro Java、Kotlin 與 Points Array；Validation Error 會阻擋程式碼輸出與動畫。
- 使用左右鏡像時，程式會對 field-center canonical 座標做 `Y → -Y`，並反轉 heading 符號。

The editor uses the Pedro-style field-center coordinate convention: `+X` is
forward/right, `+Y` is left/up, and positive heading is counter-clockwise. The
canvas and `.pp.json` use inches/degrees; the legacy Swerve Java preview uses
metres/radians. Through curves use a Catmull–Rom interpolant and share the same
adaptive-Simpson arc-length lookup as Bézier paths. Collision validation samples
the rotated robot rectangle against field bounds and polygon obstacles.

The field preview uses the supplied field image (`field.png`) as the canvas background so
the editor has useful alliance and center landmarks when opened directly from
disk. The timeline supports pause, scrubbing, 0.25x–2x playback speed, and
single-step forward/backward inspection; changing a control point automatically
pauses playback so route editing stays predictable.

This is an offline planning and export tool. Its motion preview is a simplified
distance-at-velocity simulation and should be checked against the real Pedro
Pathing version and robot hardware before a competition run.