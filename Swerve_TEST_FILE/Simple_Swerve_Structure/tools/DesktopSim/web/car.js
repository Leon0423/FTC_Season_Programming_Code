// ! 用到網頁自己的 info（尺寸，來自 /api/info）與 rad()，兩頁都要有
const wrap = deg => ((deg + 180) % 360 + 360) % 360 - 180;
const kPaints = {黃: '#ffce1f', 粉紅: '#ff5c8a', 橘: '#ff8f3d', 綠: '#7ddc3c', 青: '#2fd3f0', 紫: '#a47dff'};

function line(g, points, stroke, width = 2, dash = []) {
  g.beginPath();
  points.forEach(([x, y], i) => i ? g.lineTo(x, y) : g.moveTo(x, y));
  g.strokeStyle = stroke; g.lineWidth = width; g.setLineDash(dash);
  g.stroke();
  g.setLineDash([]);
}
function arrow(g, x, y, dx, dy, stroke, width = 2) {
  const length = Math.hypot(dx, dy);
  if (length < 3) return;
  const ux = dx / length, uy = dy / length, head = Math.min(6, length * 0.6);
  line(g, [[x, y], [x + dx, y + dy]], stroke, width);
  line(g, [[x + dx - head * (ux + uy * 0.7), y + dy - head * (uy - ux * 0.7)], [x + dx, y + dy],
    [x + dx - head * (ux - uy * 0.7), y + dy - head * (uy + ux * 0.7)]], stroke, width);
}

/** 第 pos 顆輪子在車上的位置：[往前, 往右] */
function wheelSpot(pos) {
  return [(pos < 2 ? 1 : -1) * info.wheelBaseIn / 2, (pos % 2 ? 1 : -1) * info.trackIn / 2];
}

/** 砲台瞄準好了沒 */
const turretOff = turret => turret.targetDeg == null ? null : wrap(turret.targetDeg - turret.deg);
const turretReady = turret => turret.targetDeg != null && !turret.blind && Math.abs(turretOff(turret)) <= info.turretReadyDeg;

/** 場地上的車子：車頭有燈光，煞車時車尾亮紅燈 */
function drawCarOnField(g, cx, cy, deg, k, {wheels, turrets, paint, braking}) {
  const half = info.robotLengthIn / 2 * k, wide = info.robotWidthIn / 2 * k;   // 車頭朝 +x：前後、左右各一半
  g.save();
  g.translate(cx, cy);
  g.rotate(-rad(deg));
  const beam = g.createLinearGradient(half, 0, half * 4.2, 0);
  beam.addColorStop(0, '#fff6c855'); beam.addColorStop(1, '#fff6c800');
  g.fillStyle = beam;
  g.beginPath(); g.moveTo(half, -wide * 0.7); g.lineTo(half * 4.2, -wide * 1.9); g.lineTo(half * 4.2, wide * 1.9); g.lineTo(half, wide * 0.7); g.fill();
  g.fillStyle = paint; g.strokeStyle = '#000'; g.lineWidth = 1.5;
  g.beginPath(); g.roundRect(-half, -wide, 2 * half, 2 * wide, 5); g.fill(); g.stroke();
  g.fillStyle = '#fffdf5';
  g.beginPath(); g.roundRect(-half + 3, -wide + 3, 2 * half - 6, 2 * wide - 6, 3); g.fill();
  g.fillStyle = '#fdf0bd'; for (const side of [-1, 1]) g.fillRect(half - 2.5, side * wide * 0.62 - 2.5, 3, 5);
  g.fillStyle = braking ? '#ff2d2d' : '#7a2020'; for (const side of [-1, 1]) g.fillRect(-half - 0.5, side * wide * 0.62 - 3, 3, 6);
  g.fillStyle = '#191919';
  g.beginPath(); g.moveTo(half - 3, 0); g.lineTo(half - 11, -6); g.lineTo(half - 11, 6); g.fill();
  for (const wheel of wheels) {
    const [x, y] = wheelSpot(wheel.pos).map(v => v * k);
    const a = -rad(wheel.deg), size = 2.2 * k;
    line(g, [[x - Math.cos(a) * size, y + -Math.sin(a) * size], [x + Math.cos(a) * size, y + Math.sin(a) * size]], '#191919', 3.5);
    const speed = wheel.mps * 9 * k / 3;
    arrow(g, x, y, Math.cos(a) * speed, Math.sin(a) * speed, '#3d7fd6', 2);
  }
  for (const turret of turrets) drawTurret(g, turret, k);
  g.restore();
}

/** 一座砲台的瞄準線：轉軸 → 球會落下的地方 */
function drawAimLine(g, to, r, turret) {
  const c = Math.cos(rad(r.deg)), s = Math.sin(rad(r.deg));
  if (turret.targetDeg == null || turret.blind) return;   // 讀不到角度就不要畫一條假的線
  const x = r.x + c * turret.x - s * turret.y, y = r.y + s * turret.x + c * turret.y;
  const a = rad(r.deg + turret.deg), far = turret.distCm == null ? 48 : turret.distCm / 2.54;
  const [driftX, driftY] = turret.drift ?? [0, 0], endX = x + Math.cos(a) * far, endY = y + Math.sin(a) * far;
  line(g, [to(x, y), to(endX + driftX, endY + driftY)], turretReady(turret) ? '#38b552' : '#ffce1f', 2, turretReady(turret) ? [] : [6, 5]);
  if (turret.aim?.[0] != null) drawLock(g, to(...turret.aim), turret);
}
/** 瞄準點的鎖定框：差越多框越大，對準了縮到最小變綠 */
function drawLock(g, [x, y], turret) {
  const ready = turretReady(turret), size = 11 + Math.min(24, Math.abs(turretOff(turret)) * 0.5), arm = 5;
  for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
    const cx = x + sx * size, cy = y + sy * size;
    line(g, [[cx - sx * arm, cy], [cx, cy], [cx, cy - sy * arm]], ready ? '#38b552' : '#ffce1f', 2);
  }
}

/** 一座砲台，從上面看 */
function drawTurret(g, turret, k) {
  const ring = 2.5 * k, pinion = 0.9 * k, a = -rad(turret.deg);
  const gear = (size, teeth, fill) => {
    for (let i = 0; i < teeth; i++) { const b = i * 2 * Math.PI / teeth; line(g, [[Math.cos(b) * size * 0.8, Math.sin(b) * size * 0.8], [Math.cos(b) * size, Math.sin(b) * size]], '#232023', 0.3 * k); }
    g.beginPath(); g.arc(0, 0, size * 0.9, 0, 7); g.fillStyle = fill; g.fill(); g.strokeStyle = '#232023'; g.lineWidth = Math.max(1, 0.12 * k); g.stroke();
  };
  g.save();
  g.translate(turret.x * k, -turret.y * k);
  g.save(); g.translate(ring + pinion * 0.8, 0); g.rotate(-a * ring / pinion); gear(pinion, 8, '#cfc4a3'); line(g, [[0, 0], [pinion * 0.7, 0]], '#232023', 0.2 * k); g.restore();
  g.rotate(a);
  gear(ring, 28, '#fff1bd');
  g.strokeStyle = '#232023'; g.lineWidth = Math.max(1, 0.14 * k);
  const box = (x, y, w, h, round, fill) => { g.beginPath(); g.roundRect(x * k, y * k, w * k, h * k, round * k); g.fillStyle = fill; g.fill(); g.stroke(); };
  box(0, -0.75, 4.4, 1.5, 0.2, '#ffce1f');
  box(3.7, -0.95, 0.9, 1.9, 0.2, turretReady(turret) ? '#38b552' : '#232023');
  box(-1.6, -1.35, 3, 2.7, 0.6, '#ffce1f');
  g.beginPath(); g.arc(0, 0, 0.45 * k, 0, 7); g.fillStyle = '#232023'; g.fill();
  g.restore();
}

/** 場地上的一點離開口正中央 goal 多遠 {裡, 左}（in） */
const fromGoal = (goal, [x, y]) => { const sign = goal[0] < 72 ? 1 : -1; return [sign * (x - goal[0]), sign * (y - goal[1])]; };
/** 砲台在開口的哪個方向（rad）：正前方 0、左邊為正 */
function sideOfGoal(goal, r, turret) {
  const c = Math.cos(rad(r.deg)), s = Math.sin(rad(r.deg));
  const [inward, left] = fromGoal(goal, [r.x + c * turret.x - s * turret.y, r.y + s * turret.x + c * turret.y]);
  return Math.atan2(left, -inward);
}
// 3D 籃框：開口寬 20、高 14、深 12 in（手冊圖 9-11）；從上面看前後只有 7 in，所以開口面跟地面夾 60°。座標：往裡、往左、往上（in）
const kGoalTilt = Math.PI / 3, kGoalLow = -2.8, kGoalDepth = 12, kGoalTarget = [0.7, 0, 3.5 * Math.tan(kGoalTilt)];
const goalNormal = [-Math.sin(kGoalTilt), 0, Math.cos(kGoalTilt)];   // 開口朝外的方向
const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
/** 俯視的一點 → 開口面上的那一點 */
const onOpening = ([inward, left]) => [inward, left, (inward - kGoalLow) * Math.tan(kGoalTilt)];
/** 從 side（左右）、lift（上下）看過去（rad）時，籃框的點 → 畫面 */
function goalMap(w, h, side, lift) {
  const far = 70, k = Math.min(w / 32, h / 22), x = w / 2, y = h / 2 - 3 * k;   // 籃框的身體在開口下面
  const eye = [-Math.cos(side) * Math.cos(lift), Math.sin(side) * Math.cos(lift), Math.sin(lift)];   // 從籃框指向眼睛
  const right = [-Math.sin(side), -Math.cos(side), 0], up = cross(eye, right);
  const to3 = p => { const v = p.map((n, i) => n - kGoalTarget[i]), s = far / (far - dot3(v, eye)); return [x + dot3(v, right) * k * s, y - dot3(v, up) * k * s]; };
  return {k, eye, to3, to: p => to3(onOpening(p))};
}
/** 籃框的面：先畫看得到內側的，再畫朝著眼睛的，前後才不會畫反 */
function drawBasket(g, map, opening, paint, back, show = 1) {   // show = 整體透明度
  const front = opening.map(onOpening), rear = front.map(p => p.map((n, i) => n - goalNormal[i] * kGoalDepth));
  const middle = list => [0, 1, 2].map(i => list.reduce((sum, p) => sum + p[i], 0) / list.length), center = middle([...front, ...rear]);
  const eyeAt = map.eye.map((n, i) => kGoalTarget[i] + n * 70);
  const faces = [rear, ...front.map((p, i) => { const j = (i + 1) % front.length; return [p, front[j], rear[j], rear[i]]; })].map(points => {
    let normal = cross(points[1].map((n, i) => n - points[0][i]), points[2].map((n, i) => n - points[0][i])), at = middle(points);
    const size = Math.hypot(...normal), out = Math.sign(dot3(normal, at.map((n, i) => n - center[i]))) || 1;
    normal = normal.map(n => n * out / size);
    return {points, light: 0.5 + 0.5 * normal[2], outside: dot3(normal, eyeAt.map((n, i) => n - at[i])) > 0};
  });
  const trace = points => { g.beginPath(); points.forEach((p, i) => i ? g.lineTo(...map.to3(p)) : g.moveTo(...map.to3(p))); g.closePath(); };
  for (const face of [...faces.filter(f => !f.outside), ...faces.filter(f => f.outside)]) {
    trace(face.points);
    g.fillStyle = back; g.fill();
    g.globalAlpha = show * (face.outside ? 0.45 + 0.4 * face.light : 0.12 + 0.25 * (1 - face.light)); g.fillStyle = paint; g.fill();
    g.globalAlpha = show * 0.7; g.strokeStyle = paint; g.lineWidth = 1.5; g.stroke(); g.globalAlpha = show;
  }
  trace(front); g.strokeStyle = paint; g.lineWidth = 5; g.stroke();
}
/** 從 side（rad）看過去的開口截面積，是正面的幾 %；從背面看是 0 */
const openingPercent = side => Math.round(Math.max(0, Math.cos(side)) * 100);
let previewOnLeft = false;
const aimViews = [];   // 每座砲台一份正在畫的樣子，慢慢追上真正的值，切換時才不會跳
const kPreviewSec = 0.12;
const mixColor = (a, b, k) => `rgb(${a.map((v, i) => Math.round(v + (b[i] - v) * k)).join()})`;
/** 雙砲台各瞄哪一點：跟車上 AimTarget.pickSide() 一樣，第一座先瞄 y 較大的，兩條瞄準線交叉就對調 */
function pairAims(goal, pivots, gap) {
  const left = (a, b, p) => (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) > 0;
  const aims = [[goal[0], goal[1] + gap / 2], [goal[0], goal[1] - gap / 2]], [a, b] = pivots, [aimA, aimB] = aims;
  return left(a, aimA, b) !== left(a, aimA, aimB) && left(b, aimB, a) !== left(b, aimB, aimA) ? aims.reverse() : aims;
}
/**
 * 場地圖上方的小圖：一座砲台一張，雙砲台上下排兩張。從那座砲台看過去的開口、瞄準點、一顆球的大小；車子在畫面左半就放右上，在右半就放左上。
 * 外框：截面積 50% 以上綠、不到就紅。turrets = [{x, y, aim（沒有就是開口中央）, name, slot}]
 * 回傳 true = 還在過渡，要再畫一次
 */
function drawAimPreview(g, [left, top, size], [carX], opening, goal, r, turrets, where = '') {
  if (!opening?.length) return false;
  const w = Math.max(84, Math.min(150, size * (turrets.length > 1 ? 0.2 : 0.24))), h = w * 0.8, high = h + 14, gap = 6, past = (carX - left) / size * 144 - 72;   // 車子過中線多遠（in）
  if (Math.abs(past) > 3) previewOnLeft = past > 0;   // 停在中線附近時不要來回跳
  let moving = false;
  turrets.forEach((turret, row) => {
    const view = aimViews[turret.slot ?? row] ??= {corner: 0, side: null, red: 0, pass: 0, aim: null, at: 0};
    // 1. 追上真正的值；換角落 = 原地淡出、到另一邊淡入
    const now = performance.now(), first = view.side == null;
    const side = sideOfGoal(goal, r, turret), percent = openingPercent(side), spot = fromGoal(goal, turret.aim ?? goal);
    const k = first || matchMedia('(prefers-reduced-motion: reduce)').matches ? 1 : 1 - Math.exp(-Math.min((now - view.at) / 1000, 0.034) / kPreviewSec);
    view.at = now;
    const turn = Math.atan2(Math.sin(side - view.side), Math.cos(side - view.side));
    const want = {corner: previewOnLeft ? 1 : 0, red: goal[1] > 72 ? 1 : 0, pass: percent < 50 ? 0 : 1};
    moving ||= Math.abs(turn) > 0.01;
    view.side = first ? side : view.side + turn * k;
    for (const [key, to] of Object.entries(want)) {
      view[key] += (to - view[key]) * k;
      if (Math.abs(to - view[key]) < 0.01) view[key] = to; else moving = true;
    }
    view.aim = spot.map((v, n) => view.aim && !first ? view.aim[n] + (v - view.aim[n]) * k : v);
    // 2. 畫
    const onLeft = view.corner > 0.5, show = Math.abs(view.corner * 2 - 1), grow = 0.9 + 0.1 * show;
    g.save();
    g.globalAlpha = show;
    g.translate((onLeft ? left + gap : left + size - w - gap) + w * (1 - grow) / 2, top + (onLeft ? 22 : gap) + row * (high + gap) + high * (1 - grow) / 2);   // 22：讓開左上角的座標軸文字
    g.scale(grow, grow);
    g.beginPath(); g.roundRect(0, 0, w, high, 8); g.clip();
    g.fillStyle = '#232023'; g.fill();
    const map = goalMap(w, h, view.side, 0);
    drawBasket(g, map, opening, mixColor([110, 176, 235], [238, 90, 85], view.red), '#232023', show);
    g.setLineDash([]);
    const at = map.to(view.aim);
    g.beginPath(); g.arc(...at, (info.ballIn ?? 3.6) / 2 * map.k, 0, 7); g.fillStyle = '#ffce1f55'; g.fill(); g.strokeStyle = '#fff1bd'; g.lineWidth = 1; g.stroke();
    g.beginPath(); g.arc(...at, 3, 0, 7); g.fillStyle = '#ffce1f'; g.fill(); g.strokeStyle = '#232023'; g.stroke();
    const paint = mixColor([238, 90, 85], [56, 181, 82], view.pass);
    g.beginPath(); g.roundRect(1.5, 1.5, w - 3, high - 3, 6.5); g.strokeStyle = paint; g.lineWidth = 3; g.stroke();
    g.font = '600 11px "Noto Sans TC","Microsoft JhengHei",sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillStyle = paint; g.fillText(`${where}${turret.name ?? ''}截面積 ${percent}%`, w / 2, high - 12, w - 12);
    g.restore();
  });
  return moving;
}
