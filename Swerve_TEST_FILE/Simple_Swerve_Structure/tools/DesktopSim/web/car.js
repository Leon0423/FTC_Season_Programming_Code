// ! 用到網頁自己的 info（尺寸，來自 /api/info）與 rad()，兩頁都要有
const wrap = deg => ((deg + 180) % 360 + 360) % 360 - 180;
const kPaints = {黃: '#ffc400', 藍: '#257de0', 紅: '#d9363b', 綠: '#12905a'};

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
  g.fillStyle = '#ffe58a'; for (const side of [-1, 1]) g.fillRect(half - 2.5, side * wide * 0.62 - 2.5, 3, 5);
  g.fillStyle = braking ? '#ff2d2d' : '#7a2020'; for (const side of [-1, 1]) g.fillRect(-half - 0.5, side * wide * 0.62 - 3, 3, 6);
  g.fillStyle = '#191919';
  g.beginPath(); g.moveTo(half - 3, 0); g.lineTo(half - 11, -6); g.lineTo(half - 11, 6); g.fill();
  for (const wheel of wheels) {
    const [x, y] = wheelSpot(wheel.pos).map(v => v * k);
    const a = -rad(wheel.deg), size = 2.2 * k;
    line(g, [[x - Math.cos(a) * size, y + -Math.sin(a) * size], [x + Math.cos(a) * size, y + Math.sin(a) * size]], '#191919', 3.5);
    const speed = wheel.mps * 9 * k / 3;
    arrow(g, x, y, Math.cos(a) * speed, Math.sin(a) * speed, '#1666c0', 2);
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
  line(g, [to(x, y), to(endX + driftX, endY + driftY)], turretReady(turret) ? '#5fe07a' : '#ffce1f', 2, turretReady(turret) ? [] : [6, 5]);
}

/** 一座砲台，從上面看 */
function drawTurret(g, turret, k) {
  const ring = 2.5 * k, pinion = 0.9 * k, a = -rad(turret.deg);
  const gear = (size, teeth, fill) => {
    for (let i = 0; i < teeth; i++) { const b = i * 2 * Math.PI / teeth; line(g, [[Math.cos(b) * size * 0.8, Math.sin(b) * size * 0.8], [Math.cos(b) * size, Math.sin(b) * size]], '#1d1808', 0.3 * k); }
    g.beginPath(); g.arc(0, 0, size * 0.9, 0, 7); g.fillStyle = fill; g.fill(); g.strokeStyle = '#1d1808'; g.lineWidth = Math.max(1, 0.12 * k); g.stroke();
  };
  g.save();
  g.translate(turret.x * k, -turret.y * k);
  g.save(); g.translate(ring + pinion * 0.8, 0); g.rotate(-a * ring / pinion); gear(pinion, 8, '#cfc4a3'); line(g, [[0, 0], [pinion * 0.7, 0]], '#1d1808', 0.2 * k); g.restore();
  g.rotate(a);
  gear(ring, 28, '#fff3c0');
  g.strokeStyle = '#1d1808'; g.lineWidth = Math.max(1, 0.14 * k);
  const box = (x, y, w, h, round, fill) => { g.beginPath(); g.roundRect(x * k, y * k, w * k, h * k, round * k); g.fillStyle = fill; g.fill(); g.stroke(); };
  box(0, -0.75, 4.4, 1.5, 0.2, '#ffc400');
  box(3.7, -0.95, 0.9, 1.9, 0.2, turretReady(turret) ? '#38b552' : '#1d1808');
  box(-1.6, -1.35, 3, 2.7, 0.6, '#ffc400');
  g.beginPath(); g.arc(0, 0, 0.45 * k, 0, 7); g.fillStyle = '#1d1808'; g.fill();
  g.restore();
}
