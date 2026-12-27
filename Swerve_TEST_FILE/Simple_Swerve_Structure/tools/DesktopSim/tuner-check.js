// 調參網頁的自我檢查：改過 index.html 的 Metrics、Tune、Steps 之後跑一次，最後印 OK 就是對的
//   node tools/DesktopSim/tuner-check.js
const fs = require('fs'), path = require('path'), assert = require('assert');
const html = fs.readFileSync(path.join(__dirname, '../../TeamCode/src/main/assets/swerve_tuner/index.html'), 'utf8').replace(/\r\n/g, '\n');
const part = name => { const i = html.indexOf(`const ${name} = (() => {`); return html.slice(i, html.indexOf('\n})();', i) + 6); };
const { Metrics, Tune, Steps } = eval(`(() => { ${['Metrics', 'Tune', 'Steps'].map(part).join('\n')}\n return { Metrics, Tune, Steps }; })()`);

// 1. 計算：假的輪子平順轉到目標；extra(第幾步, 秒) = 多加幾度
function overshoot(extra) {
  const rows = [];
  let start = 0, prev = 0;
  Metrics.PID_STEPS.forEach(([target, sec], i) => {
    for (let t = 0; t < sec; t += .02) { const deg = target + (prev - target) * Math.exp(-t / .04) + extra(i, t); rows.push([start + t, target, deg, deg, deg, deg, 0, 0, 0, 0]); }
    start += sec;
    prev = target;
  });
  return Metrics.pid({ params: { steps: Metrics.PID_STEPS }, rows }).FL;
}
const spike = overshoot((i, t) => i === 3 && Math.abs(t - .4) < .005 ? 120 : 0);
assert(spike.overshootDeg < 1 && spike.missed === 0, '編碼器只跳一筆，不能算成衝過頭、沒到位');
assert(overshoot((i, t) => i === 13 && t > .1 && t < .3 ? 20 : 0).overshootDeg > 14, '快速反轉後每次都衝過頭，要看得出來');

// 2. 自動調參
const gains = { kP: .2, kD: .005, kF: .1 }, turn = Steps.STEPS.find(s => s.id === 'turn');
const ctx = { state: { pods: Metrics.PODS.map(name => ({ name, ...gains })), servoFullSpeedPower: .3, constants: {} }, memo: { start: { FL: .07, FR: .07, BL: .07, BR: .07 } }, history: [] };
const make = () => Tune.create(turn.tune.lanes(ctx), turn.tune.size), read = score => Metrics.PODS.map(() => ({ score, ok: true, safe: true }));
const tuner = make(), at = values => tuner.lanes.map(l => l.toX(values));
for (let i = 0; i < 2; i++) { assert(!tuner.open); tuner.next(); tuner.tell(read(500)); }
assert(tuner.open, '量完現在的值，就可以問 Claude');
tuner.force(at({ FL: { kP: .7, kD: .03, kF: .02 } }));
assert.deepEqual(tuner.next().values[0].FL, { kP: .7, kD: .03, kF: .02 }, '人改的數字要原封不動拿去測');
tuner.tell(read(100));
tuner.suggest(at({ FL: { kP: .25 } }));
assert.equal(tuner.next().values[0].FL.kP, .25);
tuner.tell(read(500));
tuner.enough(at({ FL: { kP: .25 } }));
while (tuner.next()) tuner.tell(read(500));
assert.equal(tuner.result()[0].FL.kP, .7, '人改的比較好，就要用人改的');
const again = make();
for (let i = 0; i < 3; i++) { again.next(); again.tell(read(500)); }
assert(again.lanes[0].points.some(p => again.lanes[0].near(p.x, again.lanes[0].toX(again.log[2].values[0]))), '測過的數字再測一次，要算同一組');

// 3. 驅動馬達反轉：送到機器的格式、寫回 Constants 的那一行
assert.deepEqual(Steps.toRequest({ 'driveReversed.FL': false, ksPower: .1 }), { driveReversed: { FL: false }, ksPower: .1 });
const podsNow = Object.fromEntries(Metrics.PODS.map(p => [p, gains])), dir = { FL: true, FR: false, BL: true, BR: false };
const lines = Steps.copyLines({ memo: {}, state: { pods: ctx.state.pods, driveReversed: { ...dir, FL: false }, constants: { pods: podsNow, driveReversed: dir } } }).filter(l => l.changed);
assert.deepEqual(lines.map(l => [l.name, l.value, l.old]), [['kFrontLeftPod 的驅動反轉', 'false', 'true']]);

// 4. 量測類的步驟：量到就能用，不評分；怪的那一筆先丟掉再平均
const step = id => Steps.STEPS.find(s => s.id === id), history = (...list) => ({ ...ctx, history: list.map(measured => ({ extra: { measured } })) });
const push = result => step('breakaway').analyze([{ result: { breakaway: result } }], history({ breakaway: .1 }, { breakaway: .3 }));
assert.equal(push([.11, .12, 0, .12]).memo.breakaway, round3((.115 + .1) / 2), '0 是沒量到，要丟掉；差很多的舊紀錄不能算進平均');
assert(push([.4, .4, .4, .4]).done, '阻力大也是量到了，不能卡住');
assert(!push([0, 0, 0, 0]).done && !push([0, 0, 0, 0]).broken, '完全沒資料才要自動再測');
const brake = Metrics.brakeFit([[50, 50 * .15 + 2500 / 900], [25, 25 * .15 + 625 / 900], [36, 36 * .15 + 1296 / 900], [30, 60]]);
assert(Math.abs(brake.delaySec - .15) < 1e-6 && Math.abs(brake.decel - 450) < .1, '煞車的延遲與減速度要算得回來，滑太遠的那筆不算');
assert(Metrics.brakeFit([[50, 5], [25, 2.5]]).decel <= 1000 && Metrics.brakeFit([[50, 0]]) === null);
const run = (power, speedMps, more) => ({ power, speedMps, power12: Math.abs(power), stillAccel: 0, fault: null, turnDeg: 0, ...more });
const drives = [.2, .4, .6, .8].map(p => run(p, (p - .07) / .43)), slipped = Metrics.driveLine([...drives, run(-.6, .3)]);
assert(Math.abs(slipped.kS - .07) < .002 && Math.abs(slipped.kV - .43) < .002, '打滑的那一次要先丟掉');
assert(Metrics.driveLine(drives.slice(0, 3)), '只有三次能用也要算得出來');
const dash = step('pedroDash').analyze([{ result: { maxSpeedInPerSec: 74.512, coastDecelInPerSec2: 24.651 } }], { ...ctx, history: [], state: { constants: {}, pedroMaxSpeedInPerSec: 65, pedroNaturalDecelInPerSec2: 30 } });
assert.deepEqual(dash.apply.changes, { pedroMaxSpeedInPerSec: 74.5, pedroNaturalDecelInPerSec2: 24.7 }, '送出的位數要跟機器回報的一樣');
function round3(v) { return Math.round(v * 1000) / 1000; }
console.log('OK');
