// Synthetic input only. Run directly with Node 24 or via verify.mjs.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { analyzeLog } from './serial_log.mjs';
import { checkTiming } from './check_timing.mjs';

const file = resolve(import.meta.dirname, 'fixtures/bench-startup.txt');
const sample = readFileSync(file, 'utf8').trim();
const inspect = log => analyzeLog(log, { inspect: true });
const lines = sample.split(/\r?\n/);
const board = lines.find(l => l.startsWith('[BOARD]'));
const [first, last] = lines.filter(l => l.startsWith('[TIMING]'));
const status = lines.at(-1);
const startup = inspect(lines.map(l => `12:34:56.000 > \x1b[32m${l}\x1b[0m`).join('\r\n'));
assert.equal(startup.failed, false);
assert.deepEqual(startup.issues.map(i => [i.line, i.code, i.severity]), [[8, 'ble', 'warning']]);
assert.deepEqual(startup.bias, [0.0002, -0.0003, 0.0001]);
assert.equal(startup.init.length, 3);
assert.equal(startup.stat.states.LOCKED, 2);
assert.equal(startup.stat.ranges.vbat.minLine, 11);
assert.equal(startup.stat.ranges.pitch.min, -0.1);
assert.equal(startup.timing.peakLines.exec_max_us, 8);
assert.equal(startup.timing.ticks, 800);
assert.equal(startup.timing.received, 64);
assert.equal(startup.timing.hz, 400);
assert.equal(inspect(board.replace('RGB=38 IMU_CW=90', 'RGB=48 IMU_CW=0')).failed, false);
const wrongPins = inspect(board.replace('1,2,6,4', '1,2,3,4').replace('SDA=8', 'SDA=9'));
assert.match(wrongPins.issues[0].message, /M3=3.*6.*SDA=9.*8/);
assert.equal(inspect(sample.replace('rx=0/0', 'rx=0/7').replace('rx=64/0', 'rx=64/9')).stat.newRxErrors, 2);
assert.equal(inspect(status.replace('cal=0', 'cal=1')).stat.calibrating, 1);
assert.equal(inspect(status.replace('st=0', 'st=1')).stat.states.ARMED, 1);
assert.equal(inspect(status.replace('3.95V', '3.49V')).issues[0].code, 'vbat');
assert.equal(inspect(status.replace('3.95V', '3.50V')).issues.length, 0);

const bad = [
  ['noise only', 'empty'],
  [board.replace('1,2,6,4', '1,2,3,4'), 'board'],
  [sample.replace('X=0.0002', 'X=nan'), 'bias'],
  [sample.replace('rx=64/0', 'rx=65/0'), 'snapshot'],
  [sample.replace('781us', '901us'), 'snapshot'],
  [status.replace('st=0', 'st=2'), 'LOWBAT_WARN'],
  [status.replace('st=0', 'st=3'), 'LOWBAT_LAND'],
  [status.replace('st=0', 'st=4'), 'FAILSAFE'],
  [status.replace('st=0', 'st=5'), 'stat'],
  [status.replace('3.95V', 'nanV'), 'stat'],
  [status.slice(0, -1), 'stat'],
  [last + ' ble=1', 'timing'],
  [last.replace('rx_ok=64', 'rx_ok=4294967296'), 'timing'],
  [last + '\n' + last, 'gap'],
  [last + '\n' + last.replace('window=2', 'window=3').replace('uptime_ms=4510', 'uptime_ms=6510')
    .replace('rx_ok=64', 'rx_ok=1'), 'rxReset'],
  [sample + '\n' + sample, 'boot'],
];
for (const [log, code] of bad) {
  const result = inspect(log);
  assert.ok(result.failed && result.issues.some(i => i.code === code && i.severity === 'error'), code);
}
assert.equal(inspect(sample + '\n' + first).timing.hz, null);
const initError = '[INIT] ERROR: MPU6050 probe failed! Motors locked.';
const faults = inspect([initError, first.replace('imu_errors=0', 'imu_errors=12'),
  '[ERR] MPU6050 disconnected/fault on I2C (GPIO8 SDA / GPIO9 SCL)!',
  last.replace('imu_errors=0', 'imu_errors=3')].join('\n'));
assert.deepEqual(faults.issues.filter(i => i.severity === 'error').map(i => i.line), [1, 2, 3, 4]);
assert.equal(faults.timing.faults.imu_errors, 15);

// Real field order, simultaneous uint32 wraps, exactly ten minutes.
const recording = Array.from({ length: 301 }, (_, i) => last
  .replace('window=2', 'window=' + ((0xffffffff + i) >>> 0))
  .replace('uptime_ms=4510', 'uptime_ms=' + ((0xffffff00 + 2000 * i) >>> 0))
  .replace('rx_ok=64', 'rx_ok=' + ((0x100000000 - 100 + i * 100) >>> 0))).join('\n');
assert.equal(checkTiming(recording).hz, 400);
assert.throws(() => checkTiming(initError + '\n' + recording), /line 1.*probe failed/);
const finalStatus = status.replace('rx=64/0', 'rx=29900/0');
assert.equal(checkTiming(recording + '\n' + finalStatus).hz, 400);
assert.throws(() => checkTiming(recording + '\n' + finalStatus.replace('st=0', 'st=4')), /FAILSAFE/);

function cli(expected, ...args) {
  const result = spawnSync(process.execPath, [resolve(import.meta.dirname, 'check_timing.mjs'), ...args],
    { encoding: 'utf8' });
  assert.equal(result.status, expected, result.stderr || result.stdout);
  return result.stdout;
}
assert.doesNotMatch(cli(0, '--inspect', file), /\[PASS\]/);
assert.equal(JSON.parse(cli(0, file, '--inspect', '--json')).mode, 'inspect');
const strict = JSON.parse(cli(1, '--json', file));
assert.ok(strict.failed && strict.issues.some(i => i.code === 'short'));
cli(2, '--typo', file);
cli(2, file + '.missing');
console.log('[PASS] serial startup, snapshots, faults, counter wrap and CLI exit codes');
