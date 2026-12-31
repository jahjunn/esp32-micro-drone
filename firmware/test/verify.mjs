// Local and CI host tests. No board or npm packages required.
import assert from 'node:assert/strict';
import { mkdirSync, readdirSync } from 'node:fs';
import { execFileSync } from 'node:child_process';
import { resolve } from 'node:path';
import * as simLimits from '../../controller/src/flight_logic.ts';
import * as protocol from '../../controller/src/protocol.ts';
import { checkTiming } from './check_timing.mjs';

const { encodeControlFrame, readLocalControlFrame, decodeTelemetryFrame, FlightState,
  UAV_BLE_DEVICE_NAME, UAV_BLE_SERVICE_UUID, UAV_BLE_CHAR_CTRL_UUID, UAV_BLE_CHAR_TELEM_UUID,
} = protocol;
const { buildControlInput, QuadSimulator } = simLimits;
const dir = import.meta.dirname;
const output = resolve(dir, 'output');
mkdirSync(output, { recursive: true });
function compile(name, sources, cpp = false) {
  const binary = resolve(output, name + (process.platform === 'win32' ? '.exe' : ''));
  execFileSync(cpp ? 'g++' : 'gcc', [
    cpp ? '-std=c++11' : '-std=c11', process.argv.includes('--debug') ? '-O0' : '-O2',
    '-Wall', '-Wextra', '-Werror=return-type', ...sources, '-lm', '-o', binary,
  ], { cwd: dir, stdio: 'inherit' });
  return binary;
}
const tests = readdirSync(dir).filter(name => /^test_.*\.c$/.test(name));
assert.ok(tests.length);
for (const source of tests) {
  execFileSync(compile(source.slice(0, -2), [source]), { stdio: 'inherit' });
}
for (const [name, flags] of [['default', []], ['forward', ['-DMPU6050_MOUNT_CW_DEG=0']]]) {
  execFileSync(compile('test_drivers_' + name, ['-Ihost', ...flags, 'test_drivers.cpp',
    '../src/drivers/mpu6050.cpp', '../src/drivers/motor_out.cpp', '../src/drivers/vbat.cpp',
    '../src/drivers/qmc5883p.cpp',
  ], true), { stdio: 'inherit' });
}

// One real 13-byte frame per 8 firmware ticks. Hold the synthetic IMU level.
const cases = [];
const sim = new QuadSimulator();
function add(overrides = {}, mv = 3950, higher = [], lower = []) {
  const input = buildControlInput({
    throttle: 0, yawRight: 0, rollRight: 0, pitchForward: 0, ...overrides,
  }, { armed: true, kill: false, halfRate: false, rollTrimDeg: 0, pitchTrimDeg: 0, ...overrides });
  const frame = encodeControlFrame(input, cases.length & 255);
  sim.vbatV = mv / 1000;
  const expected = sim.step(readLocalControlFrame(frame), true);
  cases.push({ line: mv + ' ' + Buffer.from(frame).toString('hex'), expected, higher, lower });
}
add({ armed: false });
add({ throttle: 0.6 }); // denied arm, lowering throttle must not revive it
add();
for (let i = 0; i < 40; ++i) {
  add({ armed: false });
  add();
  const pilot = { throttle: 0.5, halfRate: !!(i % 2) };
  add({ ...pilot, pitchForward: 1 }, 3950, [1, 2], [0, 3]);
  add({ ...pilot, rollRight: 1 }, 3950, [2, 3], [0, 1]);
  add({ ...pilot, yawRight: 1 }, 3950, [0, 2], [1, 3]);
  add({ kill: true, throttle: 1 });
  add();
}
for (const mv of [3400, 3200, 3950]) {
  for (let i = 0; i < 40; ++i) add({ throttle: 0.6 }, mv);
}
add({ armed: false });
add();
for (const mv of [6000, 3950]) {
  for (let i = 0; i < 15; ++i) add({ throttle: 0.5 }, mv);
}
// Filter crosses 3.50 V within the 8 ticks. Only the first tick may accept ARM.
for (let i = 0; i < 40; ++i) add({ armed: false }, 3450);
add();
assert.equal(sim.state, FlightState.LOCKED, 'voltage recovery cannot revive denied ARM within a frame');
add();
assert.equal(sim.state, FlightState.LOCKED);
add({ armed: false });
add();
assert.equal(sim.state, FlightState.ARMED);
// Hold the last command through a gap. Compare at tick 7 (17.5 ms, truncated to ms).
const held = { throttle: 0.5, roll: 0, pitch: 0, yaw: 0, armed: true, kill: false, halfRate: false };
add({ throttle: held.throttle });
for (let missed = 1; missed <= 26; ++missed) {
  const expected = sim.step(held, true, 20 * missed + 17);
  assert.equal(expected.state, missed < 25 ? FlightState.ARMED : FlightState.FAILSAFE);
  cases.push({ line: '3950 -' + (cases.length & 255), expected, higher: [], lower: [] });
}
add({ armed: false });
add();
const live = process.argv.includes('--live');
if (live) console.log('桌面实时演练 · 400 Hz 合成输入，包含开机校准，不连接硬件');
const replay = compile('replay', [...(live ? ['-DHOST_PACED'] : []), 'host/replay.c']);
const limits = execFileSync(replay, ['--limits'], { encoding: 'utf8' }).trim().split(/\r?\n/);
assert.equal(new Set(limits.map(line => line.split(' ')[0])).size, 17, 'incomplete firmware settings dump');
const mirrored = {
  ...simLimits, ...protocol,
  PROTOCOL_MAX_TILT_DEG: simLimits.CTRL_TILT_STANDARD_DEG,
  PROTOCOL_MAX_YAW_RATE_DPS: simLimits.CTRL_YAW_RATE_DPS,
  CTRL_LOOP_HZ: simLimits.SIM_LOOP_HZ * simLimits.SIM_TICKS_PER_STEP,
  SAFETY_TILT_GRACE_TICKS: simLimits.SIM_TILT_GRACE_TICKS * simLimits.SIM_TICKS_PER_STEP,
};
for (const line of limits) {
  const [key, value] = line.split(' ');
  const expected = mirrored[key];
  assert.ok(Number.isFinite(expected), 'missing simulator value for ' + key);
  // Firmware tilt angles use float arithmetic, JS uses double precision.
  const actual = Math.fround(Number(value));
  const matches = key.endsWith('_RAD') ? Math.abs(actual - expected) < 1e-6 : actual === Math.fround(expected);
  assert.ok(matches, `${key}: firmware=${actual}, ground station=${expected}`);
}
console.log(`[PASS] ${limits.length} firmware and simulator settings match`);
const ids = execFileSync(replay, ['--ble-ids'], { encoding: 'utf8' }).trim().split(' ');
assert.deepEqual(ids, [UAV_BLE_DEVICE_NAME, UAV_BLE_SERVICE_UUID, UAV_BLE_CHAR_CTRL_UUID, UAV_BLE_CHAR_TELEM_UUID],
  'BLE device name, service and characteristic UUIDs must match the firmware');
const lines = execFileSync(replay, {
  input: cases.map(c => c.line).join('\n') + '\n', encoding: 'utf8',
}).trim().split(/\r?\n/);
assert.equal(lines.length, cases.length);
const states = new Set();
lines.forEach((hex, index) => {
  const telemetry = decodeTelemetryFrame(Buffer.from(hex, 'hex'));
  const { expected, higher, lower } = cases[index];
  const context = 'frame ' + index;
  assert.ok(telemetry, context);
  assert.equal(telemetry.seq, index & 255, context);
  assert.equal(telemetry.state, expected.state, context);
  states.add(telemetry.state);
  assert.ok(Math.abs(telemetry.vbatV - expected.vbatV) < 0.001, context);
  const motors = telemetry.motorPct;
  if (higher.length) {
    for (const a of higher) for (const b of lower) {
      assert.ok(motors[a] > motors[b], context);
      assert.ok(expected.motors[a] > expected.motors[b], 'simulator ' + context);
    }
  } else {
    assert.deepEqual(motors, expected.motors.map(m => Math.round(m * 100)), context);
  }
});
for (const state of Object.values(FlightState))
  assert.ok(states.has(state), 'missing state ' + state);

// Healthy radio, intermittent IMU. Keep sending ARM past recovery, then explicitly disarm.
const drops = [];
function addGap(armed, throttle, mask, state) {
  const input = { armed, throttle, roll: 0, pitch: 0, yaw: 0, kill: false, halfRate: false };
  const frame = encodeControlFrame(input, drops.length);
  drops.push({ line: `3950 ${mask} ${Buffer.from(frame).toString('hex')}`, state });
}
addGap(false, 0, 0, FlightState.LOCKED);
addGap(true, 0, 0, FlightState.ARMED);
for (let start = 0; start < 200; start += 8) {
  let mask = 0;
  for (let tick = 0; tick < 8; tick++) {
    if ((start + tick + 1) % 20 !== 0) mask |= 1 << tick;
  }
  // The 44th tick crosses the fault threshold in the sixth interval.
  addGap(true, 0.4, mask, start < 40 ? FlightState.ARMED : FlightState.FAILSAFE);
}
for (let i = 0; i < 6; ++i) addGap(true, 0, 0, FlightState.FAILSAFE);
addGap(false, 0, 0, FlightState.LOCKED);
addGap(true, 0, 0, FlightState.ARMED);
const injected = execFileSync(replay, ['--imu-gaps'], {
  input: drops.map(d => d.line).join('\n') + '\n', encoding: 'utf8',
}).trim().split(/\r?\n/);
assert.equal(injected.length, drops.length);
injected.forEach((hex, i) => {
  const t = decodeTelemetryFrame(Buffer.from(hex, 'hex'));
  assert.ok(t && t.seq === i && t.unknownState === undefined, 'invalid IMU replay frame ' + i);
  assert.equal(t.state, drops[i].state, 'IMU replay state ' + i);
  if (t.state === FlightState.ARMED) assert.ok(t.motorPct.every(m => m >= 12));
  else assert.deepEqual(t.motorPct, [0, 0, 0, 0], 'stop on IMU loss ' + i);
});
console.log(`[PASS] ${injected.length} IMU dropout replay intervals, latch, disarm and rearm`);
// Synthetic serial records exercise the parser only. They provide no board measurements.
execFileSync(process.execPath, [resolve(dir, 'test_serial_log.mjs')], { stdio: 'inherit' });
const records = Array.from({ length: 301 }, (_, i) =>
  `[TIMING] window=${i + 1} uptime_ms=${(0xffffff00 + i * 2000) >>> 0} ble=1 rx_ok=${100 + 100 * i} ` +
  'samples=800 period_last_us=2500 period_max_us=2600 exec_max_us=800 backlog_ticks=0 wait_timeouts=0 ' +
  'overruns=0 imu_errors=0 adc_max_us=50 imu_max_us=600 control_max_us=120 output_max_us=50 dt_clamps=0');
const recording = records.join('\r\n');
assert.equal(checkTiming(recording).hz, 400);
assert.throws(() => checkTiming(records.slice(1).join('\n')), /10 minutes/);
assert.throws(() => checkTiming(recording.replace(records[1], '')), /missing window/);
assert.throws(() => checkTiming(recording.replace('rx_ok=200', 'rx_ok=100')), /stalled/);
assert.throws(() => checkTiming(recording.replace('exec_max_us=800', 'exec_max_us=2500')), /over-budget/);
assert.throws(() => checkTiming(recording.replace('dt_clamps=0', '')), /missing dt_clamps/);
assert.throws(() => checkTiming(recording.replaceAll('samples=800', 'samples=400')), /average rate/);
assert.throws(() => checkTiming(recording.replace('ble=1', 'ble=0')), /BLE/);
assert.throws(() => checkTiming(recording + '\n[ERR] heartbeat timeout'), /heartbeat/);
for (const key of ['imu_errors', 'backlog_ticks', 'overruns', 'wait_timeouts', 'dt_clamps'])
  assert.throws(() => checkTiming(recording.replace(key + '=0', key + '=1')), new RegExp(key));
console.log(`[PASS] ${tests.length} C suites, host drivers, timing parser and ${lines.length} replay intervals (${states.size} states)`);
if (process.argv.includes('--bench')) {
  console.log('主机耗时对比 · locked 上锁 / idle 怠速 / active 闭环，单位 ns/拍');
  execFileSync(compile('benchmark', ['-I../src', 'host/benchmark.c']), { stdio: 'inherit' });
}
