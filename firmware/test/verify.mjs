// Local and CI host tests. No board or npm packages required.
import assert from 'node:assert/strict';
import { mkdirSync, readdirSync } from 'node:fs';
import { execFileSync } from 'node:child_process';
import { resolve } from 'node:path';
import { encodeControlFrame, decodeTelemetryFrame, FlightState } from '../../controller/src/protocol.ts';
import { buildControlInput, QuadSimulator } from '../../controller/src/flight_logic.ts';
import { checkTiming } from './check_timing.mjs';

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
execFileSync(compile('test_drivers', ['-Ihost', 'test_drivers.cpp',
  '../src/drivers/mpu6050.cpp', '../src/drivers/motor_out.cpp', '../src/drivers/vbat.cpp',
], true), { stdio: 'inherit' });

// One real 13-byte frame per 8 firmware ticks. Hold the synthetic IMU level.
const cases = [];
const sim = new QuadSimulator();
function add(overrides = {}, mv = 3950, higher = [], lower = []) {
  const input = buildControlInput({
    throttle: 0, yawRight: 0, rollRight: 0, pitchForward: 0, ...overrides,
  }, { armed: true, kill: false, halfRate: false, rollTrimDeg: 0, pitchTrimDeg: 0, ...overrides });
  const frame = encodeControlFrame(input, cases.length & 255);
  sim.vbatV = mv / 1000;
  const expected = sim.step(input, true);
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
const lines = execFileSync(compile('replay', ['host/replay.c']), {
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
    for (const a of higher) for (const b of lower) assert.ok(motors[a] > motors[b], context);
  } else {
    assert.deepEqual(motors, expected.motors.map(m => Math.round(m * 100)), context);
  }
});
for (const state of [FlightState.LOCKED, FlightState.ARMED, FlightState.LOWBAT_WARN, FlightState.LOWBAT_LAND])
  assert.ok(states.has(state), 'missing state ' + state);
// Synthetic serial records exercise the parser only. They provide no board measurements.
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
console.log(`[PASS] ${tests.length} C suites, host drivers, timing parser and ${lines.length} TS -> C -> TS frames`);
if (process.argv.includes('--bench')) {
  execFileSync(compile('benchmark', ['-I../src', 'host/benchmark.c']), { stdio: 'inherit' });
}
