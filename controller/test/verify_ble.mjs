// Deterministic failures at the BLE adapter boundary. No radio or real timers.
import assert from 'node:assert/strict';
import { getEventListeners } from 'node:events';
import { registerHooks } from 'node:module';
import { test } from 'node:test';
import { setImmediate as flush } from 'node:timers/promises';
import { UavBleController, checkBleEnvironment } from '../src/ble_adapter.ts';
import { FlightState, PROTOCOL_TELEM_FRAME_SIZE, protocolCrc8 } from '../src/protocol.ts';

const busy = () => Promise.reject(new Error('GATT busy'));
const isKill = frame => (frame[3] & 3) === 2;

function telemetryFrame(seq, corrupt = false) {
  const frame = new Uint8Array(PROTOCOL_TELEM_FRAME_SIZE);
  frame.set([0x55, 0xaa, seq, 0, 110, 15]);
  frame[18] = protocolCrc8(frame, 18) ^ (corrupt ? 1 : 0);
  return new DataView(frame.buffer);
}

function mockProperty(t, target, name, value) {
  const original = Object.getOwnPropertyDescriptor(target, name);
  Object.defineProperty(target, name, { value, configurable: true, writable: true });
  t.after(() => {
    if (original) Object.defineProperty(target, name, original);
    else delete target[name];
  });
}

let nativeMockId = 0;
function installNative(t, client) {
  mockProperty(t, globalThis, 'Capacitor', { isNativePlatform: () => true });
  mockProperty(t, globalThis, 'mockClient', client);
  // Dynamic imports are cached by URL. Keep each test's plugin instance separate.
  const url = 'data:text/javascript,export const BleClient = globalThis.mockClient#' + nativeMockId++;
  const hooks = registerHooks({
    resolve(name, context, next) {
      if (name !== '@capacitor-community/bluetooth-le') return next(name, context);
      return { shortCircuit: true, url };
    },
  });
  t.after(() => hooks.deregister());
}

async function setup(t, write, fallback = false) {
  t.mock.timers.enable({ apis: ['Date', 'setInterval', 'setTimeout'] });
  t.mock.method(performance, 'now', () => Date.now());
  const attempts = [], completed = [], received = [], errors = [];
  const control = {
    [fallback ? 'writeValue' : 'writeValueWithoutResponse'](view) {
      const frame = new Uint8Array(view.buffer, view.byteOffset, view.byteLength).slice();
      attempts.push(frame);
      return write(frame, attempts.length);
    },
  };
  const telemetry = Object.assign(new EventTarget(), { async startNotifications() {} });
  function notify(seq, corrupt = false) {
    telemetry.value = telemetryFrame(seq, corrupt);
    telemetry.dispatchEvent(new Event('characteristicvaluechanged'));
  }
  const device = Object.assign(new EventTarget(), {
    gatt: {
      connected: false,
      async connect() { this.connected = true; return this; },
      async getPrimaryService() { return this; },
      async getCharacteristic(uuid) { return uuid.startsWith('6e400002') ? control : telemetry; },
      disconnect() {
        this.connected = false;
        device.dispatchEvent(new Event('gattserverdisconnected'));
      },
    },
  });
  mockProperty(t, globalThis, 'isSecureContext', true);
  mockProperty(t, navigator, 'bluetooth', { requestDevice: async () => device });
  const input = { armed: true, kill: false, halfRate: false, throttle: 0.4, roll: 0, pitch: 0, yaw: 0 };
  const ble = new UavBleController(
    () => input,
    {
      onModeChange() {},
      onTelemetry: frame => received.push(frame),
      onTxFrame: (frame, hz) => completed.push({ frame, hz }),
      onError: message => errors.push(message),
    }
  );
  t.after(() => ble.disconnect());
  await ble.connectBle();
  assert.equal(ble.getMode(), 'ble-web');
  async function ticks(count = 1) {
    for (let i = 0; i < count; i++) {
      t.mock.timers.tick(20);
      await flush(); // settle the transport and its Promise callbacks before the next tick
    }
  }
  return { ble, ticks, attempts, completed, received, errors, device, telemetry, notify, input };
}

test('BLE preflight never opens a picker and unsupported connections preserve simulation and diagnostics', async t => {
  const { ble, ticks, errors } = await setup(t, busy);
  ble.startSimulator();
  await ticks();
  ble.skipSimTelemetryFrames();
  await ticks(4);
  const before = ble.getDiagnostics();
  assert.equal(before.sequenceGaps, 3);
  const bluetooth = navigator.bluetooth;
  const picker = t.mock.method(bluetooth, 'requestDevice');
  assert.equal(checkBleEnvironment().kind, 'web');
  for (const [secure, api, kind, hint] of [
    [false, bluetooth, 'insecure', /HTTPS/],
    [undefined, bluetooth, 'insecure', /HTTPS/],
    [true, undefined, 'unsupported', /Web Bluetooth/],
    [true, { requestDevice: true }, 'unsupported', /Web Bluetooth/],
  ]) {
    globalThis.isSecureContext = secure;
    navigator.bluetooth = api;
    assert.equal(checkBleEnvironment().kind, kind);
    await ble.connectBle();
    assert.match(errors.pop(), hint);
    assert.equal(ble.getMode(), 'simulator');
    assert.deepEqual(ble.getDiagnostics(), before);
  }
  assert.equal(picker.mock.callCount(), 0);
  await ticks();
  assert.equal(ble.getDiagnostics().lastRxMs, performance.now());
  ble.disconnect();
  const saved = ble.getDiagnostics();
  await ble.connectBle();
  assert.deepEqual(ble.getDiagnostics(), saved);
});

test('the picker runs on click, waits for the user and can be abandoned before it returns', async t => {
  const { ble, device, errors, attempts, ticks } = await setup(t, busy);
  const picker = Promise.withResolvers();
  const select = t.mock.method(navigator.bluetooth, 'requestDevice', () => picker.promise);
  const connect = t.mock.method(device.gatt, 'connect');
  let settled = false;
  const result = ble.connectBle().then(() => { settled = true; });
  assert.equal(select.mock.callCount(), 1, 'requestDevice must run in the click handler');
  t.mock.timers.tick(60_000);
  await flush();
  assert.equal(ble.getMode(), 'connecting');
  ble.disconnect();
  await flush();
  assert.ok(settled, 'cancel must release callers even if the picker is still open');
  await result;
  ble.startSimulator();
  picker.resolve(device);
  await ticks();
  assert.equal(connect.mock.callCount(), 0);
  assert.equal(ble.getMode(), 'simulator');
  assert.equal(ble.hasFreshTelemetry(), true);
  assert.equal(attempts.length, 0);
  assert.deepEqual(errors, []);
});

test('only picker dismissal is silent, a cancelled GATT operation remains a connection error', async t => {
  const { ble, device, errors } = await setup(t, busy);
  const select = t.mock.method(navigator.bluetooth, 'requestDevice');
  select.mock.mockImplementationOnce(async () => { throw new Error('User cancelled the chooser'); });
  await ble.connectBle();
  assert.equal(ble.getMode(), 'disconnected');
  assert.deepEqual(errors, []);
  t.mock.method(device.gatt, 'getPrimaryService', async () => { throw new Error('GATT operation cancelled'); });
  await ble.connectBle();
  assert.equal(ble.getMode(), 'disconnected');
  assert.equal(device.gatt.connected, false);
  t.mock.timers.tick(10_000);
  assert.equal(errors.length, 1);
  assert.match(errors[0], /蓝牙连接失败.*GATT/);
});

test('stalled GATT times out once and a late connection cannot take over the simulator', async t => {
  const { ble, device, ticks, attempts, errors } = await setup(t, busy);
  const gate = Promise.withResolvers();
  const gatt = device.gatt;
  t.mock.method(gatt, 'connect', async () => {
    await gate.promise;
    gatt.connected = true;
    return gatt;
  });
  const discovery = t.mock.method(gatt, 'getPrimaryService');
  const result = ble.connectBle();
  await flush();
  t.mock.timers.tick(9999);
  assert.equal(ble.getMode(), 'connecting');
  t.mock.timers.tick(1);
  await flush();
  assert.equal(ble.getMode(), 'disconnected');
  await result;
  assert.equal(getEventListeners(device, 'gattserverdisconnected').length, 0);
  assert.equal(ble.getDiagnostics().writeFailures, 0);
  assert.match(errors[0], /连接超时/);
  ble.startSimulator();
  gate.resolve();
  await ticks();
  assert.equal(ble.getMode(), 'simulator');
  assert.equal(gatt.connected, false);
  assert.equal(discovery.mock.callCount(), 0);
  assert.equal(errors.length, 1);
  assert.equal(attempts.length, 0);
});

test('discovery and notification setup share the connection deadline, even after a page suspension', async t => {
  const { ble, device, telemetry, attempts, errors, notify, received } = await setup(t, busy);
  const service = Promise.withResolvers();
  const notifications = Promise.withResolvers();
  t.mock.method(device.gatt, 'getPrimaryService', () => service.promise);
  const subscribe = t.mock.method(telemetry, 'startNotifications', () => notifications.promise);
  const result = ble.connectBle();
  await flush();
  t.mock.timers.tick(8000);
  service.resolve(device.gatt);
  await flush();
  assert.equal(subscribe.mock.callCount(), 1);
  t.mock.timers.setTime(10_000); // the success callback runs before the overdue timer
  notifications.resolve();
  await result;
  assert.equal(ble.getMode(), 'disconnected');
  assert.equal(device.gatt.connected, false);
  assert.equal(getEventListeners(telemetry, 'characteristicvaluechanged').length, 0);
  notify(1);
  t.mock.timers.tick(10_000);
  assert.equal(received.length, 0);
  assert.equal(attempts.length, 0);
  assert.equal(errors.length, 1);
  assert.match(errors[0], /连接超时/);
});

test('cancel during discovery cannot subscribe late or disconnect a retry on the same device', async t => {
  const { ble, device, telemetry, errors, ticks, attempts, received, notify } = await setup(t, async () => {});
  const service = Promise.withResolvers();
  const discovery = t.mock.method(device.gatt, 'getPrimaryService');
  discovery.mock.mockImplementationOnce(() => service.promise);
  const subscribe = t.mock.method(telemetry, 'startNotifications');
  const old = ble.connectBle();
  await flush();
  assert.equal(discovery.mock.callCount(), 1);
  ble.disconnect();
  assert.equal(device.gatt.connected, false);
  await ble.connectBle();
  service.resolve(device.gatt);
  await old;
  await ticks(2);
  notify(42);
  assert.equal(ble.getMode(), 'ble-web');
  assert.equal(device.gatt.connected, true);
  assert.equal(subscribe.mock.callCount(), 1);
  assert.equal(getEventListeners(telemetry, 'characteristicvaluechanged').length, 1);
  assert.deepEqual(received.map(frame => frame.seq), [42]);
  assert.deepEqual(attempts.map(frame => frame[2]), [0, 1]);
  assert.deepEqual(errors, []);
});

test('only valid telemetry advances the clock and gaps handle wrap, duplicates and late frames', async t => {
  const { ble, ticks, notify } = await setup(t, () => Promise.resolve());
  assert.equal(ble.hasFreshTelemetry(), false);
  notify(123, true);
  assert.equal(ble.hasFreshTelemetry(), false);
  assert.equal(ble.getDiagnostics().lastRxMs, null);
  assert.equal(ble.getDiagnostics().rxHz, null);
  notify(254);
  assert.equal(ble.hasFreshTelemetry(), true);
  assert.equal(ble.getDiagnostics().lastRxMs, 0);
  await ticks();
  notify(255, true);
  assert.equal(ble.getDiagnostics().lastRxMs, 0);
  for (const seq of [255, 0, 0, 255, 128, 1]) notify(seq);
  assert.equal(ble.getDiagnostics().sequenceGaps, 0);
  notify(2, true);
  for (const seq of [4, 3, 5]) notify(seq);
  assert.equal(ble.getDiagnostics().sequenceGaps, 2);
  await ticks(320); // half the sequence space at 20 Hz, the new baseline is ambiguous
  notify(50);
  notify(52);
  assert.equal(ble.getDiagnostics().sequenceGaps, 3);
});

test('RX uses valid frame intervals, expires independently of TX and warms up again after silence', async t => {
  const { ble, ticks, notify } = await setup(t, () => Promise.resolve());
  notify(0);
  for (let i = 1; i <= 10; i++) {
    t.mock.timers.tick(50);
    await flush();
    notify(i, true);
    notify(i);
  }
  assert.equal(ble.getDiagnostics().rxHz, 20);
  await ticks(25);
  assert.equal(ble.getDiagnostics().stale, false);
  assert.equal(ble.hasFreshTelemetry(), true);
  await ticks();
  assert.equal(ble.hasFreshTelemetry(), false);
  notify(11, true);
  assert.equal(ble.hasFreshTelemetry(), false);
  const diag = ble.getDiagnostics();
  assert.equal(diag.stale, true);
  assert.equal(diag.rxHz, 0);
  assert.equal(diag.lastRxMs, 500);
  assert.equal(diag.lastTxMs, 1020);
  notify(11);
  assert.equal(ble.hasFreshTelemetry(), true);
  assert.equal(ble.getDiagnostics().rxHz, null);
  assert.equal(ble.getDiagnostics().stale, false);
  for (let i = 12; i <= 36; i++) {
    await ticks();
    notify(i);
  }
  assert.equal(ble.getDiagnostics().rxHz, 50);
});

test('duplicates and late frames keep RX live but cannot extend freshness or rebase a frozen stream', async t => {
  const { ble, ticks, notify, received } = await setup(t, () => Promise.resolve());
  notify(255);
  for (let i = 1; i <= 330; i++) {
    await ticks();
    notify(i % 2 ? 255 : 254);
    assert.equal(ble.hasFreshTelemetry(), i <= 25, `progress age ${20 * i} ms`);
  }
  assert.equal(received.length, 331); // Safety callbacks must still see old frames.
  const diag = ble.getDiagnostics();
  assert.equal(diag.stale, false);
  assert.equal(diag.sequenceStalled, true);
  assert.equal(diag.rxHz, 50);
  assert.equal(diag.lastRxMs, 6600);
  assert.equal(diag.lastTxMs, 6600);
  notify(0, true);
  assert.equal(ble.hasFreshTelemetry(), false);
  await ticks(26);
  assert.equal(ble.getDiagnostics().stale, true);
  assert.equal(ble.getDiagnostics().sequenceStalled, false);
  assert.equal(ble.getDiagnostics().rxHz, 0);
  notify(255);
  assert.equal(ble.getDiagnostics().sequenceStalled, true);
  notify(0);
  assert.equal(ble.hasFreshTelemetry(), true);
  assert.equal(ble.getDiagnostics().sequenceStalled, false);
  assert.equal(ble.getDiagnostics().sequenceGaps, 0);
});

test('a repeated sequence after long silence cannot by itself prove recovery', async t => {
  const { ble, ticks, notify } = await setup(t, () => Promise.resolve());
  notify(9);
  await ticks(320);
  notify(9);
  assert.equal(ble.hasFreshTelemetry(), false);
  notify(10);
  assert.equal(ble.hasFreshTelemetry(), true);
  assert.equal(ble.getDiagnostics().sequenceGaps, 0);
  await ble.disconnect();
  assert.equal(ble.getDiagnostics().sequenceStalled, false);
  await ble.connectBle();
  notify(10);
  assert.equal(ble.hasFreshTelemetry(), true);
});

test('disconnect preserves diagnostics, simulation and reconnect each start a fresh session', async t => {
  const { ble, ticks, notify } = await setup(t, (_, n) => n === 2 ? busy() : Promise.resolve());
  notify(254);
  await ticks();
  notify(1);
  await ticks();
  ble.disconnect();
  const saved = ble.getDiagnostics();
  assert.equal(ble.hasFreshTelemetry(), false);
  assert.equal(saved.writeFailures, 1);
  assert.equal(saved.lastTxMs, 20);
  assert.equal(saved.lastRxMs, 20);
  assert.equal(saved.sequenceGaps, 2);
  assert.equal(saved.rxHz, 0);
  assert.equal(saved.stale, false);
  await ticks(30);
  notify(80);
  assert.deepEqual(ble.getDiagnostics(), saved);
  ble.startSimulator();
  await ticks(26);
  notify(80);
  const sim = ble.getDiagnostics();
  assert.equal(sim.writeFailures, 0);
  assert.equal(sim.sequenceGaps, 0);
  assert.equal(sim.rxHz, 50);
  assert.equal(sim.lastTxMs, performance.now());
  assert.equal(sim.lastRxMs, performance.now());
  await ble.connectBle();
  assert.equal(ble.getDiagnostics().lastRxMs, null);
  assert.equal(ble.getDiagnostics().lastTxMs, null);
  notify(80);
  assert.equal(ble.getDiagnostics().sequenceGaps, 0);
});

test('simulated telemetry pauses for 1500 ms without pausing commands or the simulator', async t => {
  const { ble, ticks, completed, received, errors } = await setup(t, busy);
  ble.startSimulator();
  await ticks(26);
  const before = received.at(-1);
  const start = performance.now();
  ble.interruptSimTelemetry();
  ble.setSimBatteryVoltage(3.4); // the battery filter must keep running while RX is muted
  await ticks(25);
  assert.equal(ble.getDiagnostics().stale, false);
  assert.equal(ble.getDiagnostics().rxHz, 50);
  await ticks();
  assert.equal(ble.getDiagnostics().stale, true);
  assert.equal(ble.getDiagnostics().rxHz, 0);
  ble.interruptSimTelemetry();
  ble.skipSimTelemetryFrames();
  await ticks(48);
  assert.equal(received.length, 26);
  assert.equal(ble.getDiagnostics().lastRxMs, start);
  assert.equal(ble.getDiagnostics().lastTxMs, start + 1480);
  assert.equal(ble.getDiagnostics().sequenceGaps, 0);
  assert.equal(completed.length, 100);
  assert.equal(completed.at(-1).hz, 50);

  await ticks(); // tick 75 is delivered, only ticks 1..74 were suppressed
  assert.equal(ble.getDiagnostics().lastRxMs, start + 1500);
  assert.equal(ble.getDiagnostics().stale, false);
  assert.equal(ble.getDiagnostics().rxHz, null);
  assert.equal(ble.getDiagnostics().sequenceGaps, 74);
  assert.equal(received.at(-1).seq, (before.seq + 75) & 255);
  assert.ok(received.at(-1).vbatV < 3.5);
  await ticks(25);
  assert.equal(ble.getDiagnostics().rxHz, 50);
  assert.equal(ble.getDiagnostics().sequenceGaps, 74);
  assert.deepEqual(errors, []);
});

test('simulated sequence freeze keeps sending notifications and resumes across wrap without gaps', async t => {
  const { ble, ticks, received } = await setup(t, busy);
  ble.startSimulator();
  await ticks(256);
  ble.freezeSimSequence();
  ble.interruptSimTelemetry();
  await ticks(74);
  assert.equal(received.length, 330);
  assert.ok(received.slice(255).every(frame => frame.seq === 255));
  assert.equal(ble.getDiagnostics().sequenceStalled, true);
  assert.equal(ble.getDiagnostics().rxHz, 50);
  await ticks();
  assert.equal(received.at(-1).seq, 0);
  assert.equal(ble.getSimLinkFault(), null);
  assert.equal(ble.hasFreshTelemetry(), true);
  assert.equal(ble.getDiagnostics().sequenceGaps, 0);
});

test('simulated short loss skips exactly three notifications across wrap without going stale', async t => {
  const { ble, ticks, received } = await setup(t, busy);
  ble.startSimulator();
  await ticks(255);
  assert.equal(received.at(-1).seq, 254);
  ble.skipSimTelemetryFrames();
  await ticks();
  ble.skipSimTelemetryFrames();
  ble.interruptSimTelemetry();
  await ticks(2);
  assert.equal(received.length, 255);
  assert.equal(ble.getDiagnostics().sequenceGaps, 0);
  assert.equal(ble.getDiagnostics().stale, false);
  await ticks(2);
  assert.deepEqual(received.slice(-2).map(frame => frame.seq), [2, 3]);
  assert.equal(ble.getDiagnostics().sequenceGaps, 3);
});

test('simulator requires a new disarm frame on startup and after a command timeout', async t => {
  const { ble, ticks, received, input } = await setup(t, busy);
  input.throttle = 0;
  ble.startSimulator();
  await ticks();
  assert.equal(received.at(-1).state, FlightState.LOCKED, 'initial ARM must be rejected');
  input.armed = false;
  await ticks(30);
  ble.interruptSimControl();
  await ticks(34);
  input.armed = true;
  await ticks(45);
  assert.equal(ble.getSimLinkFault(), null);
  for (const frame of received.slice(-5)) {
    assert.equal(frame.state, FlightState.LOCKED, 'recovered ARM cannot reuse a pre-timeout disarm');
    assert.deepEqual(frame.motorPct, [0, 0, 0, 0]);
  }
  input.armed = false;
  await ticks();
  input.armed = true;
  await ticks();
  assert.equal(received.at(-1).state, FlightState.ARMED);
  assert.deepEqual(received.at(-1).motorPct, [12, 12, 12, 12]);
});

test('losing simulated commands keeps telemetry live and latches failsafe until disarm', async t => {
  const { ble, ticks, received, input } = await setup(t, busy);
  input.throttle = 0;
  input.armed = false;
  ble.startSimulator();
  await ticks();
  input.armed = true;
  await ticks(25);
  assert.equal(received.at(-1).state, FlightState.ARMED);
  ble.interruptSimControl();
  await ticks(25);
  assert.equal(received.at(-1).state, FlightState.ARMED);
  ble.interruptSimTelemetry();
  ble.skipSimTelemetryFrames();
  ble.interruptSimControl();
  await ticks();
  assert.equal(received.at(-1).state, FlightState.FAILSAFE);
  assert.deepEqual(received.at(-1).motorPct, [0, 0, 0, 0]);
  await ticks(49);
  assert.equal(ble.getSimLinkFault(), null);
  assert.equal(received.length, 101);
  assert.equal(ble.getDiagnostics().sequenceGaps, 0);
  assert.equal(ble.getDiagnostics().rxHz, 50);
  assert.equal(received.at(-1).state, FlightState.FAILSAFE);
  input.armed = false;
  await ticks();
  assert.equal(received.at(-1).state, FlightState.LOCKED);
});

test('simulated RX faults never block KILL, survive a restart or suppress Web BLE notifications', async t => {
  const { ble, ticks, completed, received, notify } = await setup(t, () => Promise.resolve());
  ble.startSimulator();
  await ticks();
  ble.interruptSimTelemetry();
  await ble.sendEmergencyKillBurst();
  assert.equal(completed.filter(c => isKill(c.frame)).length, 3);
  assert.equal(received.length, 1);
  ble.startSimulator();
  await ticks();
  assert.equal(received.length, 2);
  ble.skipSimTelemetryFrames();
  await ticks();
  assert.equal(received.length, 2);
  ble.startSimulator();
  await ticks();
  assert.equal(received.length, 3);
  assert.equal(ble.getDiagnostics().sequenceGaps, 0);

  ble.interruptSimTelemetry();
  await ble.connectBle();
  ble.skipSimTelemetryFrames();
  ble.interruptSimTelemetry();
  notify(95);
  await ticks();
  notify(96);
  assert.deepEqual(received.slice(-2).map(frame => frame.seq), [95, 96]);
  assert.equal(ble.getDiagnostics().lastRxMs, performance.now());
  assert.equal(ble.getDiagnostics().sequenceGaps, 0);
});

test('only successful periodic writes count, including writeValue fallback', async t => {
  const { ble, ticks, completed, errors } = await setup(t,
    (_, n) => n <= 25 && n % 2 === 0 ? busy() : Promise.resolve(), true);
  await ticks(25);
  assert.equal(completed.length, 13);
  assert.equal(completed.at(-1).hz, 26);
  assert.equal(ble.getDiagnostics().writeFailures, 12);
  await ble.sendEmergencyKillBurst();
  assert.equal(completed.filter(c => isKill(c.frame)).length, 3);
  await ticks(25);
  assert.equal(completed.at(-1).hz, 50);
  assert.deepEqual(errors, []);
});

test('persistent rejection stops the loop and never advertises a successful frame', async t => {
  const { ble, ticks, attempts, completed, errors, device } = await setup(t, busy);
  await ticks(35);
  assert.equal(attempts.length, 5);
  assert.equal(completed.length, 0);
  assert.equal(errors.length, 1);
  assert.match(errors[0], /连续 5 次/);
  assert.equal(ble.getMode(), 'disconnected');
  assert.equal(device.gatt.connected, false);
  assert.equal(ble.getDiagnostics().writeFailures, 5);
  assert.equal(ble.getDiagnostics().lastTxMs, null);
});

test('KILL bypasses a hung ordinary write, duplicate triggers coalesce, timeout closes the link', async t => {
  const pending = Promise.withResolvers();
  const { ble, ticks, attempts, completed, errors } = await setup(t,
    frame => isKill(frame) ? Promise.resolve() : pending.promise);
  await ticks(3);
  assert.equal(attempts.length, 1);
  const burst = ble.sendEmergencyKillBurst();
  assert.ok(isKill(attempts[1]), 'first KILL submitted synchronously');
  await ble.sendEmergencyKillBurst();
  await burst; // completion must not depend on the stalled ordinary write
  assert.equal(attempts.length, 4);
  for (const [index, frame] of attempts.slice(1).entries()) {
    assert.ok(isKill(frame));
    assert.equal(frame[2], index + 1);
    assert.ok(frame.slice(4, 12).every(v => v === 0));
    assert.equal(frame[12], protocolCrc8(frame, 12));
  }
  await ticks(4);
  assert.equal(ble.getMode(), 'disconnected');
  assert.match(errors[0], /超时/);
  pending.resolve();
  await flush();
  assert.equal(completed.length, 3);
  assert.ok(completed.every(c => isKill(c.frame)));
  assert.equal(ble.getDiagnostics().lastTxMs, 60);
  assert.equal(ble.getDiagnostics().writeFailures, 1);
});

test('busy KILL during a hung ordinary write reports unconfirmed stop on timeout', async t => {
  const { ble, ticks, attempts, errors } = await setup(t,
    frame => isKill(frame) ? busy() : new Promise(() => {}));
  await ticks();
  const burst = ble.sendEmergencyKillBurst();
  await flush();
  await ticks(6);
  await burst;
  assert.deepEqual(attempts.map(isKill), [false, true]);
  assert.equal(ble.getMode(), 'disconnected');
  assert.match(errors[0], /超时.*急停帧可能未送达/);
  assert.equal(ble.getDiagnostics().writeFailures, 2);
});

test('busy GATT retries KILL after the ordinary write settles, suppressing its late UI update', async t => {
  const pending = Promise.withResolvers();
  const { ble, ticks, attempts, completed, errors } = await setup(t,
    (_, n) => n === 1 ? pending.promise : n === 2 ? busy() : Promise.resolve());
  await ticks();
  const burst = ble.sendEmergencyKillBurst();
  await ticks(2);
  assert.equal(attempts.length, 2);
  pending.resolve();
  await burst;
  assert.deepEqual(attempts.map(isKill), [false, true, true, true]);
  assert.deepEqual(completed.map(c => c.frame[2]), [2, 3]);
  assert.equal(ble.getDiagnostics().writeFailures, 1);
  assert.deepEqual(errors, []);
});

test('a late ordinary completion cannot overwrite KILL after the burst has finished', async t => {
  const pending = Promise.withResolvers();
  const { ble, ticks, completed, errors } = await setup(t,
    (_, n) => n === 1 ? pending.promise : Promise.resolve());
  await ticks();
  await ble.sendEmergencyKillBurst();
  pending.resolve();
  await flush();
  assert.deepEqual(completed.map(c => c.frame[2]), [1, 2, 3]);
  assert.deepEqual(errors, []);
});

test('a suspended event loop cannot convert an overdue completion into a success', async t => {
  const pending = Promise.withResolvers();
  const { ble, ticks, completed, errors } = await setup(t, () => pending.promise);
  await ticks();
  t.mock.timers.setTime(Date.now() + 200); // the timeout callback has not run yet
  pending.resolve();
  await flush();
  assert.equal(ble.getMode(), 'disconnected');
  assert.equal(completed.length, 0);
  assert.match(errors[0], /超时/);
  assert.equal(ble.getDiagnostics().writeFailures, 1);
  assert.equal(ble.getDiagnostics().lastTxMs, null);
});

test('all three KILL writes rejected cause one disconnect', async t => {
  const { ble, attempts, completed, errors } = await setup(t, busy);
  await ble.sendEmergencyKillBurst();
  assert.equal(attempts.length, 3);
  assert.equal(completed.length, 0);
  assert.equal(ble.getMode(), 'disconnected');
  assert.equal(errors.length, 1);
  assert.match(errors[0], /急停帧/);
  assert.equal(ble.getDiagnostics().writeFailures, 3);
});

test('an unresponsive KILL also times out and is never retried in a new session', async t => {
  const pending = Promise.withResolvers();
  const { ble, ticks, attempts, completed, errors } = await setup(t,
    frame => isKill(frame) ? pending.promise : Promise.resolve());
  const burst = ble.sendEmergencyKillBurst();
  await ticks(6);
  await burst;
  assert.equal(ble.getMode(), 'disconnected');
  assert.equal(attempts.length, 1);
  assert.equal(ble.getDiagnostics().writeFailures, 1);
  await ble.connectBle();
  pending.reject(new Error('late rejection'));
  await ticks();
  assert.equal(ble.getMode(), 'ble-web');
  assert.equal(errors.length, 1);
  assert.equal(completed.length, 1);
  assert.equal(completed[0].frame[2], 0);
  assert.equal(completed[0].hz, 0);
  assert.equal(ble.getDiagnostics().writeFailures, 0);
});

test('unexpected Web BLE loss stops TX and a delayed disconnect cannot end the next session', async t => {
  const { ble, ticks, device, telemetry, notify, attempts, errors, received } = await setup(t, () => Promise.resolve());
  const checkListeners = count => {
    assert.equal(getEventListeners(device, 'gattserverdisconnected').length, count);
    assert.equal(getEventListeners(telemetry, 'characteristicvaluechanged').length, count);
  };
  checkListeners(1);
  const [oldDisconnect] = getEventListeners(device, 'gattserverdisconnected');
  notify(7);
  await ticks();
  device.gatt.disconnect();
  checkListeners(0);
  assert.equal(ble.getMode(), 'disconnected');
  assert.equal(ble.hasFreshTelemetry(), false);
  assert.equal(ble.getDiagnostics().lastRxMs, 0);
  assert.match(errors[0], /蓝牙已断开/);
  await ticks(2);
  notify(8);
  assert.equal(attempts.length, 1);
  assert.equal(received.length, 1);

  await ble.connectBle();
  checkListeners(1);
  oldDisconnect(); // callback already queued for the same device before reconnection
  notify(9);
  assert.equal(ble.getMode(), 'ble-web');
  assert.equal(ble.hasFreshTelemetry(), true);
  assert.deepEqual(received.map(frame => frame.seq), [7, 9]);
  assert.equal(errors.length, 1);
  ble.disconnect();
  checkListeners(0);
});

test('disconnect and reconnect invalidate both old timers and pending writes', async t => {
  const pending = Promise.withResolvers();
  const { ble, ticks, completed, errors } = await setup(t,
    (_, n) => n === 1 ? pending.promise : Promise.resolve());
  await ticks();
  ble.disconnect();
  await ble.connectBle();
  await ticks(25);
  pending.resolve();
  await flush();
  assert.equal(ble.getMode(), 'ble-web');
  assert.deepEqual(errors, []);
  assert.equal(completed.length, 25);
  assert.equal(completed.at(-1).hz, 50);
});

test('native initialization has a separate deadline and cannot open a late picker', async t => {
  const { ble, errors } = await setup(t, busy);
  const init = Promise.withResolvers();
  const picker = t.mock.fn();
  const initialize = t.mock.fn(() => init.promise);
  installNative(t, { initialize, requestDevice: picker });
  const result = ble.connectBle();
  await flush();
  assert.equal(initialize.mock.callCount(), 1);
  t.mock.timers.tick(30_000);
  await flush();
  assert.equal(ble.getMode(), 'disconnected');
  await result;
  assert.match(errors[0], /初始化超时/);
  init.resolve();
  await flush();
  assert.equal(picker.mock.callCount(), 0);
  assert.equal(errors.length, 1);
});

test('a timed-out native connection cannot break a retry to the same device ID', async t => {
  const { ble, errors, ticks, completed } = await setup(t, busy);
  const pending = Promise.withResolvers();
  const connect = t.mock.fn(async () => {});
  connect.mock.mockImplementationOnce(() => pending.promise);
  const disconnect = t.mock.fn(async () => {});
  const subscribe = t.mock.fn(async () => {});
  installNative(t, {
    async initialize() {},
    async requestDevice() { return { deviceId: 'mock' }; },
    connect, disconnect, startNotifications: subscribe,
    async requestConnectionPriority() {},
    async writeWithoutResponse() {},
  });
  const result = ble.connectBle();
  await flush();
  const [id, oldDisconnect, options] = connect.mock.calls[0].arguments;
  assert.equal(options.timeout, 10_000);
  t.mock.timers.tick(10_000);
  await flush();
  assert.equal(ble.getMode(), 'disconnected');
  await result;
  assert.equal(disconnect.mock.callCount(), 1);
  assert.match(errors[0], /连接超时/);
  await ble.connectBle();
  pending.resolve();
  oldDisconnect(id);
  await ticks();
  assert.equal(ble.getMode(), 'ble-native');
  assert.equal(disconnect.mock.callCount(), 1);
  assert.equal(subscribe.mock.callCount(), 1);
  assert.equal(errors.length, 1);
  assert.equal(completed.length, 1);
});

test('cancelling a stalled native priority request stops setup even if cleanup is stuck', async t => {
  const { ble, errors } = await setup(t, busy);
  const priority = Promise.withResolvers();
  const subscribe = t.mock.fn();
  const disconnect = t.mock.fn(() => new Promise(() => {}));
  installNative(t, {
    async initialize() {},
    async requestDevice() { return { deviceId: 'mock' }; },
    async connect() {},
    requestConnectionPriority: () => priority.promise,
    startNotifications: subscribe, disconnect,
  });
  const result = ble.connectBle();
  await flush();
  ble.disconnect();
  await result;
  assert.equal(disconnect.mock.callCount(), 1);
  priority.reject(new Error('priority unavailable'));
  await flush();
  assert.equal(subscribe.mock.callCount(), 0);
  assert.equal(ble.getMode(), 'disconnected');
  assert.deepEqual(errors, []);
});

test('native path passes a plugin timeout and locks locally even if disconnect stalls', async t => {
  const { ble, ticks, completed, errors } = await setup(t, busy);
  globalThis.isSecureContext = false;
  navigator.bluetooth = undefined;
  const pluginCalls = [];
  let notify, onDisconnect;
  installNative(t, {
    async initialize() {},
    requestDevice: t.mock.fn(async () => ({ deviceId: 'mock' })),
    async connect(id, listener) { onDisconnect = listener; },
    async requestConnectionPriority() {},
    async startNotifications(id, service, channel, listener) { notify = listener; },
    writeWithoutResponse(id, service, channel, view, options) {
      pluginCalls.push([id, view.byteLength, options.timeout]);
      return new Promise(() => {});
    },
    disconnect(id) {
      pluginCalls.push(['disconnect', id]);
      return new Promise(() => {});
    },
  });
  assert.equal(checkBleEnvironment().kind, 'native');
  assert.equal(globalThis.mockClient.requestDevice.mock.callCount(), 0);
  await ble.connectBle();
  assert.equal(ble.getMode(), 'ble-native');
  const oldNotify = notify, oldDisconnect = onDisconnect;
  notify(telemetryFrame(7));
  onDisconnect('mock');
  assert.equal(ble.getMode(), 'disconnected');
  assert.equal(ble.hasFreshTelemetry(), false);
  assert.match(errors.pop(), /蓝牙已断开/);
  await ble.connectBle();
  oldDisconnect('mock');
  oldNotify(telemetryFrame(8));
  assert.equal(ble.getMode(), 'ble-native');
  assert.equal(ble.getDiagnostics().lastRxMs, null);
  notify(telemetryFrame(254));
  notify(telemetryFrame(1));
  assert.equal(ble.getDiagnostics().sequenceGaps, 2);
  await ticks(7);
  assert.deepEqual(pluginCalls, [['mock', 13, 120], ['disconnect', 'mock']]);
  assert.equal(ble.getMode(), 'disconnected');
  assert.equal(completed.length, 0);
  assert.match(errors[0], /超时/);
  assert.equal(ble.getDiagnostics().writeFailures, 1);
  notify(telemetryFrame(5));
  assert.equal(ble.getDiagnostics().lastRxMs, 0);
  assert.equal(ble.getDiagnostics().sequenceGaps, 2);
});
