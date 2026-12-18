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

test('native path passes a plugin timeout and locks locally even if disconnect stalls', async t => {
  const { ble, ticks, completed, errors } = await setup(t, busy);
  globalThis.isSecureContext = false;
  navigator.bluetooth = undefined;
  const pluginCalls = [];
  let notify, onDisconnect;
  mockProperty(t, globalThis, 'Capacitor', { isNativePlatform: () => true });
  mockProperty(t, globalThis, 'mockClient', {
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
  const hooks = registerHooks({
    resolve(name, context, next) {
      if (name !== '@capacitor-community/bluetooth-le') return next(name, context);
      return { shortCircuit: true, url: 'data:text/javascript,export const BleClient = globalThis.mockClient' };
    },
  });
  t.after(() => hooks.deregister());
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
