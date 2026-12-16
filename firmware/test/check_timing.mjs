// Offline check of a continuous BLE bench recording. Never opens a serial port.
import { readFileSync } from 'node:fs';

const peaks = ['period_max_us', 'exec_max_us', 'adc_max_us', 'imu_max_us', 'control_max_us', 'output_max_us'];
const faults = ['backlog_ticks', 'wait_timeouts', 'overruns', 'imu_errors', 'dt_clamps'];
const required = ['window', 'uptime_ms', 'ble', 'rx_ok', 'samples', 'period_last_us', ...peaks, ...faults];

export function checkTiming(log) {
  let previous, windows = 0, elapsedMs = 0, ticks = 0;
  const maxima = Object.fromEntries(peaks.map(k => [k, 0]));
  for (const [index, line] of log.split(/\r?\n/).entries()) {
    const fail = reason => { throw new Error(`line ${index + 1}: ${reason}`); };
    if (line.includes('[ERR]')) fail(line);
    const marker = line.indexOf('[TIMING]');
    if (marker < 0) continue;
    const row = Object.create(null);
    for (const pair of line.slice(marker + 8).trim().split(/\s+/)) {
      const match = /^(\w+)=(\d+)$/.exec(pair);
      if (!match || match[1] in row || Number(match[2]) > 0xffffffff) fail(`invalid field ${pair}`);
      row[match[1]] = Number(match[2]);
    }
    for (const key of required) if (!(key in row)) fail(`missing ${key}`);
    for (const key of faults) if (row[key]) fail(`${key}=${row[key]}`);
    if (row.ble !== 1 || !row.rx_ok) fail('no active BLE input');
    if (!row.samples || !row.period_last_us || row.period_last_us > row.period_max_us ||
        !row.exec_max_us || row.exec_max_us >= 2500) fail('empty or over-budget window');
    for (const k of peaks) {
      if (k !== 'period_max_us' && row[k] > row.exec_max_us) fail(`inconsistent ${k}`);
      maxima[k] = Math.max(maxima[k], row[k]);
    }
    if (previous) {
      if (row.window !== ((previous.window + 1) >>> 0)) fail('missing window or reboot');
      const delta = (row.uptime_ms - previous.uptime_ms) >>> 0;
      const received = (row.rx_ok - previous.rx_ok) >>> 0;
      if (!delta || delta >= 0x80000000 || !received || received >= 0x80000000)
        fail('clock or command counter stalled or moved backwards');
      elapsedMs += delta;
      ticks += row.samples;
    }
    previous = row;
    windows++;
  }
  if (elapsedMs < 600000) throw new Error(`only ${elapsedMs} ms recorded, need 10 minutes`);
  const hz = ticks * 1000 / elapsedMs;
  // Log consistency check only. A normal mean does not rule out jitter.
  if (Math.abs(hz - 400) > 4) throw new Error(`unexpected average rate ${hz} Hz`);
  return { windows, elapsedMs, ticks, hz, ...maxima };
}

if (import.meta.main) {
  try {
    if (!process.argv[2]) throw new Error('Usage: node firmware/test/check_timing.mjs bench.log');
    console.log('[TIMING SUMMARY]', checkTiming(readFileSync(process.argv[2], 'utf8')));
  } catch (error) {
    console.error('[FAIL]', error.message);
    process.exitCode = 1;
  }
}
