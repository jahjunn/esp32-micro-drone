// Offline decoder for the diagnostics emitted by firmware/src/main.cpp.
const states = ['LOCKED', 'ARMED', 'LOWBAT_WARN', 'LOWBAT_LAND', 'FAILSAFE'];
const peaks = ['period_max_us', 'exec_max_us', 'adc_max_us', 'imu_max_us', 'control_max_us', 'output_max_us'];
const faults = ['backlog_ticks', 'wait_timeouts', 'overruns', 'imu_errors', 'dt_clamps'];
const stacks = ['ctrl_stack_b', 'comm_stack_b'];
const voltage = ['vbat_zero', 'vbat_high', 'vbat_nonfinite'];
const health = [...stacks, ...voltage];
const required = ['window', 'uptime_ms', 'ble', 'rx_ok', 'samples', 'period_last_us', ...peaks, ...faults];
const zeroes = keys => Object.fromEntries(keys.map(k => [k, 0]));
const uint32 = n => Number.isInteger(n) && n >= 0 && n <= 0xffffffff;
const validDelta = n => n > 0 && n < 0x80000000;

// Older banners always said N16R8. Only [BOARD] identifies the build, never the hardware.
function boardDifferences(body, issue) {
  const match = /^v9 M1\.\.4=(\d+),(\d+),(\d+),(\d+) SDA=(\d+) SCL=(\d+) IMU=(0x[\dA-F]+) VBAT=(\d+) ratio=(\d+\.\d+) RGB=(\d+) IMU_CW=(\d+)(?: build=(?:N8|N16R8))?$/.exec(body);
  if (!match) return ['[BOARD] 字段不完整或版本与 v9 不符'];
  const expected = { M1: [1], M2: [2], M3: [6], M4: [4], SDA: [8], SCL: [9],
    IMU: ['0x68'], VBAT: [5], ratio: [2], RGB: [38, 48], IMU_CW: [0, 90] };
  const differences = [];
  for (const [i, [key, options]] of Object.entries(expected).entries()) {
    const actual = match[i + 1];
    if (key === 'ratio' && Number(actual) !== 2 && Number(actual) > 1.9 && Number(actual) < 2.1) {
      issue('ratio', `ratio=${actual}，标称倍率 2.000，请核对万用表校准记录`, true);
      continue;
    }
    if (!options.some(value => Number(value) === Number(actual)))
      differences.push(`${key}=${actual}，v9 基准为 ${options.join(' 或 ')}`);
  }
  return differences;
}

function parseTiming(body) {
  const row = Object.create(null);
  for (const pair of body.split(/\s+/)) {
    const match = /^(\w+)=(\d+)$/.exec(pair);
    if (!match || match[1] in row || !uint32(Number(match[2]))) throw new Error(`invalid field ${pair}`);
    row[match[1]] = Number(match[2]);
  }
  for (const key of required) if (!(key in row)) throw new Error(`missing ${key}`);
  if (row.ble > 1) throw new Error('invalid BLE flag');
  if ('cal_accel_restarts' in row && (!('ctrl_stack_b' in row) || row.cal_accel_restarts > row.samples))
    throw new Error('校准重采计数超出采样数或诊断字段截断');
  if (health.some(k => k in row)) {
    for (const k of health) if (!(k in row)) throw new Error(`missing ${k}`);
    if (voltage.reduce((n, k) => n + row[k], 0) > row.samples)
      throw new Error('电压异常次数超过采样数');
  }
  return row;
}

function parseStat(body) {
  const match = /^st=([0-4]) cal=([01]) vbat=(-?\d+\.\d+)V rpy=\((-?\d+\.\d+),\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\) loop=(\d+)us ble=([01]) rx=(\d+)\/(\d+)$/.exec(body);
  if (!match) return null;
  const [st, cal, vbat, roll, pitch, yaw, loop, ble, ok, err] = match.slice(1).map(Number);
  if (![vbat, roll, pitch, yaw].every(Number.isFinite) || loop > 65535 || !uint32(ok) || !uint32(err)) return null;
  return { state: states[st], cal, vbat, roll, pitch, yaw, loop, ble, ok, err };
}

function observe(ranges, key, value, line) {
  const range = ranges[key] ??= { min: value, max: value, minLine: line, maxLine: line };
  if (value < range.min) Object.assign(range, { min: value, minLine: line });
  if (value > range.max) Object.assign(range, { max: value, maxLine: line });
}

// Diagnostic mode keeps the same field and fault checks but allows a short,
// disconnected startup capture. It never reports a timing pass.
export function analyzeLog(log, { inspect = false } = {}) {
  const issues = [];
  const timing = { windows: 0, elapsedMs: 0, ticks: 0, hz: null, peaks: zeroes(peaks),
    peakLines: {}, faults: zeroes(faults), received: 0, healthWindows: 0, accelRestarts: null,
    stack: {}, voltage: zeroes(voltage) };
  const stat = { count: 0, states: zeroes(states), ranges: {}, disconnected: 0,
    calibrating: 0, last: null, newRxErrors: 0 };
  const init = [];
  let board = null, bias = null, previous, pending, continuous = true, seen = false;
  let line = 0;
  const issue = (code, message, warning = false) =>
    issues.push({ line, code, message, severity: warning ? 'warning' : 'error' });

  function recordTiming(row) {
    timing.windows++;
    if ((board?.includes(' build=') && !('ctrl_stack_b' in row)) ||
        (previous && ['ctrl_stack_b', 'cal_accel_restarts'].some(k => (k in previous) !== (k in row)))) {
      issue('timing', '诊断字段与启动配置或上一窗口不符，检查日志截断或混用固件版本');
    }
    if ('cal_accel_restarts' in row) {
      timing.accelRestarts = (timing.accelRestarts ?? 0) + row.cal_accel_restarts;
      if (row.cal_accel_restarts) issue('calMotion',
        `加速度波动导致校准重采 ${row.cal_accel_restarts} 次，检查机身是否静止及后续 cal=0`, inspect);
    }
    if ('ctrl_stack_b' in row) {
      timing.healthWindows++;
      for (const key of stacks) {
        observe(timing.stack, key, row[key], line);
        if (!row[key] || row[key] > 4096) issue('stack', `${key}=${row[key]}，核查任务栈余量与构建配置`);
      }
      for (const key of voltage) {
        timing.voltage[key] += row[key];
        if (row[key]) issue(key, `${key}=${row[key]}，核对供电、ADC 和分压`, inspect && key === 'vbat_zero');
      }
    }
    for (const key of faults) {
      timing.faults[key] += row[key];
      if (row[key]) issue(key, `${key}=${row[key]}`);
    }
    if (!row.ble) issue('ble', 'BLE 未连接', inspect);
    else if (!previous && !row.rx_ok) issue('noRx', 'BLE 已连接，尚无有效控制帧', inspect);
    if (!row.samples || !row.period_last_us || row.period_last_us > row.period_max_us ||
        !row.exec_max_us || row.exec_max_us >= 2500) {
      issue('budget', `empty or over-budget window #${row.window}, exec_max_us=${row.exec_max_us}`);
    }
    for (const k of peaks) {
      if (k !== 'period_max_us' && row[k] > row.exec_max_us) issue('peak', `inconsistent ${k}`);
      if (row[k] > timing.peaks[k]) {
        timing.peaks[k] = row[k];
        timing.peakLines[k] = line;
      }
    }
    // The first snapshot has no known start time. Its peaks and faults still count.
    if (previous) {
      const delta = (row.uptime_ms - previous.uptime_ms) >>> 0;
      const received = (row.rx_ok - previous.rx_ok) >>> 0;
      if (row.window !== ((previous.window + 1) >>> 0)) {
        issue('gap', `missing window or reboot (#${previous.window} → #${row.window})`);
        continuous = false;
      }
      if (!validDelta(delta)) {
        issue('clock', 'clock stalled or moved backwards');
        continuous = false;
      }
      if (received >= 0x80000000) {
        issue('rxReset', '有效帧计数回退，检查重启或日志顺序');
        timing.received = null;
      } else if (!received) {
        if (row.ble) issue('rx', 'BLE 已连接但有效帧未增加 (counter stalled)', inspect);
      } else if (timing.received !== null) {
        timing.received += received;
      }
      timing.elapsedMs += delta;
      timing.ticks += row.samples;
    }
    previous = pending = row;
  }

  function recordStat(row) {
    if (pending && (pending.ble !== row.ble || pending.rx_ok !== row.ok || row.loop > pending.exec_max_us)) {
      issue('snapshot', '[STAT] 与同一窗口的 [TIMING] 不一致，检查串口丢行或拼接');
    }
    if (!row.ble) {
      stat.disconnected++;
      if (!pending) issue('ble', 'BLE 未连接', inspect);
    }
    if (row.cal) {
      stat.calibrating++;
      issue('cal', '校准中，检查静止条件和后续 cal=0', inspect);
    }
    if (row.state === 'FAILSAFE' || row.state === 'LOWBAT_LAND' || row.state === 'LOWBAT_WARN')
      issue(row.state, `观察到 ${row.state}，对照当时的测试动作与供电记录`);
    if (row.vbat < 3.50 || row.vbat > 4.50)
      issue('vbat', `滤波电压 ${row.vbat} V，核对供电、分压和表读`, true);
    if (stat.last) {
      const delta = (row.err - stat.last.err) >>> 0;
      if (delta >= 0x80000000) issue('errReset', 'rx 错误计数回退，检查重启或日志顺序');
      else if (delta) {
        stat.newRxErrors += delta;
        issue('rxErr', `新增 ${delta} 个被拒控制帧，检查长度、校验和序号`, true);
      }
    }
    for (const key of ['vbat', 'roll', 'pitch', 'yaw', 'loop']) observe(stat.ranges, key, row[key], line);
    stat.count++;
    stat.states[row.state]++;
    stat.last = row;
  }

  for (const raw of log.split(/\r\n?|\n/)) {
    line++;
    // Ignore monitor timestamps and ANSI colours without changing source line numbers.
    const text = raw.replace(/\x1b\[[0-9;]*m/g, '').trim();
    if (text.includes('Lightweight UAV Boot') && seen) {
      issue('boot', '再次出现启动横幅，按单次启动分开分析');
      continuous = false;
    }
    const marker = /\[(BOARD|INIT|CAL|TIMING|STAT|ERR)\]\s*(.*)$/.exec(text);
    if (!marker) continue;
    const [, tag, body] = marker;
    seen = true;
    if (tag === 'ERR' || text.includes('[ERR]') || (tag === 'INIT' && /\bERROR\b/.test(body))) {
      issue('firmware', marker[0]);
    } else if (tag === 'BOARD') {
      if (board || timing.windows || stat.count || bias) {
        issue('boot', '重复或中途出现 [BOARD]，检查重启或日志拼接');
        continuous = false;
      }
      board = body;
      const differences = boardDifferences(body, issue);
      if (differences.length) issue('board', differences.join('。'));
    } else if (tag === 'INIT') {
      if (!body) issue('init', '[INIT] 内容缺失');
      else init.push(body);
    } else if (tag === 'CAL') {
      const match = /^Gyro calibration OK! Bias FRD \(rad\/s\): X=(-?\d+\.\d+) Y=(-?\d+\.\d+) Z=(-?\d+\.\d+)$/.exec(body);
      if (!match || !match.slice(1).map(Number).every(Number.isFinite)) issue('bias', '校准行不完整或零偏非有限值');
      else bias = match.slice(1).map(Number);
    } else if (tag === 'STAT') {
      const row = parseStat(body);
      if (row) recordStat(row);
      else issue('stat', '无效 [STAT]，检查截断、状态码和非有限值');
    } else if (tag === 'TIMING') {
      let row;
      try { row = parseTiming(body); }
      catch (e) {
        issue('timing', e.message);
        continuous = false;
        pending = undefined;
        continue;
      }
      recordTiming(row);
      continue;
    }
    pending = undefined;
  }

  line = null;
  if (!seen) issue('empty', '未找到固件日志，请检查文件和 UTF-8 编码');
  if (!continuous) {
    timing.elapsedMs = timing.ticks = timing.received = null;
  } else {
    if (!inspect && timing.elapsedMs < 600000)
      issue('short', `首末窗口只相隔 ${timing.elapsedMs / 1000} 秒，需连续记录至少 10 分钟 (10 minutes)`);
    if (timing.elapsedMs) {
      timing.hz = timing.ticks * 1000 / timing.elapsedMs;
      if (Math.abs(timing.hz - 400) > 4)
        issue('rate', `unexpected average rate ${timing.hz.toFixed(2)} Hz`, inspect);
    }
  }
  const failed = issues.some(i => i.severity === 'error');
  return { mode: inspect ? 'inspect' : 'timing', failed, board, init, bias, stat, timing, issues };
}
