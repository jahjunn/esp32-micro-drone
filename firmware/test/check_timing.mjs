// Offline only. Node.js 24, no packages or serial device needed.
import { readFileSync } from 'node:fs';
import { parseArgs } from 'node:util';
import { analyzeLog } from './serial_log.mjs';

// Preserve the original strict API for verify.mjs and other callers.
export function checkTiming(log) {
  const { timing, issues } = analyzeLog(log);
  const first = issues.find(i => i.severity === 'error');
  if (first) throw new Error((first.line ? `line ${first.line}: ` : '') + first.message);
  const { windows, elapsedMs, ticks, hz, peaks } = timing;
  return { windows, elapsedMs, ticks, hz, ...peaks };
}

const help = `用法  node firmware/test/check_timing.mjs [--inspect] [--json] <文件>
  默认       检查校准完成、BLE 持续收包后的连续 10 分钟时序
  --inspect  诊断启动或短日志，可未连接 BLE，不给出时序通过结论
  --json     向标准输出写入含所有问题行号的 JSON
  --help     查看用法
只读 UTF-8 文件。退出码 0 表示无错误（可能有提示），1 表示检测到错误，2 表示参数或文件错误。`;

function printSummary(report) {
  const { mode, failed, board, init, bias, stat, timing: t, issues } = report;
  const inspect = mode === 'inspect';
  console.log(inspect ? '串口诊断 · 未执行 10 分钟验收' : '连续 BLE 时序筛查');
  if (board) console.log(`[BOARD] ${board}（板型、灯脚和贴装方向需实物确认）`);
  for (const message of new Set(init)) console.log('[INIT]', message);
  if (bias) console.log(`[CAL] 陀螺仪 FRD 零偏 X/Y/Z = ${bias.join(' / ')} rad/s`);
  if (inspect) {
    const missing = [!board && 'BOARD', !init.length && 'INIT', !bias && 'CAL',
      !stat.count && 'STAT', !t.windows && 'TIMING'].filter(Boolean);
    if (missing.length) console.log('未取得有效记录', missing.join('、'));
  }
  if (stat.count) {
    const { ranges, last } = stat;
    const range = key => `${ranges[key].min}~${ranges[key].max}`;
    const counts = Object.entries(stat.states).filter(([, n]) => n).map(([k, n]) => `${k}=${n}`);
    console.log(`[STAT] ${stat.count} 个快照  ${counts.join(' ')}  末次 ${last.state} cal=${last.cal}`);
    console.log(`  滤波电压 ${range('vbat')} V（最低 L${ranges.vbat.minLine}）  loop ${range('loop')} µs`);
    console.log(`  姿态范围 (°)  Roll ${range('roll')}  Pitch ${range('pitch')}  Yaw ${range('yaw')}`);
    console.log(`  BLE 未连接 ${stat.disconnected} 次快照  末次 rx=${last.ok}/${last.err}（有效/拒收）  快照间新增拒收 ${stat.newRxErrors}`);
  }
  if (t.windows) {
    console.log(`[TIMING] ${t.windows} 个窗口`, t.hz === null ? '无法计算连续均值' :
      `首末间 ${t.elapsedMs / 1000} s  ${t.ticks} 拍  ${t.hz.toFixed(2)} Hz  新增有效帧 ${t.received ?? '未知'}`);
    const peaks = Object.entries(t.peaks).map(([k, n]) =>
      k.replace('_max_us', '') + '=' + n + (t.peakLines[k] ? `@L${t.peakLines[k]}` : ''));
    console.log('  峰值 (µs)', peaks.join('  '));
    console.log('  故障合计', Object.entries(t.faults).map(([k, n]) => `${k}=${n}`).join('  '));
    if (t.accelRestarts !== null) console.log('  加速度波动导致校准重采', t.accelRestarts, '次');
    if (t.healthWindows) {
      console.log(`  最小剩余栈（字节，覆盖 ${t.healthWindows}/${t.windows} 窗口）`,
        Object.entries(t.stack).map(([k, s]) => `${k}=${s.min}@L${s.minLine}`).join('  '));
      console.log('  电压采样异常', Object.entries(t.voltage).map(([k, n]) => `${k}=${n}`).join('  '));
    }
  }
  // Keep long recordings readable. JSON retains every occurrence.
  const groups = Map.groupBy(issues, i => i.severity + ':' + i.code + (i.code === 'firmware' ? i.message : ''));
  for (const group of groups.values()) {
    const { severity, line, message } = group[0];
    const count = group.length > 1 ? `（共 ${group.length} 次，显示首条）` : '';
    console.log(severity === 'error' ? '[错误]' : '[提示]', line ? `L${line}` : '', message + count);
  }
  if (failed) console.log('[FAIL] 请对照原始日志复核');
  else if (!inspect) console.log('[PASS] 仅连续时序筛查通过');
}

if (import.meta.main) {
  try {
    const { values, positionals } = parseArgs({ allowPositionals: true, options: {
      inspect: { type: 'boolean' }, json: { type: 'boolean' }, help: { type: 'boolean' },
    } });
    if (values.help) console.log(help);
    else {
      if (positionals.length !== 1) throw new Error(help);
      const report = analyzeLog(readFileSync(positionals[0], 'utf8'), { inspect: values.inspect });
      if (values.json) console.log(JSON.stringify(report, null, 2));
      else printSummary(report);
      if (report.failed) process.exitCode = 1;
    }
  } catch (error) {
    console.error(error.message);
    process.exitCode = 2;
  }
}
