/**
 * main.ts —— 手柄主控制逻辑（连接虚拟双摇杆、物理手柄、安全联锁、微调 Trim 与 BLE 50Hz 引擎）
 */

import {
  type ControlInputState,
  type TelemetryState,
  FlightState,
  FLIGHT_STATE_LABELS,
  SAFETY_ARM_MAX_THROTTLE,
  SAFETY_VBAT_WARN_V,
  SAFETY_VBAT_LAND_V,
  formatHexFrame,
} from './protocol.ts';
import {
  CTRL_YAW_RATE_DPS,
  tiltLimitDeg,
  CTRL_VBAT_MAX_V,
  type GamepadThrottleMode,
  type SafetyEventReason,
  applyAxisDeadzone,
  buildControlInput,
  computeDirectThrottle,
  computeIncrementalThrottle,
  evaluateLifecycleSafety,
  isArmTiltAllowed,
} from './flight_logic.ts';
import { UavBleController, checkBleEnvironment, type ConnectionMode } from './ble_adapter.ts';
import { VirtualStick, GamepadPoller } from './joystick.ts';

// ==================== 控制状态变量 ====================
let isArmed = false;
let isKillLatch = false;
let armRequest: { timer: ReturnType<typeof setTimeout>; deadlineMs: number } | null = null;
let latestTelemetry: TelemetryState | null = null;
let sequenceAdvanced = false;
const ARM_CONFIRM_TIMEOUT_MS = 1500;
let splitThrottle = false;
let halfRate = false;
let prevKillBtnPressed = false;
let gamepadThrottleReady = true;
let heldYaw: { pointerId: number; button: HTMLButtonElement; direction: number } | null = null;
const TOUCH_YAW_INPUT = 0.5;

// 实体手柄左摇杆油门模式（默认增量稳态，适配 Xbox/PS 弹簧回中手柄；航模 USB 控可切直映）
let gamepadThrMode: GamepadThrottleMode = 'incremental';
let directThrEngaged = false;
let directWaitWarned = false;
let prevTelemState: FlightState = FlightState.LOCKED;
let simulatedDiagnostics = false;

// DOM 引用
const app = document.getElementById('app')!;
const armLabel = document.getElementById('arm-label')!;
const bleLabel = document.getElementById('ble-label')!;
const layoutLabel = document.getElementById('layout-label')!;
const rateLabel = document.getElementById('rate-label')!;
const layoutHelp = document.getElementById('layout-help')!;
const mode2Help = layoutHelp.textContent!;
const layoutButtons = ['layout-mode2', 'layout-split'].map(id => document.getElementById(id) as HTMLButtonElement);
const rateButtons = ['rate-standard', 'rate-half'].map(id => document.getElementById(id) as HTMLButtonElement);
const connDot = document.getElementById('conn-dot')!;
const connLabel = document.getElementById('conn-label')!;
const connectionDetail = document.getElementById('connection-detail')!;
const throttleFill = document.getElementById('throttle-fill')!;
const pitchFill = document.getElementById('pitch-fill')!;
const rollFill = document.getElementById('roll-fill')!;
const yawFill = document.getElementById('yaw-fill')!;
const checkStatus = document.getElementById('check-status')!;
const checkContext = document.getElementById('check-context')!;
const checkBluetooth = document.getElementById('check-bluetooth')!;
const checkTelemetry = document.getElementById('check-telemetry')!;
const checkArm = document.getElementById('check-arm')!;
const diagHz = document.getElementById('diag-hz')!;
const diagRateLabel = document.getElementById('diag-rate-label')!;
const diagStatus = document.getElementById('diag-status')!;
const diagRxHz = document.getElementById('diag-rx-hz')!;
const diagFailures = document.getElementById('diag-write-failures')!;
const diagGaps = document.getElementById('diag-seq-gaps')!;
const diagTxLabel = document.getElementById('diag-tx-label')!;
const diagLastTx = document.getElementById('diag-last-tx')!;
const diagLastRx = document.getElementById('diag-last-rx')!;
const flightStatePill = document.getElementById('flight-state-pill')!;
const vbatBox = document.getElementById('vbat-box')!;
const vbatVal = document.getElementById('vbat-val')!;
const txHzVal = document.getElementById('tx-hz-val')!;
const loopUsVal = document.getElementById('loop-us-val')!;

const btnBleConnect = document.getElementById('btn-ble-connect')!;
const btnSimToggle = document.getElementById('btn-sim-toggle')!;
const btnKill = document.getElementById('btn-kill')!;
const btnZeroThr = document.getElementById('btn-zero-thr')!;
const btnThrMode = document.getElementById('btn-thr-mode')!;
const btnArmToggle = document.getElementById('btn-arm-toggle')!;
const armHint = document.getElementById('arm-hint')!;
const btnSettings = document.getElementById('btn-settings')!;
const btnSettingsClose = document.getElementById('btn-settings-close')!;
const settingsDialog = document.getElementById('settings-dialog') as HTMLDialogElement;

const valThr = document.getElementById('val-thr')!;
const valYaw = document.getElementById('val-yaw')!;
const valPitch = document.getElementById('val-pitch')!;
const valRoll = document.getElementById('val-roll')!;

const horizonPlate = document.getElementById('horizon-plate')!;
const bankIndex = document.getElementById('bank-index')!;
const attRoll = document.getElementById('att-roll')!;
const attPitch = document.getElementById('att-pitch')!;
const attYaw = document.getElementById('att-yaw')!;

const motorIndicators = [1, 2, 3, 4].map(index => ({
  bar: document.getElementById(`m${index}-bar`)!,
  value: document.getElementById(`m${index}-value`)!,
}));

const hexFrameView = document.getElementById('hex-frame-view')!;
const gamepadRow = document.getElementById('gamepad-row')!;
const gamepadStatus = document.getElementById('gamepad-status')!;
const simToolbar = document.getElementById('sim-toolbar')!;
const simLink = document.getElementById('sim-link')!;
const simLinkStatus = document.getElementById('sim-link-status')!;
const simLinkButtons = simLink.querySelectorAll('button');
const simLinkHints = {
  control: '控制暂停 · 遥测继续',
  telemetry: '遥测暂停 · 控制继续',
  freeze: '序号冻结 · 收发继续',
  gap: '正在跳过 3 帧遥测',
};
const alertBanner = document.getElementById('alert-banner')!;

let alertTimeoutId: ReturnType<typeof setTimeout> | null = null;
let isConnectionAlert = false;
function showAlert(msg: string, connectionError = false): void {
  isConnectionAlert = connectionError;
  alertBanner.textContent = msg;
  alertBanner.style.display = 'block';
  if (alertTimeoutId !== null) clearTimeout(alertTimeoutId);
  alertTimeoutId = globalThis.setTimeout(() => {
    alertBanner.style.display = 'none';
  }, 3800);
}

// ==================== 手机体验：触觉反馈 / 屏幕常亮 / 全屏横屏 ====================
function buzz(pattern: number | number[]): void {
  try {
    navigator.vibrate?.(pattern);
  } catch {
    // 不支持振动的设备（如 iOS Safari）静默忽略
  }
}

interface WakeLockSentinelLike {
  addEventListener: (type: 'release', listener: () => void) => void;
}
let wakeLock: WakeLockSentinelLike | null = null;
async function keepScreenOn(): Promise<void> {
  // 锁屏/熄屏会让页面进入后台并触发安全急停，因此操控期间必须常亮
  try {
    const wl = (navigator as unknown as {
      wakeLock?: { request: (type: 'screen') => Promise<WakeLockSentinelLike> };
    }).wakeLock;
    if (wl && !wakeLock) {
      const sentinel = await wl.request('screen');
      wakeLock = sentinel;
      sentinel.addEventListener('release', () => {
        wakeLock = null;
      });
    }
  } catch {
    // 低电量模式 / 不支持时忽略
  }
}
window.addEventListener('pointerdown', () => void keepScreenOn(), { passive: true });
document.addEventListener('visibilitychange', () => {
  if (!document.hidden) void keepScreenOn();
});

async function toggleImmersive(): Promise<void> {
  try {
    if (document.fullscreenElement) {
      await document.exitFullscreen();
      return;
    }
    await document.documentElement.requestFullscreen({ navigationUI: 'hide' });
  } catch {
    // 不支持全屏（如 iPhone Safari）时忽略
  }
  try {
    await (screen.orientation as unknown as { lock?: (o: string) => Promise<void> }).lock?.('landscape');
  } catch {
    // 不支持锁定方向时，依靠竖屏提示层引导手动横屏
  }
}

// ==================== 触屏油门、姿态与偏航 ====================
const leftStick = new VirtualStick(
  document.getElementById('stick-left-zone')!,
  document.getElementById('stick-left-knob')!,
  { springY: false, touchEl: document.getElementById('stick-left-touch')! },
  updateStickReadouts
);

const rightStick = new VirtualStick(
  document.getElementById('stick-right-zone')!,
  document.getElementById('stick-right-knob')!,
  { springY: true, touchEl: document.getElementById('stick-right-touch')! },
  updateStickReadouts
);

function releaseTouchYaw(): void {
  heldYaw?.button.classList.remove('active');
  heldYaw = null;
}

for (const [id, direction] of [['yaw-left', -1], ['yaw-right', 1]] as const) {
  const button = document.getElementById(id) as HTMLButtonElement;
  button.addEventListener('pointerdown', (event) => {
    if (!splitThrottle || heldYaw || event.button !== 0 || isKillLatch) return;
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    leftStick.setYaw(0);
    heldYaw = { pointerId: event.pointerId, button, direction };
    button.classList.add('active');
    updateStickReadouts();
  });
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture'] as const) {
    button.addEventListener(type, (event) => {
      if (heldYaw?.button !== button || heldYaw.pointerId !== event.pointerId) return;
      releaseTouchYaw();
      updateStickReadouts();
    });
  }
}

// ==================== 组合当前控制输入（含死区、Expo 与 FRD 映射） ====================
function getCurrentControlInput(forDisplay = false): ControlInputState {
  if (!forDisplay) checkArmDeadline();
  const inhibitFlightInput = !forDisplay && isArmed &&
    (armRequest !== null || latestTelemetry?.state === FlightState.FAILSAFE);
  return buildControlInput(
    {
      throttle: inhibitFlightInput ? 0 : leftStick.getY(),
      yawRight: inhibitFlightInput ? 0 : (heldYaw ? heldYaw.direction * TOUCH_YAW_INPUT : leftStick.getX()),
      rollRight: inhibitFlightInput ? 0 : rightStick.getX(),
      pitchForward: inhibitFlightInput ? 0 : rightStick.getY(),
    },
    {
      armed: isArmed,
      kill: isKillLatch,
      halfRate,
      rollTrimDeg: 0.0,
      pitchTrimDeg: 0.0,
    }
  );
}

function setText(element: HTMLElement, text: string): void {
  if (element.textContent !== text) element.textContent = text;
}

function setStatus(element: HTMLElement, text: string, state = 'idle'): void {
  setText(element, text);
  if (element.dataset.state !== state) element.dataset.state = state;
}

function stateName(state: FlightState): string {
  return FLIGHT_STATE_LABELS[state].replace(/^.*\((.*)\)$/, '$1');
}

// 仅在保留两位小数会掩盖越界时显示毫伏精度。
function formatVoltage(v: number): string {
  const display = v.toFixed(2);
  const rounded = Number(display);
  const hiddenLimit = (v < SAFETY_VBAT_WARN_V && rounded >= SAFETY_VBAT_WARN_V) ||
    (v < SAFETY_VBAT_LAND_V && rounded >= SAFETY_VBAT_LAND_V) ||
    (v > CTRL_VBAT_MAX_V && rounded <= CTRL_VBAT_MAX_V);
  return `${hiddenLimit ? v.toFixed(3) : display} V`;
}

function renderAxis(fill: HTMLElement, value: number): void {
  fill.style.transform = `scaleX(${value})`;
}

function updateStickReadouts(): void {
  if (leftStick.isDragging()) directThrEngaged = false;
  const input = getCurrentControlInput(true);
  const tilt = tiltLimitDeg(input.halfRate);
  const throttlePct = input.throttle * 100;
  // 怠速边界附近显示到协议精度，避免 5.1% 被读成 5%。
  const digits = Math.abs(input.throttle - SAFETY_ARM_MAX_THROTTLE) < 0.01 ? 1 : 0;
  setText(valThr, `${throttlePct.toFixed(digits)}%`);
  setText(valYaw, `${Math.round(input.yaw * CTRL_YAW_RATE_DPS)}°/s`);
  setText(valPitch, `${(input.pitch * tilt).toFixed(1)}°`);
  setText(valRoll, `${(input.roll * tilt).toFixed(1)}°`);
  renderAxis(throttleFill, input.throttle);
  renderAxis(yawFill, input.yaw);
  renderAxis(pitchFill, input.pitch);
  renderAxis(rollFill, input.roll);
  updateArmHint();
}

function canChangeProfile(): boolean {
  return !isArmed && (bleController.getMode() === 'disconnected' ||
    (bleController.hasFreshTelemetry() && latestTelemetry?.state === FlightState.LOCKED));
}

function selectProfile(split: boolean, reduced: boolean): void {
  if (!canChangeProfile()) return;
  cancelArmHold();
  resetFlightInputs();
  splitThrottle = split;
  halfRate = reduced;
  leftStick.setHorizontalEnabled(!split);
  app.dataset.layout = split ? 'split' : 'mode2';
  document.getElementById('stick-left-panel')!.setAttribute('aria-label',
    split ? '左杆只调油门，按键转向' : '左杆，油门和偏航');
  layoutLabel.textContent = split ? '独立油门' : 'MODE 2';
  rateLabel.textContent = `${reduced ? '小舵量' : '标准'} ±${tiltLimitDeg(reduced)}°`;
  layoutHelp.textContent = split
    ? '左杆只调油门，松手保持。按住左转或右转控制机头，松手停止转向。右杆控制俯仰和横滚。'
    : mode2Help;
  layoutButtons.forEach((btn, i) => btn.setAttribute('aria-pressed', String(i === Number(split))));
  rateButtons.forEach((btn, i) => btn.setAttribute('aria-pressed', String(i === Number(reduced))));
  updateStickReadouts();
}

layoutButtons.forEach((btn, i) => btn.addEventListener('click', () => selectProfile(i === 1, halfRate)));
rateButtons.forEach((btn, i) => btn.addEventListener('click', () => selectProfile(splitThrottle, i === 1)));

function motorCommandsZero(telem: TelemetryState): boolean {
  return telem.motorPct.every(value => value === 0);
}

function armBlockReason({ fresh, sequenceStalled } = bleController.getDiagnostics()): string | null {
  const mode = bleController.getMode();
  const telem = latestTelemetry;
  if (mode === 'connecting') return '正在连接飞控';
  if (mode === 'disconnected') return '连接飞控或开启仿真';
  if (gamepadPoller.hasReadError) return '手柄读取异常 · 请检查连接';
  if (prevKillBtnPressed) return '先松开手柄急停键';
  if (!gamepadThrottleReady) return '先将手柄油门回中';
  if (telem?.unknownState !== undefined) return `未知状态码 ${telem.unknownState} · 请核对协议`;
  if (telem?.state === FlightState.FAILSAFE) return '飞控故障锁存 · 等待上锁确认';
  if (sequenceStalled) return '遥测冻结 · 等待序号更新';
  if (!telem || !fresh) return '等待飞控遥测';
  if (telem.state !== FlightState.LOCKED) return '等待飞控上锁确认';
  if (!motorCommandsZero(telem)) return '已上锁但电机指令非零';
  if (!sequenceAdvanced) return '等待遥测序号更新';
  if (leftStick.getY() > SAFETY_ARM_MAX_THROTTLE) return '先将油门降至 5% 以内';
  if (telem.vbatV < SAFETY_VBAT_WARN_V) return '电池低于 3.50 V · 禁止解锁';
  if (telem.vbatV > CTRL_VBAT_MAX_V) return '1S 电压异常 · 检查分压与采样';
  if (!isArmTiltAllowed(telem.rollDeg, telem.pitchDeg)) return '请放平机身 · 倾角过大';
  return null;
}

function updateArmHint(): void {
  const pending = armRequest !== null;
  const diagnostics = bleController.getDiagnostics();
  const { fresh, sequenceStalled } = diagnostics;
  const confirmed = isArmed && !pending && fresh && latestTelemetry?.state !== FlightState.FAILSAFE;
  if (!fresh && latestTelemetry) {
    if (!app.classList.contains('stale')) clearTelemetryDisplay();
    setText(flightStatePill, sequenceStalled ? '遥测冻结' : '遥测超时');
  }
  if (settingsDialog.open) updateProfileAvailability();
  let hint: string;
  let label = '长按 解锁';
  let warning = false;
  if (isArmed) {
    label = pending ? '长按 取消解锁' : '长按 上锁';
    if (pending) {
      hint = '等待飞控确认 · 请保持机身静止';
    } else if (latestTelemetry?.state === FlightState.FAILSAFE) {
      label = '长按 上锁复位';
      hint = latestTelemetry.unknownState !== undefined
        ? `未知状态码 ${latestTelemetry.unknownState} · 请确认停机` : '飞控故障锁存 · 请确认停机';
      warning = true;
    } else if (!fresh) {
      hint = sequenceStalled ? '遥测冻结 · 等待序号更新' : '飞控遥测超时';
      warning = true;
    } else if (latestTelemetry?.state === FlightState.LOWBAT_LAND) {
      hint = '低压保护已锁存 · 油门已受限';
      warning = true;
    } else {
      hint = latestTelemetry?.state === FlightState.LOWBAT_WARN ? '电池低压 · 请尽快降落'
        : leftStick.getY() <= SAFETY_ARM_MAX_THROTTLE ? '油门 ≤5% · 怠速区' : '飞控已确认解锁';
      warning = latestTelemetry?.state === FlightState.LOWBAT_WARN;
    }
  } else {
    const block = armBlockReason(diagnostics);
    warning = block !== null;
    hint = block ?? (isKillLatch ? '急停已锁存 · 长按重新解锁' : '保持机身静止 · 长按解锁');
  }
  setText(armHint, hint);
  if (settingsDialog.open) {
    // 与按下和长按完成时共用联锁。允许请求不代表飞控已确认解锁。
    const sim = bleController.getMode() === 'simulator';
    if (isArmed || warning || isKillLatch) {
      setStatus(checkArm, hint, warning || isKillLatch ? 'warning' : 'idle');
    } else {
      setStatus(checkArm, sim ? '仅仿真 · 可请求解锁' : '可发送解锁请求', sim ? 'sim' : 'active');
    }
  }
  setText(armLabel, label);
  armHint.classList.toggle('warn', warning);
  btnArmToggle.classList.toggle('armed', confirmed);
  // IMU 启动失败时固件持续报告 FAILSAFE，永远不会发 LOCKED。
  // 仅在本地已撤防且遥测确认四路停机时允许退出故障链路，解锁判断仍要求 LOCKED。
  const stoppedFault = latestTelemetry?.state === FlightState.FAILSAFE && motorCommandsZero(latestTelemetry);
  const switchingBlocked = isArmed ||
    ((fresh || sequenceStalled) && latestTelemetry?.state !== FlightState.LOCKED && !stoppedFault);
  btnBleConnect.toggleAttribute('disabled', switchingBlocked);
  btnSimToggle.toggleAttribute('disabled', switchingBlocked || bleController.getMode() === 'connecting');
  const pressed = String(confirmed);
  if (btnArmToggle.getAttribute('aria-pressed') !== pressed) {
    btnArmToggle.setAttribute('aria-pressed', pressed);
  }
}

function clearArmRequest(): void {
  if (armRequest) {
    clearTimeout(armRequest.timer);
    armRequest = null;
  }
}

function rejectArmRequest(): void {
  setArmedState(false);
  showAlert('解锁未获确认。请检查飞控状态，待飞控就绪后重试。');
}

// 定时器可能因事件循环阻塞而延迟，发包和接收确认前均核对截止时刻。
function checkArmDeadline(): void {
  if (armRequest && performance.now() >= armRequest.deadlineMs) rejectArmRequest();
}

function resetFlightInputs(): void {
  directThrEngaged = false;
  releaseTouchYaw();
  rightStick.resetAllAxes();
  leftStick.resetAllAxes();
}

// ==================== 紧急安全撤防 / 急停统一入口 ====================
function triggerEmergencyKill(msg = '已触发急停，油门已归零。'): void {
  cancelArmHold();
  if (settingsDialog.open) {
    settingsDialog.close();
  }
  buzz([120, 60, 120]);
  isKillLatch = true;
  setArmedState(false);
  void bleController.sendEmergencyKillBurst();
  showAlert(msg);
}

function handleSafetyEvent(reason: SafetyEventReason): void {
  cancelArmHold();
  const wasArmed = isArmed;
  const outcome = evaluateLifecycleSafety(reason, wasArmed);

  if (outcome.latchKill) {
    isKillLatch = true;
  }
  if (outcome.disarm) {
    if (outcome.alertMessage && settingsDialog.open) {
      settingsDialog.close();
    }
    setArmedState(false);
  } else if (outcome.zeroThrottle && outcome.releaseSpringAxes) {
    resetFlightInputs();
  }
  if (outcome.sendKillBurst) {
    void bleController.sendEmergencyKillBurst();
  }
  if (outcome.alertMessage) {
    showAlert(outcome.alertMessage);
  }
}

function renderMotorCommands(commands: TelemetryState['motorPct'] | null): void {
  motorIndicators.forEach(({ bar, value }, index) => {
    const percent = commands ? `${commands[index]}%` : '—';
    if (value.textContent === percent) return;
    bar.style.height = commands ? percent : '0%';
    value.textContent = percent;
  });
}

function clearTelemetryDisplay(): void {
  app.classList.add('stale');
  vbatVal.textContent = '— V';
  vbatBox.className = 'metric-box';
  flightStatePill.textContent = '等待遥测';
  flightStatePill.title = '';
  flightStatePill.className = 'state-pill state-warn';
  attRoll.textContent = attPitch.textContent = attYaw.textContent = '—';
  horizonPlate.style.transform = '';
  bankIndex.style.transform = '';
  renderMotorCommands(null);
  loopUsVal.textContent = '—';
}

function updateProfileAvailability(): void {
  const disabled = !canChangeProfile();
  for (const button of [...layoutButtons, ...rateButtons, btnThrMode]) {
    if (button.hasAttribute('disabled') !== disabled) button.toggleAttribute('disabled', disabled);
  }
}

function communicationTime(at: number | null, now: number): string {
  if (at === null) return '—';
  const clock = new Date(performance.timeOrigin + at).toTimeString().slice(0, 8);
  const age = Math.max(0, now - at);
  const ago = age < 1000 ? `${Math.floor(age)} ms` :
    age < 60000 ? `${(age / 1000).toFixed(1)} s` : `${Math.floor(age / 60000)} min`;
  return `${clock} · ${ago} 前`;
}

function updateSimLink(): void {
  const fault = bleController.getSimLinkFault();
  const running = fault !== null;
  setText(simLinkStatus, running ? simLinkHints[fault] : '演练后自动恢复');
  simLinkStatus.classList.toggle('running', running);
  for (const button of simLinkButtons) {
    if (button.disabled !== running) button.disabled = running;
  }
}

function updateBleCheck(): void {
  const mode = bleController.getMode();
  const env = checkBleEnvironment();
  const native = env.kind === 'native';
  if (mode === 'ble-web' || mode === 'ble-native') setStatus(checkStatus, 'BLE 已连接', 'active');
  else if (mode === 'connecting') setStatus(checkStatus, '正在连接');
  else if ('message' in env) setStatus(checkStatus, '环境受限', 'warning');
  else setStatus(checkStatus, '实机未连接');

  if (env.kind === 'insecure') {
    setStatus(checkContext, env.message, 'warning');
    setStatus(checkBluetooth, '切换地址后再检查');
    return;
  }
  setStatus(checkContext, native ? '原生 App' : '安全上下文');
  if (env.kind === 'unsupported') setStatus(checkBluetooth, env.message, 'warning');
  else setStatus(checkBluetooth, native ? '原生 BLE' : 'Web Bluetooth 可用');
}

function updateDiagnostics(): void {
  const mode = bleController.getMode();
  if (mode === 'simulator') updateSimLink();
  const { rxHz, writeFailures, sequenceGaps, lastTxMs, lastRxMs, stale, sequenceStalled } = bleController.getDiagnostics();
  const problem = stale ? '遥测超时' : sequenceStalled ? '遥测冻结' : null;
  const hasRecord = lastRxMs !== null || lastTxMs !== null || writeFailures > 0;
  const disconnected = mode === 'disconnected';
  let status = '等待遥测';
  let state = 'idle';
  if (disconnected) {
    status = '未连接';
    if (hasRecord) status = simulatedDiagnostics ? '上次仿真' : '上次 BLE';
  } else if (mode === 'connecting') {
    status = '连接中';
  } else if (problem) {
    status = problem;
    state = 'stale';
  } else if (simulatedDiagnostics) {
    status = '离线仿真';
    state = 'sim';
  } else if (lastRxMs !== null) {
    status = '正在接收';
    state = 'active';
  }
  setStatus(diagStatus, status, state);
  // 断开时诊断保留上一轮收发记录，自检只展示当前会话。
  if (disconnected || mode === 'connecting') {
    setStatus(checkTelemetry, disconnected ? '未连接' : '连接中');
  } else {
    const source = mode === 'simulator' ? '仿真' : 'BLE';
    const oldSequence = latestTelemetry && !sequenceAdvanced && latestTelemetry.state !== FlightState.FAILSAFE;
    const reading = problem ?? (!latestTelemetry ? '等待首帧' : oldSequence ? '序号未更新'
      : `${stateName(latestTelemetry.state)} · ${formatVoltage(latestTelemetry.vbatV)}`);
    const tone = problem ? 'stale' : oldSequence ? 'warning' : mode === 'simulator' ? 'sim' : 'idle';
    setStatus(checkTelemetry, `${source} · ${reading}`, tone);
  }
  setText(diagRxHz, rxHz === null ? '—' : `${rxHz} Hz`);
  setText(diagFailures, simulatedDiagnostics || (disconnected && !hasRecord) ? '—' : `${writeFailures} 次`);
  setText(diagGaps, lastRxMs === null ? '—' : `${sequenceGaps} 帧`);
  diagFailures.classList.toggle('attention', writeFailures > 0);
  diagGaps.classList.toggle('attention', sequenceGaps > 0);
  diagRxHz.classList.toggle('stalled', !!problem);
  diagLastRx.classList.toggle('stalled', stale);
  const now = performance.now();
  setText(diagLastTx, communicationTime(lastTxMs, now));
  setText(diagLastRx, communicationTime(lastRxMs, now));
}

// ==================== 初始化 BLE 与仿真控制器 ====================
const bleController = new UavBleController(getCurrentControlInput, {
  onModeChange: (mode: ConnectionMode, deviceName: string) => {
    // 重试或改用仿真时只撤下旧连接提示，保留急停、失焦等安全告警。
    if (isConnectionAlert && (mode === 'connecting' || mode === 'simulator')) {
      alertBanner.style.display = 'none';
    }
    latestTelemetry = null;
    sequenceAdvanced = false;
    clearTelemetryDisplay();
    prevTelemState = FlightState.LOCKED;
    connectionDetail.textContent = deviceName;
    connLabel.textContent = mode === 'simulator' ? '离线仿真' : deviceName;
    connLabel.title = deviceName;
    connDot.className = 'status-dot';
    if (mode !== 'disconnected') simulatedDiagnostics = mode === 'simulator';
    diagRateLabel.textContent = simulatedDiagnostics ? '仿真频率' : '本地写入';
    diagTxLabel.textContent = simulatedDiagnostics ? '最近发送' : '最近写入';
    btnSimToggle.textContent = mode === 'simulator' ? '停止离线仿真' : '开启离线仿真';
    btnSimToggle.setAttribute('aria-pressed', String(mode === 'simulator'));
    simLink.hidden = simToolbar.hidden = mode !== 'simulator';
    if (mode === 'ble-web' || mode === 'ble-native') {
      connDot.classList.add('online');
      bleLabel.textContent = '断开蓝牙';
    } else if (mode === 'simulator') {
      connDot.classList.add('sim');
      bleLabel.textContent = '连接蓝牙';
    } else {
      bleLabel.textContent = mode === 'connecting' ? '取消连接' : '连接蓝牙';
      flightStatePill.textContent = mode === 'connecting' ? '连接中' : '未连接';
      flightStatePill.className = 'state-pill state-locked';
      txHzVal.textContent = diagHz.textContent = '0 Hz';
      hexFrameView.textContent = '—';
      // 断线立即执行安全上锁与油门归零
      handleSafetyEvent('ble-disconnect');
    }
    updateArmHint();
    updateBleCheck();
    updateDiagnostics();
  },

  onTelemetry: (telem, advanced) => {
    sequenceAdvanced = advanced;
    checkArmDeadline();
    // 已知故障只能由前进的序号解除。迟到的上锁仍须撤销本地解锁位。
    if (!advanced && latestTelemetry?.state === FlightState.FAILSAFE && telem.state !== FlightState.FAILSAFE) {
      if (isArmed && telem.state === FlightState.LOCKED) setArmedState(false);
      updateArmHint();
      return;
    }
    latestTelemetry = telem;
    if (armRequest) {
      // 故障与矛盾读数立即撤回请求。重复或迟到帧不能确认解锁。
      if (telem.state === FlightState.FAILSAFE || (telem.state === FlightState.LOCKED && !motorCommandsZero(telem))) {
        rejectArmRequest();
      } else if (advanced && telem.state !== FlightState.LOCKED) {
        clearArmRequest();
        resetFlightInputs();
      }
    } else if (isArmed && telem.state === FlightState.LOCKED && prevTelemState !== FlightState.LOCKED) {
      // 飞控已上锁，停止发送解锁位，避免旧请求触发再次解锁。
      setArmedState(false);
      showAlert('飞控报告已上锁。重新解锁需再次长按。');
    }
    if (telem.state === FlightState.FAILSAFE && prevTelemState !== FlightState.FAILSAFE) {
      resetFlightInputs();
    }
    // 0. 进入故障/迫降态时手机强振提醒（只在状态跳变时触发一次）
    if (telem.state !== prevTelemState) {
      if (telem.state === FlightState.FAILSAFE || telem.state === FlightState.LOWBAT_LAND) {
        buzz([200, 80, 200, 80, 200]);
      } else if (telem.state === FlightState.LOWBAT_WARN) {
        buzz([100, 60, 100]);
      }
      prevTelemState = telem.state;
    }

    // 先处理上锁与故障，再决定是否显示读数。重复帧不能重新点亮过期仪表。
    if (!bleController.hasFreshTelemetry()) {
      updateArmHint();
      return;
    }
    app.classList.remove('stale');

    // 1. 更新安全状态徽章
    const waitingOnSequence = armRequest && !advanced;
    const stateLabel = waitingOnSequence ? '遥测序号未更新 · 等待确认' : FLIGHT_STATE_LABELS[telem.state];
    setText(flightStatePill, waitingOnSequence ? '等待确认' : stateName(telem.state));
    const tone = waitingOnSequence ? 'warn' : telem.state === FlightState.LOCKED ? 'locked'
      : telem.state === FlightState.ARMED ? 'armed'
      : telem.state === FlightState.LOWBAT_WARN ? 'warn' : 'failsafe';
    const stateClass = `state-pill state-${tone}`;
    if (flightStatePill.className !== stateClass) flightStatePill.className = stateClass;
    if (flightStatePill.title !== stateLabel) flightStatePill.title = stateLabel;

    setText(vbatVal, formatVoltage(telem.vbatV));
    vbatBox.classList.toggle('danger', telem.vbatV < SAFETY_VBAT_LAND_V || telem.vbatV > CTRL_VBAT_MAX_V);
    vbatBox.classList.toggle('warn', telem.vbatV >= SAFETY_VBAT_LAND_V && telem.vbatV < SAFETY_VBAT_WARN_V);
    setText(loopUsVal, bleController.getMode() === 'simulator' ? '—' : `${telem.loopUs} μs`);

    // FRD 右倾时地平线逆时针旋转，抬头时地平线下移。每 10° 移动表盘直径的 14%。
    setText(attRoll, `${telem.rollDeg.toFixed(1)}°`);
    setText(attPitch, `${telem.pitchDeg.toFixed(1)}°`);
    setText(attYaw, `${telem.yawDeg.toFixed(1)}°`);
    const pitchOffset = Math.max(-25, Math.min(25, telem.pitchDeg * 0.7));
    horizonPlate.style.transform = `rotate(${-telem.rollDeg}deg) translateY(${pitchOffset}%)`;
    horizonPlate.style.setProperty('--ladder-center', `${50 - 2 * pitchOffset}%`);
    bankIndex.style.transform = `rotate(${-telem.rollDeg}deg)`;

    renderMotorCommands(telem.motorPct);
    updateArmHint();
  },

  onTxFrame: (frame: Uint8Array, txRateHz: number) => {
    if (settingsDialog.open) hexFrameView.textContent = formatHexFrame(frame);
    setText(txHzVal, `${txRateHz} Hz`);
    setText(diagHz, txHzVal.textContent!);
  },

  onError: (msg, phase) => {
    if (phase === 'connect' && bleController.getMode() === 'disconnected') connectionDetail.textContent = msg;
    showAlert(msg, phase === 'connect');
  },
});

// ==================== 安全解锁联锁与急停按钮逻辑 ====================
function setArmedState(targetArmed: boolean): void {
  cancelArmHold();
  if (targetArmed) {
    const block = armBlockReason();
    if (block) {
      showAlert(block);
      return;
    }
    isKillLatch = false;
    alertBanner.style.display = 'none';
    isArmed = true;
    armRequest = {
      deadlineMs: performance.now() + ARM_CONFIRM_TIMEOUT_MS,
      timer: globalThis.setTimeout(rejectArmRequest, ARM_CONFIRM_TIMEOUT_MS),
    };
  } else {
    clearArmRequest();
    isArmed = false;
    resetFlightInputs();
  }
  updateArmHint();
}

// 键盘与触屏均需长按。记录按下时的意图，避免上锁途中状态变化反向触发解锁。
const ARM_HOLD_MS = 600;
let armHoldTimer: ReturnType<typeof setTimeout> | null = null;
let armPointer: number | null = null;

function cancelArmHold(): void {
  armPointer = null;
  if (armHoldTimer !== null) {
    clearTimeout(armHoldTimer);
    armHoldTimer = null;
  }
  btnArmToggle.classList.remove('holding');
}

function beginArmHold(pointerId: number | null = null): void {
  if (armHoldTimer !== null) return;
  const target = !isArmed;
  if (target) {
    const block = armBlockReason();
    if (block) {
      showAlert(block);
      return;
    }
  }
  armPointer = pointerId;
  btnArmToggle.classList.add('holding');
  armHoldTimer = globalThis.setTimeout(() => {
    armHoldTimer = null;
    btnArmToggle.classList.remove('holding');
    if (isArmed === target) return;
    setArmedState(target);
    buzz(isArmed ? [30, 40, 30] : [60]);
  }, ARM_HOLD_MS);
}
btnArmToggle.addEventListener('pointerdown', (e: PointerEvent) => {
  if (e.button !== 0 || armHoldTimer !== null) return;
  e.preventDefault();
  beginArmHold(e.pointerId);
});
// 触屏隐式捕获指针，滑出按钮时可能没有 pointerleave。
btnArmToggle.addEventListener('pointermove', (e) => {
  if (armPointer !== e.pointerId || armHoldTimer === null) return;
  const rect = btnArmToggle.getBoundingClientRect();
  if (e.clientX < rect.left || e.clientX > rect.right || e.clientY < rect.top || e.clientY > rect.bottom) {
    cancelArmHold();
  }
});
for (const evt of ['pointerup', 'pointercancel', 'pointerleave', 'lostpointercapture'] as const) {
  btnArmToggle.addEventListener(evt, (e) => {
    if (armPointer === e.pointerId) cancelArmHold();
  });
}
btnArmToggle.addEventListener('blur', cancelArmHold);
btnArmToggle.addEventListener('keydown', (e) => {
  if (e.key !== 'Enter') return;
  e.preventDefault();
  if (!e.repeat) beginArmHold();
});
btnArmToggle.addEventListener('keyup', (e) => {
  if (e.key === 'Enter') cancelArmHold();
});
btnArmToggle.addEventListener('contextmenu', (e: Event) => e.preventDefault());

document.getElementById('btn-fullscreen')!.addEventListener('click', () => {
  void toggleImmersive();
});
// 禁止整页长按弹出系统菜单（会打断触控并可能触发 blur）
document.addEventListener('contextmenu', (e: Event) => e.preventDefault());

// 双拇指打杆时额外的触点未必产生 click，急停在按下瞬间执行。键盘与辅助技术保留 click。
for (const button of [btnKill, document.getElementById('btn-dialog-kill')!]) {
  button.addEventListener('pointerdown', (event) => {
    if (event.button !== 0) return;
    event.preventDefault();
    triggerEmergencyKill();
  });
  button.addEventListener('click', (event) => {
    if (event.detail === 0) triggerEmergencyKill();
  });
}

// 状态 / 工具弹窗：关闭按钮、点遮罩背景、Esc 都可顺畅退出，彻底杜绝卡死
function releaseTouchControls(): void {
  cancelArmHold();
  releaseTouchYaw();
  rightStick.releaseSpringAxes();
  leftStick.releaseSpringAxes();
}

// 横竖屏切换后旧触点坐标不再有效。油门仍保持，重新落指不会跳变。
window.matchMedia('(orientation: portrait)').addEventListener('change', releaseTouchControls);

btnSettings.addEventListener('click', () => {
  releaseTouchControls();
  if (typeof settingsDialog.showModal === 'function') {
    settingsDialog.showModal();
  } else {
    settingsDialog.setAttribute('open', '');
  }
  updateArmHint();
  updateBleCheck();
  updateDiagnostics();
  settingsDialog.querySelector('.dialog-body')!.scrollTop = 0;
});

btnSettingsClose.addEventListener('click', () => {
  settingsDialog.close();
});

settingsDialog.addEventListener('click', (e: MouseEvent) => {
  if (e.target === settingsDialog) {
    settingsDialog.close();
  }
});

settingsDialog.addEventListener('cancel', (e: Event) => {
  e.preventDefault();
  settingsDialog.close();
  if (isArmed) {
    triggerEmergencyKill('键盘 Esc 触发紧急急停 (KILL)！');
  }
});

let zeroThrHintTimer: ReturnType<typeof setTimeout> | null = null;
btnZeroThr.addEventListener('click', () => {
  directThrEngaged = false;
  leftStick.setThrottleZero();
  btnZeroThr.textContent = '已归零 ✓';
  if (zeroThrHintTimer !== null) clearTimeout(zeroThrHintTimer);
  zeroThrHintTimer = globalThis.setTimeout(() => {
    btnZeroThr.textContent = '油门一键归零';
  }, 900);
});

function resetGamepadThrottle(): void {
  gamepadThrottleReady = true;
  directThrEngaged = false;
  directWaitWarned = false;
}

btnThrMode.addEventListener('click', () => {
  if (!canChangeProfile()) return;
  gamepadThrMode = gamepadThrMode === 'incremental' ? 'direct' : 'incremental';
  resetGamepadThrottle();
  btnThrMode.textContent = gamepadThrMode === 'incremental' ? '增量油门' : '直映油门';
});

btnBleConnect.addEventListener('click', () => {
  if (isArmed) return;
  const mode = bleController.getMode();
  if (mode === 'connecting' || mode === 'ble-web' || mode === 'ble-native') {
    bleController.disconnect();
  } else {
    void bleController.connectBle();
  }
});

btnSimToggle.addEventListener('click', () => {
  if (isArmed) return;
  if (bleController.getMode() === 'simulator') {
    bleController.disconnect();
  } else {
    bleController.startSimulator();
  }
});

// ==================== 仿真器测试栏按钮 ====================
document.getElementById('sim-vbat-39')!.addEventListener('click', () => bleController.setSimBatteryVoltage(3.95));
document.getElementById('sim-vbat-34')!.addEventListener('click', () => bleController.setSimBatteryVoltage(3.40));
document.getElementById('sim-vbat-32')!.addEventListener('click', () => bleController.setSimBatteryVoltage(3.20));
document.getElementById('sim-gust-tilt')?.addEventListener('click', () => bleController.triggerSimGustTilt());
document.getElementById('sim-crash-tilt')!.addEventListener('click', () => bleController.triggerSimTiltCrash());
for (const [id, run] of [
  ['sim-control-loss', () => bleController.interruptSimControl()],
  ['sim-telemetry-loss', () => bleController.interruptSimTelemetry()],
  ['sim-sequence-freeze', () => bleController.freezeSimSequence()],
  ['sim-telemetry-gap', () => bleController.skipSimTelemetryFrames()],
] as const) {
  document.getElementById(id)!.addEventListener('click', () => {
    run();
    updateSimLink();
  });
}

// ==================== E-04 页面切后台 / 失焦 / 离开页面 自动上锁 + 油门归零 + 急停 ====================
document.addEventListener('visibilitychange', () => {
  if (document.hidden) {
    handleSafetyEvent('visibility-hidden');
  }
});
window.addEventListener('blur', () => {
  handleSafetyEvent('window-blur');
});
window.addEventListener('pagehide', () => {
  handleSafetyEvent('pagehide');
});

// 笔记本键盘急停兜底：Esc 随时急停（弹窗未解锁时先关弹窗）；已解锁状态下空格键优先触发急停
window.addEventListener('keydown', (e: KeyboardEvent) => {
  if (e.code !== 'Escape' && e.code !== 'Space') return;
  e.preventDefault(); // 防止焦点落在解锁按钮时，空格产生原生 click 误解锁。
  if (e.repeat) return;
  if (e.code === 'Escape') {
    if (settingsDialog.open && !isArmed) {
      settingsDialog.close();
      return;
    }
    triggerEmergencyKill('键盘快捷键触发紧急急停 (KILL)！');
  } else if (e.code === 'Space' && isArmed) {
    triggerEmergencyKill('键盘空格触发紧急急停 (KILL)！');
  }
});

// ==================== 物理游戏手柄 (Web Gamepad API) 接入 ====================
const gamepadPoller = new GamepadPoller(
  (pad, dtSec) => {
    gamepadRow.hidden = false;
    setText(gamepadStatus, `手柄 · ${pad.id.slice(0, 16)}`);

    // 标准手柄映射：axes[0]=左X(Yaw), axes[1]=左Y(Throttle), axes[2]=右X(Roll), axes[3]=右Y(PitchForward)
    const lx = applyAxisDeadzone(pad.axes[0], 0.05);
    const rawLeftYUp = -pad.axes[1]; // 上推为正
    const rx = applyAxisDeadzone(pad.axes[2], 0.05);
    const ryForward = applyAxisDeadzone(-pad.axes[3], 0.05);

    const killPressed = pad.killPressed;
    const killEdge = killPressed && !prevKillBtnPressed;
    prevKillBtnPressed = killPressed;
    // 急停后不允许每帧轮询重新累积油门。直映模式仍须通过软接管。
    gamepadThrottleReady = !isKillLatch || gamepadThrMode === 'direct' || Math.abs(rawLeftYUp) <= 0.08;
    if (killEdge) {
      triggerEmergencyKill('实体手柄急停键 (B) 触发紧急停机！油门已归零并上锁。');
    }
    if (killPressed || isKillLatch) {
      updateArmHint();
      return;
    }

    // 右摇杆 (Roll / Pitch)：只要手指没在屏幕上拖拽，每帧显式同步（含死区显式写入 0.0！）
    if (!rightStick.isDragging()) {
      rightStick.setNormalized(rx, ryForward);
    }

    // 实体手柄保留 Mode 2。触屏操控优先，实体偏航回中时显式写入 0.0。
    if (!leftStick.isDragging()) {
      leftStick.setYaw(heldYaw ? 0 : lx);
      if (gamepadThrMode === 'incremental') {
        const nextThr = computeIncrementalThrottle(leftStick.getY(), rawLeftYUp, dtSec, 0.08);
        leftStick.setThrottle(nextThr);
      } else {
        const res = computeDirectThrottle(rawLeftYUp, leftStick.getY(), directThrEngaged);
        directThrEngaged = res.engaged;
        if (res.engaged) {
          directWaitWarned = false;
          leftStick.setThrottle(res.throttle);
        } else if (!directWaitWarned && isArmed) {
          directWaitWarned = true;
          showAlert('直映接管等待中。请将实体油门杆移至屏幕显示的当前油门位置。');
        }
      }
    }

    updateStickReadouts();
  },
  () => {
    prevKillBtnPressed = false;
    resetGamepadThrottle();
    gamepadRow.hidden = true;
    handleSafetyEvent('gamepad-disconnect');
  }
);

// 默认启动离线仿真闭环，方便打开页面即刻体验摇杆与安全状态机
updateStickReadouts();
bleController.startSimulator();
globalThis.setInterval(() => {
  updateArmHint();
  if (settingsDialog.open) updateDiagnostics();
}, 100);
