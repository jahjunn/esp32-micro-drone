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
import { UavBleController, type ConnectionMode } from './ble_adapter.ts';
import { VirtualStick, GamepadPoller } from './joystick.ts';

// ==================== 控制状态变量 ====================
let isArmed = false;
let isKillLatch = false;
let armRequestTimer: ReturnType<typeof setTimeout> | null = null;
let latestTelemetry: TelemetryState | null = null;
let lastTelemetryMs = 0;
const ARM_CONFIRM_TIMEOUT_MS = 1500;
const TELEMETRY_FRESH_MS = 500;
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
const diagHz = document.getElementById('diag-hz')!;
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

const m1Bar = document.getElementById('m1-bar')!;
const m2Bar = document.getElementById('m2-bar')!;
const m3Bar = document.getElementById('m3-bar')!;
const m4Bar = document.getElementById('m4-bar')!;
const motorValues = [1, 2, 3, 4].map((index) => document.getElementById(`m${index}-value`)!);

const hexFrameView = document.getElementById('hex-frame-view')!;
const gamepadRow = document.getElementById('gamepad-row')!;
const gamepadStatus = document.getElementById('gamepad-status')!;
const simToolbar = document.getElementById('sim-toolbar')!;
const alertBanner = document.getElementById('alert-banner')!;

let alertTimeoutId: ReturnType<typeof setTimeout> | null = null;
function showAlert(msg: string): void {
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
  const inhibitFlightInput = !forDisplay && isArmed &&
    (armRequestTimer !== null || latestTelemetry?.state === FlightState.FAILSAFE);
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
    (telemetryIsFresh() && latestTelemetry?.state === FlightState.LOCKED));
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

function telemetryIsFresh(): boolean {
  return latestTelemetry !== null && performance.now() - lastTelemetryMs <= TELEMETRY_FRESH_MS;
}

function armBlockReason(): string | null {
  const mode = bleController.getMode();
  const telem = latestTelemetry;
  if (mode === 'connecting') return '正在连接飞控';
  if (mode === 'disconnected') return '连接飞控或开启仿真';
  if (prevKillBtnPressed) return '先松开手柄急停键';
  if (!gamepadThrottleReady) return '先将手柄油门回中';
  if (!telem || !telemetryIsFresh()) return '等待飞控遥测';
  if (telem.state === FlightState.FAILSAFE) return '飞控故障锁存 · 等待上锁确认';
  if (telem.state !== FlightState.LOCKED) return '等待飞控上锁确认';
  if (leftStick.getY() > SAFETY_ARM_MAX_THROTTLE) return '先将油门降至 5% 以内';
  if (telem.vbatV < SAFETY_VBAT_WARN_V) return '电池低于 3.50 V · 禁止解锁';
  if (telem.vbatV > CTRL_VBAT_MAX_V) return '1S 电压异常 · 检查分压与采样';
  if (!isArmTiltAllowed(telem.rollDeg, telem.pitchDeg)) return '请放平机身 · 倾角过大';
  return null;
}

function updateArmHint(): void {
  const pending = armRequestTimer !== null;
  const fresh = telemetryIsFresh();
  const confirmed = isArmed && !pending && fresh && latestTelemetry?.state !== FlightState.FAILSAFE;
  if (!fresh && !app.classList.contains('stale')) clearTelemetryDisplay();
  if (settingsDialog.open) updateProfileAvailability();
  let hint: string;
  let label = '长按 解锁';
  let warning = false;
  if (isArmed) {
    label = pending ? '长按 取消解锁' : '长按 上锁';
    if (pending) {
      hint = '等待飞控确认 · 请保持机身静止';
    } else if (!fresh) {
      hint = '飞控遥测超时';
      warning = true;
    } else if (latestTelemetry?.state === FlightState.FAILSAFE) {
      label = '长按 上锁复位';
      hint = '飞控故障锁存 · 电机已停机';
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
    const block = armBlockReason();
    warning = block !== null;
    hint = block ?? (isKillLatch ? '急停已锁存 · 长按重新解锁' : '保持机身静止 · 长按解锁');
  }
  setText(armHint, hint);
  setText(armLabel, label);
  armHint.classList.toggle('warn', warning);
  btnArmToggle.classList.toggle('armed', confirmed);
  // IMU 启动失败时固件持续报告 FAILSAFE，永远不会发 LOCKED。
  // 仅在本地已撤防且遥测确认四路停机时允许退出故障链路，解锁判断仍要求 LOCKED。
  const stoppedFault = latestTelemetry?.state === FlightState.FAILSAFE &&
    latestTelemetry.motorPct.every(value => value === 0);
  const switchingBlocked = isArmed || bleController.getMode() === 'connecting' ||
    (fresh && latestTelemetry?.state !== FlightState.LOCKED && !stoppedFault);
  btnBleConnect.toggleAttribute('disabled', switchingBlocked);
  btnSimToggle.toggleAttribute('disabled', switchingBlocked);
  const pressed = String(confirmed);
  if (btnArmToggle.getAttribute('aria-pressed') !== pressed) {
    btnArmToggle.setAttribute('aria-pressed', pressed);
  }
}

function clearArmRequest(): void {
  if (armRequestTimer !== null) {
    clearTimeout(armRequestTimer);
    armRequestTimer = null;
  }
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

function clearTelemetryDisplay(): void {
  app.classList.add('stale');
  vbatVal.textContent = '— V';
  vbatBox.className = 'metric-box';
  flightStatePill.textContent = latestTelemetry ? '遥测超时' : '等待遥测';
  flightStatePill.title = '';
  flightStatePill.className = 'state-pill state-warn';
  attRoll.textContent = attPitch.textContent = attYaw.textContent = '—';
  horizonPlate.style.transform = '';
  bankIndex.style.transform = '';
  m1Bar.style.height = m2Bar.style.height = m3Bar.style.height = m4Bar.style.height = '0%';
  motorValues.forEach((element) => { element.textContent = '—'; });
  loopUsVal.textContent = '—';
}

function updateProfileAvailability(): void {
  const disabled = !canChangeProfile();
  for (const button of [...layoutButtons, ...rateButtons, btnThrMode]) {
    if (button.hasAttribute('disabled') !== disabled) button.toggleAttribute('disabled', disabled);
  }
}

// ==================== 初始化 BLE 与仿真控制器 ====================
const bleController = new UavBleController(getCurrentControlInput, {
  onModeChange: (mode: ConnectionMode, deviceName: string) => {
    latestTelemetry = null;
    clearTelemetryDisplay();
    prevTelemState = FlightState.LOCKED;
    connectionDetail.textContent = deviceName;
    connLabel.textContent = mode === 'simulator' ? '离线仿真' : deviceName;
    connLabel.title = deviceName;
    connDot.className = 'status-dot';
    btnSimToggle.textContent = mode === 'simulator' ? '停止离线仿真' : '开启离线仿真';
    btnSimToggle.setAttribute('aria-pressed', String(mode === 'simulator'));
    if (mode === 'ble-web' || mode === 'ble-native') {
      connDot.classList.add('online');
      bleLabel.textContent = '断开蓝牙';
      simToolbar.style.display = 'none';
    } else if (mode === 'simulator') {
      connDot.classList.add('sim');
      bleLabel.textContent = '连接蓝牙';
      simToolbar.style.display = 'flex';
    } else {
      bleLabel.textContent = mode === 'connecting' ? '连接中…' : '连接蓝牙';
      simToolbar.style.display = 'none';
      flightStatePill.textContent = mode === 'connecting' ? '连接中' : '未连接';
      flightStatePill.className = 'state-pill state-locked';
      txHzVal.textContent = diagHz.textContent = '0 Hz';
      hexFrameView.textContent = '—';
      // 断线立即执行安全上锁与油门归零
      handleSafetyEvent('ble-disconnect');
    }
    updateArmHint();
  },

  onTelemetry: (telem: TelemetryState) => {
    latestTelemetry = telem;
    if (app.classList.contains('stale')) app.classList.remove('stale');
    lastTelemetryMs = performance.now();
    if (armRequestTimer !== null && telem.state !== FlightState.LOCKED) {
      clearArmRequest();
      resetFlightInputs();
    } else if (isArmed && armRequestTimer === null && telem.state === FlightState.LOCKED && prevTelemState !== FlightState.LOCKED) {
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

    // 1. 更新安全状态徽章
    const stateLabel = FLIGHT_STATE_LABELS[telem.state];
    setText(flightStatePill, stateLabel.replace(/^.*\((.*)\)$/, '$1'));
    const tone = telem.state === FlightState.LOCKED ? 'locked'
      : telem.state === FlightState.ARMED ? 'armed'
      : telem.state === FlightState.LOWBAT_WARN ? 'warn' : 'failsafe';
    const stateClass = `state-pill state-${tone}`;
    if (flightStatePill.className !== stateClass) flightStatePill.className = stateClass;
    if (flightStatePill.title !== stateLabel) flightStatePill.title = stateLabel;

    setText(vbatVal, `${telem.vbatV.toFixed(2)} V`);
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

    // 5. 更新 4 路电机柱状条
    m1Bar.style.height = `${telem.motorPct[0]}%`;
    m2Bar.style.height = `${telem.motorPct[1]}%`;
    m3Bar.style.height = `${telem.motorPct[2]}%`;
    m4Bar.style.height = `${telem.motorPct[3]}%`;
    motorValues.forEach((element, index) => {
      setText(element, `${Math.round(telem.motorPct[index])}%`);
    });
    updateArmHint();
  },

  onTxFrame: (frame: Uint8Array, txRateHz: number) => {
    if (settingsDialog.open) hexFrameView.textContent = formatHexFrame(frame);
    setText(txHzVal, `${txRateHz} Hz`);
    setText(diagHz, txHzVal.textContent!);
  },

  onError: (msg: string) => {
    showAlert(msg);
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
    armRequestTimer = globalThis.setTimeout(() => {
      setArmedState(false);
      showAlert('解锁未获确认。请保持机身平放静止，待飞控就绪后重试。');
    }, ARM_CONFIRM_TIMEOUT_MS);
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
  updateProfileAvailability();
  if (typeof settingsDialog.showModal === 'function') {
    settingsDialog.showModal();
  } else {
    settingsDialog.setAttribute('open', '');
  }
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

btnThrMode.addEventListener('click', () => {
  if (!canChangeProfile()) return;
  gamepadThrMode = gamepadThrMode === 'incremental' ? 'direct' : 'incremental';
  gamepadThrottleReady = true;
  directThrEngaged = false;
  directWaitWarned = false;
  btnThrMode.textContent = gamepadThrMode === 'incremental' ? '增量油门' : '直映油门';
});

btnBleConnect.addEventListener('click', () => {
  if (isArmed) return;
  const mode = bleController.getMode();
  if (mode === 'ble-web' || mode === 'ble-native') {
    bleController.disconnect();
  } else {
    bleController.connectBle();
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
document.getElementById('sim-control-loss')!.addEventListener('click', () => bleController.interruptSimControl());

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
    e.preventDefault();
    triggerEmergencyKill('键盘快捷键触发紧急急停 (KILL)！');
  } else if (e.code === 'Space' && isArmed) {
    e.preventDefault();
    triggerEmergencyKill('键盘空格触发紧急急停 (KILL)！');
  }
});

// ==================== 物理游戏手柄 (Web Gamepad API) 接入 ====================
new GamepadPoller(
  (pad: Gamepad, dtSec: number) => {
    gamepadRow.hidden = false;
    setText(gamepadStatus, `手柄 · ${pad.id.slice(0, 16)}`);

    // 标准手柄映射：axes[0]=左X(Yaw), axes[1]=左Y(Throttle), axes[2]=右X(Roll), axes[3]=右Y(PitchForward)
    const lx = applyAxisDeadzone(pad.axes[0] ?? 0, 0.05);
    const rawLeftYUp = -(pad.axes[1] ?? 0); // 上推为正
    const rx = applyAxisDeadzone(pad.axes[2] ?? 0, 0.05);
    const ryForward = applyAxisDeadzone(-(pad.axes[3] ?? 0), 0.05);

    const killPressed = Boolean(pad.buttons[1]?.pressed);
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
      leftStick.setYaw(heldYaw || rightStick.isDragging() ? 0 : lx);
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
    gamepadThrottleReady = true;
    directThrEngaged = false;
    directWaitWarned = false;
    gamepadRow.hidden = true;
    handleSafetyEvent('gamepad-disconnect');
  }
);

// 默认启动离线仿真闭环，方便打开页面即刻体验摇杆与安全状态机
updateStickReadouts();
bleController.startSimulator();
globalThis.setInterval(updateArmHint, 100);
