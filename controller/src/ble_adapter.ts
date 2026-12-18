/**
 * ble_adapter.ts —— 跨平台低延迟蓝牙传输适配层（Web Bluetooth + Capacitor Native BLE + 离线飞控仿真器）
 *
 * 【核心设计】：
 * 1. 自动识别运行环境：
 *    - 若在 Capacitor 原生壳（Android / iOS App）中运行，通过 Capacitor BLE 插件调用原生蓝牙（支持 requestConnectionPriority HIGH）；
 *    - 若在桌面/安卓 Chrome/Edge 浏览器中运行，调用标准 Web Bluetooth API (`navigator.bluetooth`)；
 *    - 提供“离线飞控仿真模式 (SIM)”：内部复用 `QuadSimulator`，严格复刻 `safety.h` 与 `mixer.h` 物理规律。
 *
 * 2. 每 20ms 采样最新控制量，普通写入未完成时跳过本拍。急停单独处理。
 */

import {
  type ControlInputState,
  type TelemetryState,
  UAV_BLE_DEVICE_NAME,
  UAV_BLE_SERVICE_UUID,
  UAV_BLE_CHAR_CTRL_UUID,
  UAV_BLE_CHAR_TELEM_UUID,
  PROTOCOL_TELEM_FRAME_SIZE,
  protocolCrc8,
  encodeControlFrame,
  readLocalControlFrame,
  decodeTelemetryFrame,
} from './protocol.ts';
import { QuadSimulator, SAFETY_TIMEOUT_MS } from './flight_logic.ts';

// 地面站的初始故障判据，待真机复核。与飞控的指令包龄保护独立。
const WRITE_TIMEOUT_MS = 120;
const MAX_CONSECUTIVE_FAILURES = 5;
export const TELEMETRY_FRESH_MS = 500;
const RATE_WINDOW_MS = 500;
// 对应 firmware/src/config.h 的 TELEM_TASK_PERIOD_MS。静默半圈后无法判断序号方向。
const SEQUENCE_REBASE_MS = 128 * 50;
const SIM_LINK_INTERRUPTION_MS = 1500;

type SimLinkFault =
  | { kind: 'control' | 'telemetry'; untilMs: number }
  | { kind: 'gap'; framesLeft: number };

export type ConnectionMode = 'disconnected' | 'connecting' | 'ble-web' | 'ble-native' | 'simulator';

export interface BleAdapterCallbacks {
  onModeChange: (mode: ConnectionMode, deviceName: string) => void;
  onTelemetry: (telem: TelemetryState, sequenceAdvanced: boolean) => void;
  // BLE 仅在本地写入完成后回调。频率只统计周期帧，无法确认对端收包。
  onTxFrame: (frame: Uint8Array, txRateHz: number) => void;
  onError: (msg: string) => void;
}

// 兼容 TS 5.0~5.8+ 的二进制写入缓冲类型，规避 TS 5.7+ Uint8Array<ArrayBufferLike> 与 BufferSource 的泛型冲突
type BleWriteBuffer = ArrayBuffer | ArrayBufferView;

interface WebBleCharacteristic extends EventTarget {
  writeValueWithoutResponse?: (val: BleWriteBuffer) => Promise<void>;
  writeValue: (val: BleWriteBuffer) => Promise<void>;
  startNotifications: () => Promise<WebBleCharacteristic>;
  value?: DataView;
}

interface WebBleGattServer {
  connected: boolean;
  connect: () => Promise<{
    getPrimaryService: (uuid: string) => Promise<{
      getCharacteristic: (uuid: string) => Promise<WebBleCharacteristic>;
    }>;
  }>;
  disconnect: () => void;
}

interface WebBleDevice extends EventTarget {
  name?: string;
  gatt?: WebBleGattServer;
}

interface WebBluetooth {
  requestDevice: (options: unknown) => Promise<WebBleDevice>;
}

// 只读取运行环境。选择设备和申请权限仍由用户点击连接触发。
export function checkBleEnvironment() {
  const cap = (globalThis as typeof globalThis & {
    Capacitor?: { isNativePlatform?: () => boolean };
  }).Capacitor;
  if (typeof cap?.isNativePlatform === 'function' && cap.isNativePlatform()) return { kind: 'native' } as const;
  if (globalThis.isSecureContext !== true) {
    return { kind: 'insecure', message: '请使用 HTTPS 或本机 localhost' } as const;
  }
  const bluetooth = (globalThis.navigator as Navigator & { bluetooth?: WebBluetooth })?.bluetooth;
  if (typeof bluetooth?.requestDevice !== 'function') {
    return { kind: 'unsupported', message: '请换用支持 Web Bluetooth 的浏览器' } as const;
  }
  return { kind: 'web', bluetooth } as const;
}

interface CapacitorBleClientLike {
  disconnect: (deviceId: string) => Promise<void>;
  writeWithoutResponse: (
    deviceId: string,
    service: string,
    characteristic: string,
    value: DataView,
    options: { timeout: number }
  ) => Promise<void>;
}

// 每次连接独立统计。只观察解码结果，不过滤送往操控界面的遥测。
class LinkDiagnostics {
  writeFailures = 0;
  lastTxMs: number | null = null;
  private lastRxMs: number | null = null;
  private lastSeq: number | null = null;
  private sequenceGaps = 0;
  private windowStartMs = 0;
  private intervals = 0;
  private rxHz: number | null = null;

  receive(seq: number): boolean {
    const now = performance.now();
    const elapsed = this.lastRxMs === null ? Infinity : now - this.lastRxMs;
    // 8 位序号按半圈判断前进方向。重复或迟到帧不回退基准。
    const delta = this.lastSeq === null || elapsed >= SEQUENCE_REBASE_MS
      ? 1 : (seq - this.lastSeq) & 0xff;
    const advanced = delta > 0 && delta < 128;
    if (advanced) {
      this.sequenceGaps += delta - 1;
      this.lastSeq = seq;
    }

    this.lastRxMs = now;
    if (elapsed > TELEMETRY_FRESH_MS) {
      this.windowStartMs = now;
      this.intervals = 0;
      this.rxHz = null;
    } else {
      this.intervals++;
      const duration = now - this.windowStartMs;
      if (duration >= RATE_WINDOW_MS) {
        this.rxHz = Math.round(this.intervals * 1000 / duration);
        this.windowStartMs = now;
        this.intervals = 0;
      }
    }
    return advanced;
  }

  isFresh(): boolean {
    return this.lastRxMs !== null && performance.now() - this.lastRxMs <= TELEMETRY_FRESH_MS;
  }

  snapshot(active: boolean) {
    const stale = this.lastRxMs !== null && !this.isFresh();
    return {
      rxHz: !active || stale ? 0 : this.rxHz,
      writeFailures: this.writeFailures,
      sequenceGaps: this.sequenceGaps,
      lastRxMs: this.lastRxMs,
      lastTxMs: this.lastTxMs,
      stale: active && stale,
    };
  }
}

export class UavBleController {
  private mode: ConnectionMode = 'disconnected';
  private connectionEpoch = 0; // 使已取消连接的异步结果失效
  private deviceName = '未连接';
  private callbacks: BleAdapterCallbacks;
  private diagnostics = new LinkDiagnostics();

  // Web Bluetooth 句柄
  private webDevice: WebBleDevice | null = null;
  private webCtrlChar: WebBleCharacteristic | null = null;
  private webListeners: AbortController | null = null;

  // Capacitor Native BLE 句柄
  private capBle: CapacitorBleClientLike | null = null;
  private capDeviceId: string | null = null;

  // 50Hz 定时发送引擎状态
  private txTimerId: ReturnType<typeof setInterval> | null = null;
  private txSeq = 0;
  private txInFlight: { done: Promise<boolean>; superseded: boolean } | null = null;
  private killBurstActive = false;
  private consecutiveFailures = 0;
  private txCountInWindow = 0;
  private txWindowStartMs = performance.now();
  private measuredTxHz = 0;

  // 离线飞控仿真器实例与遥测序号
  private sim = new QuadSimulator();
  private simSeq = 0;
  private simLinkFault: SimLinkFault | null = null;
  private simLastRxMs = -Infinity;
  private simLastCommand: ControlInputState = {
    throttle: 0, roll: 0, pitch: 0, yaw: 0, armed: false, kill: false, halfRate: false,
  };

  private getInputCallback: () => ControlInputState;

  constructor(getInput: () => ControlInputState, callbacks: BleAdapterCallbacks) {
    this.getInputCallback = getInput;
    this.callbacks = callbacks;
  }

  public getMode(): ConnectionMode {
    return this.mode;
  }

  public getDeviceName(): string {
    return this.deviceName;
  }

  private get active(): boolean {
    return this.mode !== 'disconnected' && this.mode !== 'connecting';
  }

  public hasFreshTelemetry(): boolean {
    return this.active && this.diagnostics.isFresh();
  }

  public getDiagnostics() {
    return this.diagnostics.snapshot(this.active);
  }

  public setSimBatteryVoltage(v: number): void {
    this.sim.vbatV = v;
  }

  public interruptSimControl(): void {
    this.interruptSimLink('control');
  }

  public interruptSimTelemetry(): void {
    this.interruptSimLink('telemetry');
  }

  private interruptSimLink(kind: 'control' | 'telemetry'): void {
    if (this.mode !== 'simulator' || this.simLinkFault) return;
    this.simLinkFault = { kind, untilMs: performance.now() + SIM_LINK_INTERRUPTION_MS };
  }

  public skipSimTelemetryFrames(): void {
    if (this.mode !== 'simulator' || this.simLinkFault) return;
    this.simLinkFault = { kind: 'gap', framesLeft: 3 };
  }

  public getSimLinkFault(): SimLinkFault['kind'] | null {
    return this.simLinkFault?.kind ?? null;
  }

  /**
   * 注入 75° 中度阵风冲击（验证 E-02：60°~110° 窗口保留 45% 油门自稳救机）
   */
  public triggerSimGustTilt(): void {
    if (this.mode === 'simulator') {
      this.sim.rollDeg = 75.0;
    }
  }

  /**
   * 注入 >110° 极端倒扣翻机（验证 E-02：>110° 单拍直切 FAILSAFE 切断电机）
   */
  public triggerSimTiltCrash(): void {
    if (this.mode === 'simulator') {
      this.sim.rollDeg = 120.0;
    }
  }

  /**
   * 连接真实 ESP32-S3 BLE 飞控（自动判断 Capacitor 原生 App 或 Web Bluetooth）
   */
  public async connectBle(): Promise<void> {
    const env = checkBleEnvironment();
    if ('message' in env) {
      this.callbacks.onError(`无法连接蓝牙。${env.message}。`);
      return;
    }
    this.disconnect();
    this.setMode('connecting', `正在搜索 ${UAV_BLE_DEVICE_NAME}...`);
    const epoch = this.connectionEpoch;

    try {
      if (env.kind === 'native') {
        await this.connectCapacitorNative(epoch);
      } else {
        await this.connectWebBluetooth(epoch, env.bluetooth);
      }
    } catch (err: unknown) {
      if (epoch !== this.connectionEpoch) return;
      this.disconnect();
      const msg = err instanceof Error ? err.message : String(err);
      if (!msg.includes('cancelled') && !msg.includes('User cancelled')) {
        this.callbacks.onError(`蓝牙连接失败: ${msg}`);
      }
    }
  }

  /**
   * 开启离线交互仿真，验证安全状态与混控规则（姿态动力学为简化模型）
   */
  public startSimulator(): void {
    this.disconnect();
    this.sim.reset();
    this.simSeq = 0;
    this.simLastRxMs = -Infinity;
    this.simLastCommand = { ...this.simLastCommand, armed: false, throttle: 0 };
    this.setMode('simulator', `${UAV_BLE_DEVICE_NAME} (仿真闭环)`);
    this.start50HzLoop();
  }

  private resetLink(): void {
    this.connectionEpoch++;
    this.stop50HzLoop();
    this.simLinkFault = null;
    this.webListeners?.abort();
    this.webListeners = null;
    this.webDevice = null;
    this.webCtrlChar = null;
    this.capBle = null;
    this.capDeviceId = null;
  }

  public disconnect(): void {
    // 先使旧回调失效，主动断开时不误报异常断链。
    const { webDevice, capBle, capDeviceId } = this;
    this.resetLink();
    if (webDevice?.gatt?.connected) {
      try {
        webDevice.gatt.disconnect();
      } catch {
        // 忽略断开异常
      }
    }

    if (capBle && capDeviceId) {
      void capBle.disconnect(capDeviceId).catch(() => {});
    }

    this.setMode('disconnected', '未连接');
  }

  /**
   * 立即连发 3 帧紧急急停包（KILL Switch 最高优先级）
   */
  public async sendEmergencyKillBurst(): Promise<void> {
    if (this.killBurstActive || !this.active) return;
    const epoch = this.connectionEpoch;
    this.killBurstActive = true;
    const killInput: ControlInputState = {
      throttle: 0,
      roll: 0,
      pitch: 0,
      yaw: 0,
      armed: false,
      kill: true,
      halfRate: false,
    };

    const previous = this.txInFlight;
    if (previous) previous.superseded = true;
    let written = 0;
    try {
      // 首帧立即提交。底层若拒绝并发写入，等原写入完成或超时再重试。
      // 整个急停期间暂停普通发送，不把旧控制帧的迟到结果显示成最新命令。
      for (let i = 0; i < 3 && epoch === this.connectionEpoch; i++) {
        const frame = encodeControlFrame(killInput, this.txSeq);
        this.txSeq = (this.txSeq + 1) & 0xff;
        if (this.mode === 'simulator') {
          this.diagnostics.lastTxMs = performance.now();
          this.callbacks.onTxFrame(frame, this.measuredTxHz);
          if (i === 0) this.stepSimulator(frame);
        } else if (await this.writeControlFrame(frame, epoch)) {
          if (epoch !== this.connectionEpoch) return;
          written++;
          this.callbacks.onTxFrame(frame, this.measuredTxHz);
        } else if (i === 0 && previous) {
          await previous.done;
        }
      }
      if (epoch !== this.connectionEpoch || this.mode === 'simulator') return;
      if (!written) {
        this.failLink('急停帧连续 3 次写入失败');
        return;
      }
      this.consecutiveFailures = 0;
    } finally {
      if (epoch === this.connectionEpoch) this.killBurstActive = false;
    }
  }

  private onLinkLost(): void {
    this.resetLink();
    this.setMode('disconnected', '连接已断开');
    this.callbacks.onError('飞控蓝牙已断开。地面站已上锁，请确认电机已停。');
  }

  private async connectWebBluetooth(epoch: number, navBle: WebBluetooth): Promise<void> {
    const device = await navBle.requestDevice({
      filters: [{ services: [UAV_BLE_SERVICE_UUID] }, { namePrefix: 'UAV-' }],
      optionalServices: [UAV_BLE_SERVICE_UUID],
    });
    if (epoch !== this.connectionEpoch) return;

    if (!device.gatt) {
      throw new Error('未找到设备 GATT 服务接口。');
    }

    this.webDevice = device;
    // 浏览器可能在重连时复用同一个设备对象，断开时统一移除本轮监听器。
    this.webListeners = new AbortController();
    const { signal } = this.webListeners;
    device.addEventListener('gattserverdisconnected', () => {
      if (epoch !== this.connectionEpoch || this.webDevice !== device) return;
      this.onLinkLost();
    }, { signal });

    const server = await device.gatt.connect();
    if (epoch !== this.connectionEpoch) {
      if (this.webDevice !== device && device.gatt.connected) device.gatt.disconnect();
      return;
    }
    const service = await server.getPrimaryService(UAV_BLE_SERVICE_UUID);
    const ctrlChar = await service.getCharacteristic(UAV_BLE_CHAR_CTRL_UUID);
    const telemChar = await service.getCharacteristic(UAV_BLE_CHAR_TELEM_UUID);

    await telemChar.startNotifications();
    if (epoch !== this.connectionEpoch) {
      if (this.webDevice !== device && device.gatt.connected) device.gatt.disconnect();
      return;
    }
    telemChar.addEventListener('characteristicvaluechanged', () => {
      if (epoch !== this.connectionEpoch || this.webDevice !== device) return;
      if (telemChar.value) this.receiveTelemetry(telemChar.value);
    }, { signal });

    this.webCtrlChar = ctrlChar;
    this.setMode('ble-web', device.name || UAV_BLE_DEVICE_NAME);
    this.start50HzLoop();
  }

  private async connectCapacitorNative(epoch: number): Promise<void> {
    const { BleClient } = await import('@capacitor-community/bluetooth-le');
    await BleClient.initialize();
    if (epoch !== this.connectionEpoch) return;

    const device = await BleClient.requestDevice({
      services: [UAV_BLE_SERVICE_UUID],
      namePrefix: 'UAV-',
    });
    if (epoch !== this.connectionEpoch) return;

    this.capBle = BleClient;
    this.capDeviceId = device.deviceId;

    await BleClient.connect(device.deviceId, () => {
      if (epoch !== this.connectionEpoch || this.capDeviceId !== device.deviceId) return;
      this.onLinkLost();
    });
    if (epoch !== this.connectionEpoch) {
      if (this.capDeviceId !== device.deviceId) await BleClient.disconnect(device.deviceId);
      return;
    }

    // 原生 Android 端主动请求 HIGH 连接优先级（1 = CONNECTION_PRIORITY_HIGH, 7.5ms~11.25ms 超低延迟间隔）
    try {
      await BleClient.requestConnectionPriority(device.deviceId, 1);
    } catch {
      // iOS 端不支持主动设置 ConnectionPriority，安全忽略
    }

    await BleClient.startNotifications(
      device.deviceId,
      UAV_BLE_SERVICE_UUID,
      UAV_BLE_CHAR_TELEM_UUID,
      (value: DataView) => {
        if (epoch !== this.connectionEpoch || this.capDeviceId !== device.deviceId) return;
        this.receiveTelemetry(value);
      }
    );
    if (epoch !== this.connectionEpoch) return;

    this.setMode('ble-native', device.name || UAV_BLE_DEVICE_NAME);
    this.start50HzLoop();
  }

  private start50HzLoop(): void {
    this.stop50HzLoop();
    this.txSeq = 0;
    this.consecutiveFailures = 0;
    this.txCountInWindow = 0;
    this.txWindowStartMs = performance.now();

    // 目标 20ms (50Hz)，繁忙时不补发过期杆量。
    this.txTimerId = globalThis.setInterval(() => {
      void this.tick50Hz();
    }, 20);
  }

  private stop50HzLoop(): void {
    if (this.txTimerId !== null) {
      clearInterval(this.txTimerId);
      this.txTimerId = null;
    }
    this.measuredTxHz = 0;
    this.txInFlight = null;
    this.killBurstActive = false;
  }

  private async tick50Hz(): Promise<void> {
    if (!this.active) return;
    // 若上一帧蓝牙底层 Promise 尚未返回，直接跳过本拍，杜绝缓冲区排队积压
    if (this.txInFlight || this.killBurstActive) return;

    const input = this.getInputCallback();
    const frame = encodeControlFrame(input, this.txSeq);
    this.txSeq = (this.txSeq + 1) & 0xff;

    if (this.mode === 'simulator') {
      this.diagnostics.lastTxMs = performance.now();
      this.recordPeriodicFrame(frame);
      this.stepSimulator(frame);
      return;
    }

    const epoch = this.connectionEpoch;
    const pending = { done: this.writeControlFrame(frame, epoch), superseded: false };
    this.txInFlight = pending;
    const written = await pending.done;
    if (epoch !== this.connectionEpoch) return;
    this.txInFlight = null;
    if (pending.superseded) return;
    if (!written) {
      if (++this.consecutiveFailures >= MAX_CONSECUTIVE_FAILURES) {
        this.failLink(`控制帧连续 ${this.consecutiveFailures} 次写入失败`);
      }
      return;
    }
    this.consecutiveFailures = 0;
    this.recordPeriodicFrame(frame);
  }

  private recordPeriodicFrame(frame: Uint8Array): void {
    this.txCountInWindow++;
    const now = performance.now();
    const elapsed = now - this.txWindowStartMs;
    if (elapsed >= RATE_WINDOW_MS) {
      this.measuredTxHz = Math.round((this.txCountInWindow * 1000) / elapsed);
      this.txCountInWindow = 0;
      this.txWindowStartMs = now;
    }

    this.callbacks.onTxFrame(frame, this.measuredTxHz);
  }

  private failLink(reason: string): void {
    // 先失效当前会话并触发界面的断链上锁，再报告错误。底层可能仍在处理旧写入。
    this.disconnect();
    this.callbacks.onError(`${reason}。地面站已上锁并请求断开蓝牙，请确认电机已停。`);
  }

  private async writeControlFrame(frame: Uint8Array, epoch: number): Promise<boolean> {
    const start = performance.now();
    let timer: ReturnType<typeof setTimeout> | undefined;
    const timeout = new Promise<null>(resolve => {
      timer = globalThis.setTimeout(() => resolve(null), WRITE_TIMEOUT_MS);
    });
    try {
      const written = await Promise.race([this.writeToDevice(frame).then(() => true, () => false), timeout]);
      if (epoch !== this.connectionEpoch) return false;
      // 页面恢复时，Promise 的回调可能先于已经到期的定时器运行。
      const now = performance.now();
      const timedOut = written === null || now - start >= WRITE_TIMEOUT_MS;
      if (!written || timedOut) this.diagnostics.writeFailures++;
      else this.diagnostics.lastTxMs = now;
      if (timedOut) {
        this.failLink('蓝牙写入超时');
        return false;
      }
      return written;
    } finally {
      clearTimeout(timer);
    }
  }

  private async writeToDevice(frame: Uint8Array): Promise<void> {
    const frameView = new DataView(frame.buffer, frame.byteOffset, frame.byteLength);
    if (this.mode === 'ble-web' && this.webCtrlChar) {
      return this.webCtrlChar.writeValueWithoutResponse
        ? this.webCtrlChar.writeValueWithoutResponse(frameView)
        : this.webCtrlChar.writeValue(frameView);
    }
    if (this.mode === 'ble-native' && this.capBle && this.capDeviceId) {
      return this.capBle.writeWithoutResponse(
        this.capDeviceId, UAV_BLE_SERVICE_UUID, UAV_BLE_CHAR_CTRL_UUID,
        frameView, { timeout: WRITE_TIMEOUT_MS }
      );
    }
    throw new Error('蓝牙写入通道不可用');
  }

  /**
   * 安全状态与混控交互仿真，复用协议编解码通道
   */
  private stepSimulator(frame: Uint8Array): void {
    const now = performance.now();
    const fault = this.simLinkFault;
    if (fault && (fault.kind === 'gap' ? fault.framesLeft === 0 : now >= fault.untilMs)) {
      this.simLinkFault = null;
    }
    if (this.simLinkFault?.kind !== 'control') {
      const command = readLocalControlFrame(frame);
      // 与 command_rx_push 一致，启动或断流超时后必须先收到上锁帧。
      // 拒收的 ARM 不能刷新包龄，否则持续发送会在下一拍绕过联锁。
      if (!command.armed || now - this.simLastRxMs <= SAFETY_TIMEOUT_MS) {
        this.simLastCommand = command;
        this.simLastRxMs = now;
      }
    }
    const simRes = this.sim.step(this.simLastCommand, false, now - this.simLastRxMs);

    // 丢弃上行通知时仍推进仿真和序号，下行控制与急停照常处理。
    const seq = this.simSeq;
    this.simSeq = (this.simSeq + 1) & 0xff;
    if (this.simLinkFault?.kind === 'telemetry') return;
    if (this.simLinkFault?.kind === 'gap') {
      this.simLinkFault.framesLeft--;
      return;
    }

    // 打包 19 字节模拟遥测帧并复用真实解码通道验证
    const telemBuf = new Uint8Array(PROTOCOL_TELEM_FRAME_SIZE);
    const view = new DataView(telemBuf.buffer);
    telemBuf[0] = 0x55;
    telemBuf[1] = 0xaa;
    telemBuf[2] = seq;
    telemBuf[3] = simRes.state;
    view.setUint16(4, Math.round(simRes.vbatV * 1000), true);
    view.setInt16(6, Math.round(simRes.rollDeg * 10), true);
    view.setInt16(8, Math.round(simRes.pitchDeg * 10), true);
    view.setInt16(10, Math.round(simRes.yawDeg * 10), true);
    telemBuf[12] = Math.round(simRes.motors[0] * 100);
    telemBuf[13] = Math.round(simRes.motors[1] * 100);
    telemBuf[14] = Math.round(simRes.motors[2] * 100);
    telemBuf[15] = Math.round(simRes.motors[3] * 100);
    view.setUint16(16, 0, true); // 离线仿真没有 ESP32 执行耗时
    telemBuf[18] = protocolCrc8(telemBuf, PROTOCOL_TELEM_FRAME_SIZE - 1);

    this.receiveTelemetry(telemBuf);
  }

  private receiveTelemetry(raw: Uint8Array | DataView): void {
    if (!this.active) return;
    const decoded = decodeTelemetryFrame(raw);
    if (!decoded) return;
    const advanced = this.diagnostics.receive(decoded.seq);
    this.callbacks.onTelemetry(decoded, advanced);
  }

  private setMode(mode: ConnectionMode, name: string): void {
    // 断开后保留最后一轮的计数和时间，便于查看触发断链的失败。
    if (mode === 'connecting' || mode === 'simulator') this.diagnostics = new LinkDiagnostics();
    this.mode = mode;
    this.deviceName = name;
    this.callbacks.onModeChange(mode, name);
  }
}
