/**
 * joystick.ts —— 双虚拟摇杆（Pointer Events 多指独立追踪）+ Web Gamepad 实体手柄驱动
 *
 * 【触屏操控】：
 * - 左摇杆纵向控制油门，底部启动，松手保持。Mode 2 还支持横向偏航，松手回中。
 * - 右摇杆：
 *   - 纵向 Y：前后俯仰操作 (-1.0 ~ +1.0)，松手自动回中 0.0（上推前飞 = +1.0，在指令合成层映射为 FRD 负俯仰低头角；下拉后退 = -1.0）
 *   - 横向 X：横滚角 Roll  (-1.0 ~ +1.0)，松手自动回中 0.0（右推右倾 = +1.0，左推左倾 = -1.0）
 *
 * 【手机触屏手感】：采用“相对位移”——落指点即原点，
 * 手指落下时油门/姿态指令绝不跳变，只有拖动才改变（见 flight_logic.ts applyStickDelta）。
 */

import { applyStickDelta } from './flight_logic.ts';

export interface DualStickRawState {
  throttle: number; // 0.0 ~ 1.0
  yaw: number;      // -1.0 ~ +1.0
  pitch: number;    // -1.0 ~ +1.0
  roll: number;     // -1.0 ~ +1.0
  gamepadName: string | null;
}

export class VirtualStick {
  private zoneEl: HTMLElement;
  private touchEl: HTMLElement;
  private knobEl: HTMLElement;
  private shaftEl: HTMLElement;
  private springY: boolean;
  private horizontal = true;
  private travelPx = 0;
  private static readonly TRAVEL = 0.35;

  private activePointerId: number | null = null;
  private normX = 0.0; // -1.0 ~ +1.0
  private normY = 0.0; // 若 springY=false (油门)，内部映射到 +1.0(底=0%油门) ~ -1.0(顶=100%油门)

  // 落指时的起点（相对位移基准）
  private startPx = 0;
  private startPy = 0;
  private startNormY = 0.0;

  private onChange: () => void;

  constructor(
    zoneEl: HTMLElement,
    knobEl: HTMLElement,
    options: { springY: boolean; touchEl: HTMLElement },
    onChange: () => void
  ) {
    this.zoneEl = zoneEl;
    this.touchEl = options.touchEl;
    this.knobEl = knobEl;
    this.shaftEl = zoneEl.querySelector('.shaft')!;
    this.springY = options.springY;
    // 默认安全基准：回中轴从 0.0 起步；非回中油门轴从底部 +1.0 (0% 油门) 起步，杜绝误传 100% 满油门
    this.normY = this.springY ? 0.0 : 1.0;
    this.onChange = onChange;

    this.bindEvents();
    this.renderKnob();
  }

  public getX(): number {
    return this.normX;
  }

  public setHorizontalEnabled(enabled: boolean): void {
    this.horizontal = enabled;
    this.renderKnob();
  }

  // 实体手柄的偏航和油门共用左杆指示，独立油门布局只在读数区显示偏航。
  public setYaw(x: number): void {
    if (this.springY || this.isDragging()) return;
    this.normX = Number.isFinite(x) ? Math.max(-1, Math.min(1, x)) : 0;
    this.renderKnob();
  }

  /**
   * 获取纵向值：
   * - 对于自动回中摇杆 (Pitch)：返回 -1.0 ~ +1.0（上推为正）
   * - 对于不回中油门摇杆 (Throttle)：将 +1.0(最底) ~ -1.0(最顶) 归一化为 0.0 ~ 1.0
   */
  public getY(): number {
    if (this.springY) {
      return -this.normY; // 屏幕坐标向下为正，翻转为向上推是正
    }
    return Math.max(0.0, Math.min(1.0, (1.0 - this.normY) * 0.5));
  }

  public setThrottleZero(): void {
    if (!this.springY) {
      this.resetAllAxes(); // 旧触点的后续移动不能恢复归零前的油门
    }
  }

  public setThrottle(thr01: number): void {
    if (!this.springY) {
      const clamped = Number.isFinite(thr01) ? Math.max(0.0, Math.min(1.0, thr01)) : 0.0;
      this.normY = 1.0 - 2.0 * clamped;
      this.renderKnob();
    }
  }

  public isDragging(): boolean {
    return this.activePointerId !== null;
  }

  public setNormalized(x: number, yUp: number): void {
    const safeX = Number.isFinite(x) ? x : 0.0;
    const safeY = Number.isFinite(yUp) ? yUp : 0.0;
    this.normX = Math.max(-1.0, Math.min(1.0, safeX));
    this.normY = Math.max(-1.0, Math.min(1.0, -safeY));
    this.renderKnob();
  }

  public releaseSpringAxes(): void {
    this.activePointerId = null;
    this.normX = 0.0;
    if (this.springY) this.normY = 0.0;
    this.zoneEl.classList.remove('active');
    this.renderKnob();
    this.onChange();
  }

  /**
   * 紧急安全复位：释放触控追踪并将所有轴（含非回中油门）全部归零至最低安全位置
   */
  public resetAllAxes(): void {
    this.activePointerId = null;
    this.normX = 0.0;
    this.normY = this.springY ? 0.0 : 1.0;
    this.zoneEl.classList.remove('active');
    this.renderKnob();
    this.onChange();
  }

  private bindEvents(): void {
    const el = this.touchEl;

    el.addEventListener('pointerdown', (e: PointerEvent) => {
      if (this.activePointerId !== null || e.button !== 0) return;
      this.travelPx = this.zoneEl.getBoundingClientRect().width * VirtualStick.TRAVEL;
      if (this.travelPx <= 0) return;
      e.preventDefault();
      this.activePointerId = e.pointerId;
      el.setPointerCapture(e.pointerId);
      this.releaseGamepadInput();
      this.zoneEl.classList.add('active');
      // 落指即定原点：此刻不改变任何指令值
      this.startPx = e.clientX;
      this.startPy = e.clientY;
      this.startNormY = this.springY ? 0.0 : this.normY;
      this.onChange();
    });

    el.addEventListener('pointermove', (e: PointerEvent) => {
      if (e.pointerId !== this.activePointerId) return;
      e.preventDefault();
      this.updateFromPointer(e);
    });

    const handleEnd = (e: PointerEvent) => {
      if (e.pointerId !== this.activePointerId) return;
      e.preventDefault();
      this.releaseSpringAxes();
    };

    el.addEventListener('pointerup', handleEnd);
    el.addEventListener('pointercancel', handleEnd);
    el.addEventListener('lostpointercapture', handleEnd);
    // 长按弹出系统菜单会打断触控，直接屏蔽
    el.addEventListener('contextmenu', (e: Event) => e.preventDefault());
  }

  private releaseGamepadInput(): void {
    this.normX = 0;
    if (this.springY) this.normY = 0;
    this.renderKnob();
  }

  private updateFromPointer(e: PointerEvent): void {
    const next = applyStickDelta(
      0.0,
      this.startNormY,
      this.horizontal ? e.clientX - this.startPx : 0.0,
      e.clientY - this.startPy,
      this.travelPx,
      this.springY // 左杆两轴独立限幅，横拨偏航绝不能抬高油门
    );
    this.normX = next.x;
    this.normY = next.y;
    // 顶到机械止挡后立即允许反向收油，不必先走完越界距离。
    if (!this.springY && next.y === -1) {
      this.startPy = e.clientY;
      this.startNormY = next.y;
    }

    this.renderKnob();
    this.onChange();
  }

  private renderKnob(): void {
    const x = this.horizontal ? this.normX : 0;
    const y = this.normY;
    const travel = VirtualStick.TRAVEL * 100;
    this.knobEl.style.left = `${50 + x * travel}%`;
    this.knobEl.style.top = `${50 + y * travel}%`;
    this.shaftEl.style.height = `${Math.hypot(x, y) * travel}%`;
    this.shaftEl.style.transform = `rotate(${Math.atan2(-x, y)}rad)`;
  }
}

interface GamepadSample {
  index: number;
  id: string;
  axes: [number, number, number, number];
  killPressed: boolean;
}

function sampleGamepad(pad: Gamepad): GamepadSample | undefined {
  const [lx, ly, rx, ry] = pad.axes;
  const axes: GamepadSample['axes'] = [lx, ly, rx, ry];
  if (!axes.every(value => Number.isFinite(value) && Math.abs(value) <= 1)) return undefined;
  return { index: pad.index, id: pad.id, axes, killPressed: Boolean(pad.buttons[1]?.pressed) };
}

// null 表示确认没有可用手柄，undefined 表示无法判断原手柄的输入。
function readGamepad(preferredIndex: number | null): GamepadSample | null | undefined {
  try {
    const pads = navigator.getGamepads?.();
    if (!pads) return undefined;
    // 当前手柄仍在时只读它的输入，避免其他设备故障中断控制或接管。
    const active = preferredIndex === null ? null : pads[preferredIndex];
    if (active?.connected) return sampleGamepad(active);
    for (const pad of pads) {
      if (!pad?.connected) continue;
      const sample = sampleGamepad(pad);
      if (sample) return sample;
    }
    return null;
  } catch {
    // 浏览器可在使用中撤回读取权限。只捕获采样异常，保留业务回调的错误。
    return undefined;
  }
}

/** Web Gamepad 轮询。断开事件、轮询掉线和读取异常共用一次 E-04 保护。 */
export class GamepadPoller {
  private rafId: number;
  private lastTimestampMs: number | null = null;
  private activePadIndex: number | null = null;
  private onUpdate: (gp: GamepadSample, dtSec: number) => void;
  private onDisconnect?: () => void;

  // 读取失败时保留原手柄编号，直到恢复采样或确认断开。纯触屏用户不受影响。
  public get hasReadError(): boolean {
    return this.activePadIndex !== null && this.lastTimestampMs === null;
  }

  constructor(onUpdate: (gp: GamepadSample, dtSec: number) => void, onDisconnect?: () => void) {
    this.onUpdate = onUpdate;
    this.onDisconnect = onDisconnect;
    window.addEventListener('gamepaddisconnected', this.handleDisconnected);
    this.rafId = requestAnimationFrame(this.poll);
  }

  public destroy(): void {
    window.removeEventListener('gamepaddisconnected', this.handleDisconnected);
    cancelAnimationFrame(this.rafId);
    this.activePadIndex = null;
    this.lastTimestampMs = null;
  }

  private releaseInput(): void {
    if (this.lastTimestampMs === null) return;
    this.lastTimestampMs = null;
    this.onDisconnect?.();
  }

  private readonly handleDisconnected = (event: GamepadEvent) => {
    if (event.gamepad.index !== this.activePadIndex) return;
    this.activePadIndex = null;
    this.releaseInput();
  };

  private readonly poll = (ts: number) => {
    // 先安排下一拍，读取失败后仍能恢复，回调内 destroy 也能取消下一拍。
    this.rafId = requestAnimationFrame(this.poll);
    const pad = readGamepad(this.activePadIndex);
    if (pad === undefined) {
      this.releaseInput();
      return;
    }
    if (this.activePadIndex !== null && pad?.index !== this.activePadIndex) {
      this.activePadIndex = null;
      this.releaseInput();
    }
    if (!pad) return;
    this.activePadIndex = pad.index;
    const dtSec = this.lastTimestampMs === null ? 0.016
      : Math.max(0, Math.min(0.05, (ts - this.lastTimestampMs) * 0.001));
    this.lastTimestampMs = ts;
    this.onUpdate(pad, dtSec);
  };
}
