"""Optional offline smoke test against a production build. No Bluetooth required."""
import re
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread

from playwright.sync_api import expect, sync_playwright


def verify_controls(page):
    arm = page.locator("#btn-arm-toggle")

    def check(armed):
        expect(arm).to_have_attribute("aria-pressed", str(armed).lower())
        for i in range(1, 5):
            expect(page.locator(f"#m{i}-value")).to_have_text("12%" if armed else "0%")

    check(False)
    arm.press("Enter")
    arm.click(delay=120)
    page.wait_for_timeout(650)  # Neither short press may leave a pending arm timer.
    check(False)
    arm.click(delay=750)
    check(True)
    page.keyboard.press("Space")
    check(False)
    arm.focus()
    page.keyboard.down("Enter")
    page.wait_for_timeout(750)
    page.keyboard.up("Enter")
    check(True)
    page.evaluate("window.dispatchEvent(new Event('blur'))")
    check(False)
    arm.click(delay=750)
    check(True)
    page.keyboard.press("Escape")
    check(False)

    page.evaluate("""() => {
      window.pad = {index: 0, connected: true, id: 'test', axes: [0,-1,0,0],
                    buttons: [{}, {pressed: true}]};
      navigator.getGamepads = () => [window.pad];
    }""")
    expect(page.locator("#gamepad-status")).to_contain_text("test")
    page.locator("#btn-settings").click()
    expect(page.locator("#check-arm")).to_have_text("先松开手柄急停键")
    page.evaluate("window.pad.buttons[1].pressed = false")
    expect(page.locator("#check-arm")).to_have_text("先将手柄油门回中")
    page.evaluate("window.pad.buttons[1].pressed = true")
    expect(page.locator("#settings-dialog")).not_to_be_visible()
    arm.click(delay=750)
    check(False)
    expect(page.locator("#val-thr")).to_have_text("0%")
    page.evaluate("window.pad.axes[1] = 0")
    arm.click(delay=750)
    check(False)
    page.evaluate("window.pad.buttons[1].pressed = false")
    arm.click(delay=750)
    check(True)
    page.evaluate("window.pad.connected = false")
    check(False)


def install_mock_ble(page):
    """Model a GATT peer with its own 20 Hz telemetry timer and 8-bit counter."""
    page.evaluate("""() => {
      const device = new EventTarget();
      const telemetry = new EventTarget();
      const uuid = n => '6e40000' + n + '-b5a3-f393-e0a9-e50e24dcca9e';
      const crc8 = bytes => {
        let crc = 0;
        for (const byte of bytes) {
          crc ^= byte;
          for (let i = 0; i < 8; i++) crc = ((crc << 1) ^ (crc & 128 ? 7 : 0)) & 255;
        }
        return crc;
      };
      window.framesSent = [];
      window.pickerCount = 0;
      window.bootFault = false;
      window.nextTelemetrySeq = 254;
      let timer, lastFrame;
      telemetry.startNotifications = async () => {
        timer = setInterval(() => {
          if (!lastFrame || window.pauseTelemetry) return;
          const request = lastFrame[3] & 1;
          const lateLock = request && window.lateLockOnce;
          if (lateLock) window.lateLockOnce = false;
          const state = bootFault || (request && window.failOnArm) ? 4 : lateLock ? 0 : request;
          const reply = new Uint8Array(19);
          const seq = window.repeatSeq || lateLock || (request && window.lateOnArm)
            ? nextTelemetrySeq - (window.repeatSeq ? 1 : 2) : nextTelemetrySeq++;
          reply.set([85, 170, seq & 255, window.mockState ?? state]);
          const view = new DataView(reply.buffer);
          view.setUint16(4, window.mockVbatMv ?? 3950, true);
          view.setInt16(6, window.mockRoll10 ?? 0, true);
          view.setInt16(8, window.mockPitch10 ?? 0, true);
          if (state === 1 || window.mockMotorActive) reply.fill(12, 12, 16);
          reply[18] = crc8(reply.slice(0, 18));
          telemetry.value = view;
          if (request && window.expireOnArm) {
            // Simulate an overdue callback running before the browser's timeout task.
            window.expireOnArm = false;
            const now = performance.now.bind(performance);
            performance.now = () => now() + 1501;
          }
          telemetry.dispatchEvent(new Event('characteristicvaluechanged'));
        }, 50);
        return telemetry;
      };
      const control = {writeValueWithoutResponse: async view => {
        if (window.rejectWrites || window.rejectOnce) {
          window.rejectOnce = false;
          throw new Error('mock write rejected');
        }
        if (window.stallWrites) return new Promise(() => {});
        const frame = new Uint8Array(view.buffer, view.byteOffset, view.byteLength);
        if (frame.length !== 13 || frame[0] !== 170 || frame[1] !== 85 ||
            crc8(frame.slice(0, 12)) !== frame[12]) return;
        lastFrame = Array.from(frame);
        framesSent.push(lastFrame);
      }};
      device.name = 'UAV-test';
      device.gatt = {
        connected: false,
        async connect() {
          if (window.stallConnect) await new Promise(resolve => { window.finishConnect = resolve; });
          this.connected = true;
          return this;
        },
        async getPrimaryService(id) { if (id === uuid(1)) return this; },
        async getCharacteristic(id) {
          if (id === uuid(2)) return control;
          if (id === uuid(3)) return telemetry;
        },
        disconnect() {
          clearInterval(timer);
          lastFrame = null;
          this.connected = false;
          device.dispatchEvent(new Event('gattserverdisconnected'));
        },
      };
      Object.defineProperty(navigator, 'bluetooth', {
        value: {requestDevice: async () => { pickerCount++; return device; }}, configurable: true
      });
    }""")


def verify_gamepad_faults(page):
    """Check the actual control bytes from the first failed read, including recovery."""
    install_mock_ble(page)
    arm = page.locator("#btn-arm-toggle")
    hint = page.locator("#arm-hint")
    page.evaluate("""() => {
      window.pad = {index: 0, connected: true, id: 'test', axes: [0, 0, 0, 0], buttons: []};
      window.denyRead = false;
      navigator.getGamepads = () => {
        if (denyRead) {
          window.lossAt ??= framesSent.length;
          throw new DOMException('Access denied', 'SecurityError');
        }
        return [pad];
      };
    }""")
    page.locator("#btn-ble-connect").click()
    expect(page.locator("#gamepad-status")).to_contain_text("test")
    expect(hint).to_contain_text("保持机身静止")

    # Right-hand touch owns roll/pitch, not the physical left-hand yaw axis.
    page.evaluate("pad.axes[0] = 1")
    expect(page.locator("#val-yaw")).to_have_text("180°/s")
    page.locator("#stick-right-touch").hover()
    page.mouse.down()
    page.evaluate("pad.axes[0] = -1")
    expect(page.locator("#val-yaw")).to_have_text("-180°/s")
    page.mouse.up()
    page.evaluate("pad.axes[0] = 0")
    expect(page.locator("#val-yaw")).to_have_text("0°/s")

    # A fault during a hold must cancel it, even if the pad recovers before 600 ms.
    arm.focus()
    page.keyboard.down("Enter")
    expect(arm).to_have_class(re.compile(r"\bholding\b"))
    page.evaluate("pad.axes[1] = NaN")
    expect(hint).to_contain_text("手柄读取异常")
    expect(arm).not_to_have_class(re.compile(r"\bholding\b"))
    page.evaluate("pad.axes[1] = 0")
    expect(hint).to_contain_text("保持机身静止")
    page.wait_for_timeout(650)
    page.keyboard.up("Enter")
    assert page.evaluate("framesSent.length > 0 && framesSent.every(f => !(f[3] & 3))")

    def interrupt_pad():
        page.evaluate("window.lossAt = null; window.denyRead = true")
        expect(hint).to_contain_text("手柄读取异常")
        expect(page.locator("#alert-banner")).to_contain_text("手柄输入中断")
        expect(arm).to_have_attribute("aria-pressed", "false")
        expect(page.locator("#val-thr")).to_have_text("0%")
        page.wait_for_function("lossAt !== null && framesSent.length >= lossAt + 3", timeout=2000)
        assert_stopped()

    def assert_stopped():
        assert page.evaluate("""framesSent.slice(lossAt).every(f =>
            (f[3] & 3) === 2 && f.slice(4, 12).every(byte => byte === 0))""")

    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "true")
    page.evaluate("pad.axes = [0.6, -1, 0.7, -0.8]")
    page.wait_for_function("""() => {
      const f = framesSent.at(-1);
      return (f[3] & 1) && f[4] + 256 * f[5] > 100 && [6,8,10].every(i => f[i] || f[i+1]);
    }""", timeout=2000)
    interrupt_pad()
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "false")
    page.evaluate("window.denyRead = false")
    expect(hint).to_contain_text("先将手柄油门回中")
    page.evaluate("pad.axes.fill(0)")
    expect(hint).to_contain_text("急停已锁存")
    assert_stopped()

    # A request awaiting flight-controller confirmation is also live on the wire.
    page.evaluate("window.lateOnArm = true")
    arm.click(delay=750)
    expect(hint).to_contain_text("等待飞控确认")
    page.wait_for_function("framesSent.at(-1)[3] & 1", timeout=1000)
    interrupt_pad()
    page.evaluate("window.denyRead = false; window.lateOnArm = false; pad.connected = false")
    expect(hint).to_contain_text("急停已锁存")
    assert_stopped()
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "true")
    page.locator("#btn-kill").click()


def verify_preflight(page):
    """Blocked Web BLE must leave the active simulator and its diagnostics intact."""
    install_mock_ble(page)
    settings = page.locator("#btn-settings")
    close = page.locator("#btn-settings-close")
    connect = page.locator("#btn-ble-connect")
    settings.click()
    expect(page.locator("#check-context")).to_have_text("安全上下文")
    expect(page.locator("#check-bluetooth")).to_have_text("Web Bluetooth 可用")
    expect(page.locator("#check-status")).to_have_text("实机未连接")
    expect(page.locator("#check-telemetry")).to_contain_text("仿真 · 已上锁")
    expect(page.locator("#check-arm")).to_have_text("仅仿真 · 可请求解锁")
    page.locator("#sim-telemetry-gap").click()
    expect(page.locator("#diag-seq-gaps")).to_have_text("3 帧")
    close.click()

    for secure, field, hint in [(False, "context", "HTTPS"), (True, "bluetooth", "支持 Web Bluetooth")]:
        page.evaluate("""secure => {
          Object.defineProperty(window, 'isSecureContext', {value: secure, configurable: true});
          if (secure) Object.defineProperty(navigator, 'bluetooth', {value: undefined, configurable: true});
        }""", secure)
        settings.click()
        expect(page.locator("#check-status")).to_have_text("环境受限")
        expect(page.locator(f"#check-{field}")).to_contain_text(hint)
        if not secure:
            expect(page.locator("#check-bluetooth")).to_have_text("切换地址后再检查")
        close.click()
        connect.click()
        expect(page.locator("#alert-banner")).to_contain_text(hint)
        expect(page.locator("#conn-label")).to_have_text("离线仿真")
        expect(page.locator("#diag-seq-gaps")).to_have_text("3 帧")
    assert page.evaluate("pickerCount") == 0

    page.evaluate("window.Capacitor = {isNativePlatform: () => true}")
    settings.click()
    expect(page.locator("#check-context")).to_have_text("原生 App")
    expect(page.locator("#check-bluetooth")).to_have_text("原生 BLE")
    page.locator("#btn-sim-toggle").click()
    expect(page.locator("#diag-status")).to_have_text("上次仿真")
    expect(page.locator("#check-telemetry")).to_have_text("未连接")
    expect(page.locator("#check-arm")).to_have_text("连接飞控或开启仿真")
    close.click()


def verify_connection_recovery(page):
    """Cancel or time out a stalled handshake, then finish it after switching modes."""
    install_mock_ble(page)
    connect = page.locator("#btn-ble-connect")
    simulator = page.locator("#btn-sim-toggle")
    status = page.locator("#conn-label")
    page.evaluate("window.stallConnect = true")
    connect.tap()
    expect(connect).to_have_text("取消连接")
    expect(connect).to_be_enabled()
    expect(status).to_have_text("正在连接飞控")
    expect(page.locator("#arm-hint")).to_have_text("正在连接飞控")
    expect(simulator).to_be_disabled()
    page.locator("#btn-arm-toggle").click(delay=750)
    expect(page.locator("#btn-arm-toggle")).to_have_attribute("aria-pressed", "false")
    connect.tap()
    expect(status).to_have_text("未连接")
    expect(connect).to_have_text("连接蓝牙")
    page.locator("#btn-settings").tap()
    expect(page.locator("#check-telemetry")).to_have_text("未连接")
    simulator.tap()
    page.locator("#btn-settings-close").tap()
    page.evaluate("finishConnect()")
    expect(status).to_have_text("离线仿真")
    expect(page.locator("#flight-state-pill")).to_have_text("已上锁")

    # Exercise the real browser timer and keep this old connection pending across a retry.
    connect.tap()
    expect(connect).to_have_text("取消连接")
    expect(status).to_have_text("未连接", timeout=13000)
    expect(page.locator("#alert-banner")).to_contain_text("蓝牙连接超时")
    expect(page.locator("#connection-detail")).to_contain_text("蓝牙连接超时")
    expect(simulator).to_be_enabled()
    expect(page.locator("#tx-hz-val")).to_have_text("0 Hz")
    assert page.evaluate("pickerCount === 2 && framesSent.length === 0")
    page.evaluate("window.stallConnect = false")
    connect.tap()
    expect(status).to_have_text("UAV-test")
    expect(page.locator("#alert-banner")).to_be_hidden(timeout=1000)
    expect(page.locator("#connection-detail")).to_have_text("UAV-test")
    expect(page.locator("#flight-state-pill")).to_have_text("已上锁")
    page.evaluate("finishConnect()")
    page.wait_for_function("framesSent.length >= 6", timeout=2000)
    expect(connect).to_have_text("断开蓝牙")
    expect(page.locator("#arm-hint")).to_contain_text("保持机身静止")
    assert page.evaluate("""pickerCount === 3 && framesSent.every((f, i) =>
        f[2] === i && !(f[3] & 3) && f.slice(4, 12).every(b => b === 0))""")


def verify_arm_confirmation(page):
    """Check inconsistent locked telemetry, old notifications and delayed acknowledgments."""
    install_mock_ble(page)
    arm = page.locator("#btn-arm-toggle")
    page.evaluate("window.mockMotorActive = true")
    page.locator("#btn-ble-connect").click()
    page.locator("#btn-settings").click()
    expect(page.locator("#check-arm")).to_have_text("已上锁但电机指令非零")
    page.evaluate("window.mockMotorActive = false; window.repeatSeq = true")
    expect(page.locator("#check-arm")).to_have_text("等待遥测序号更新")
    page.locator("#btn-settings-close").click()
    arm.click(delay=700)
    assert page.evaluate("framesSent.length > 0 && framesSent.every(f => !(f[3] & 1))")
    page.evaluate("window.repeatSeq = false; window.lateOnArm = true")
    expect(page.locator("#arm-hint")).to_contain_text("保持机身静止")
    arm.click(delay=750)
    page.locator("#btn-settings").click()
    expect(page.locator("#check-arm")).to_contain_text("等待飞控确认")
    expect(page.locator("#check-telemetry")).to_have_text("BLE · 序号未更新")
    expect(page.locator("#flight-state-pill")).to_have_text("等待确认")
    expect(arm).to_have_attribute("aria-pressed", "false")
    expect(page.locator("#btn-sim-toggle")).to_be_disabled()
    page.locator("#btn-settings-close").click()
    expect(page.locator("#alert-banner")).to_contain_text("解锁未获确认")
    assert page.evaluate("framesSent.some(f => f[3] & 1)")
    page.evaluate("window.lateOnArm = false")

    for fault in ("failOnArm", "expireOnArm"):
        expect(page.locator("#arm-hint")).to_contain_text("保持机身静止")
        page.evaluate("key => { framesSent.length = 0; window[key] = true }", fault)
        arm.click(delay=750)
        page.wait_for_function("framesSent.some(f => f[3] & 1) && !(framesSent.at(-1)[3] & 1)", timeout=850)
        expect(page.locator("#alert-banner")).to_contain_text("解锁未获确认")
        expect(arm).to_have_attribute("aria-pressed", "false")
        page.evaluate("key => { window[key] = false }", fault)

    # Once armed, a LOCKED notification still takes priority, even when it is late.
    expect(page.locator("#arm-hint")).to_contain_text("保持机身静止")
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "true")
    page.evaluate("window.lateLockOnce = true")
    expect(page.locator("#alert-banner")).to_contain_text("飞控报告已上锁")
    expect(arm).to_have_attribute("aria-pressed", "false")
    page.wait_for_function("!(framesSent.at(-1)[3] & 1)", timeout=1000)


def verify_frozen_telemetry(page):
    """Keep valid GATT notifications arriving with an unchanged sequence."""
    install_mock_ble(page)
    arm = page.locator("#btn-arm-toggle")
    status = page.locator("#diag-status")
    pill = page.locator("#flight-state-pill")
    settings = page.locator("#btn-settings")
    close = page.locator("#btn-settings-close")
    page.locator("#btn-ble-connect").click()
    expect(pill).to_have_text("已上锁")
    page.evaluate("window.mockState = 9")
    expect(page.locator("#arm-hint")).to_contain_text("未知状态码 9")
    page.evaluate("window.mockState = null")
    expect(pill).to_have_text("已上锁")
    page.evaluate("window.repeatSeq = true")
    # Detect the fault even with the settings panel closed.
    expect(pill).to_have_text("遥测冻结")
    expect(page.locator("#arm-hint")).to_contain_text("遥测冻结")
    arm.click(delay=750)
    assert page.evaluate("framesSent.length > 0 && framesSent.every(f => !(f[3] & 1))")
    settings.click()
    expect(status).to_have_text("遥测冻结")
    expect(page.locator("#check-telemetry")).to_have_text("BLE · 遥测冻结")
    expect(page.locator("#check-arm")).to_contain_text("遥测冻结")
    expect(page.locator("#diag-rx-hz.stalled")).to_have_text(re.compile(r"^[1-9]\d* Hz$"))
    expect(page.locator("#diag-seq-gaps")).to_have_text("0 帧")
    expect(page.locator("#rate-half")).to_be_disabled()
    expect(page.locator("#vbat-val")).to_have_text("— V")
    for field in ("att-roll", "att-pitch", "att-yaw", "loop-us-val", "m1-value", "m2-value", "m3-value", "m4-value"):
        expect(page.locator("#" + field)).to_have_text("—")

    page.evaluate("window.pauseTelemetry = true")
    expect(status).to_have_text("遥测超时")
    expect(pill).to_have_text("遥测超时")
    page.evaluate("window.pauseTelemetry = false")
    expect(status).to_have_text("遥测冻结")
    expect(pill).to_have_text("遥测冻结")
    page.evaluate("window.repeatSeq = false")
    expect(status).to_have_text("正在接收")
    expect(page.locator("#vbat-val")).to_have_text("3.95 V")
    expect(page.locator("#rate-half")).to_be_enabled()
    expect(page.locator("#check-arm")).to_have_text("可发送解锁请求")
    assert page.evaluate("framesSent.every(f => !(f[3] & 1))")
    close.click()

    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "true")
    page.evaluate("window.repeatSeq = true; framesSent.length = 0")
    expect(pill).to_have_text("遥测冻结")
    expect(page.locator("#btn-ble-connect")).to_be_disabled()
    assert page.evaluate("framesSent.length > 0 && framesSent.every(f => (f[3] & 3) === 1)")
    page.evaluate("window.failOnArm = true")
    expect(page.locator("#arm-hint")).to_contain_text("飞控故障锁存")
    page.evaluate("window.failOnArm = false; framesSent.length = 0")
    page.wait_for_function("framesSent.length >= 10")
    expect(page.locator("#arm-hint")).to_contain_text("飞控故障锁存")
    assert page.evaluate("framesSent.every(f => f.slice(4, 12).every(b => b === 0))")
    page.locator("#btn-kill").click()
    page.wait_for_function("framesSent.filter(f => (f[3] & 3) === 2).length >= 3", timeout=2000)
    assert page.evaluate("framesSent.filter(f => f[3] & 2).every(f => f.slice(4, 12).every(b => b === 0))")
    expect(pill).to_have_text("遥测冻结")
    page.evaluate("window.repeatSeq = false")
    expect(pill).to_have_text("已上锁")
    expect(page.locator("#arm-hint")).to_contain_text("急停已锁存")


def verify_web_ble(page):
    """Exercise the production Web Bluetooth adapter with an in-memory GATT peer."""
    install_mock_ble(page)
    connect = page.locator("#btn-ble-connect")
    arm = page.locator("#btn-arm-toggle")
    settings = page.locator("#btn-settings")
    close = page.locator("#btn-settings-close")
    hz = re.compile(r"^[1-9]\d* Hz$")
    timestamp = re.compile(r"^\d{2}:\d{2}:\d{2} · .+ 前$")
    page.evaluate("window.pauseTelemetry = true")
    connect.click()
    expect(page.locator("#conn-label")).to_have_text("UAV-test")
    settings.click()
    assert page.evaluate("pickerCount") == 1
    expect(page.locator("#check-status")).to_have_text("BLE 已连接")
    expect(page.locator("#check-telemetry")).to_have_text("BLE · 等待首帧")
    expect(page.locator("#check-arm")).to_have_text("等待飞控遥测")
    expect(page.locator("#sim-link")).to_be_hidden()
    expect(page.locator("#sim-toolbar")).to_be_hidden()
    expect(page.locator("#diag-status")).to_have_text("等待遥测")
    expect(page.locator("#diag-last-rx")).to_have_text("—")
    expect(page.locator("#diag-rx-hz")).to_have_text("—")
    expect(page.locator("#diag-seq-gaps")).to_have_text("—")
    expect(page.locator("#diag-last-tx")).to_have_text(timestamp)
    page.evaluate("window.pauseTelemetry = false")
    expect(page.locator("#flight-state-pill")).to_have_text("已上锁")
    assert page.evaluate("framesSent[0][3] & 3") == 0
    expect(page.locator("#check-arm")).to_have_text("可发送解锁请求")
    # The display and the actual gate must agree even at millivolt and combined tilt boundaries.
    for mv, roll, pitch, voltage, reason in [
        (3499, 0, 0, "3.499 V", "电池低于 3.50 V"),
        (3500, 600, 0, "3.50 V", None),
        (4501, 0, 0, "4.501 V", "1S 电压异常"),
        (4500, 0, 0, "4.50 V", None),
        (3950, 500, 500, "3.95 V", "倾角过大"),
        (3950, 0, 0, "3.95 V", None),
    ]:
        page.evaluate("v => { [window.mockVbatMv, window.mockRoll10, window.mockPitch10] = v }",
                      [mv, roll, pitch])
        expect(page.locator("#check-telemetry")).to_have_text(f"BLE · 已上锁 · {voltage}")
        expect(page.locator("#vbat-val")).to_have_text(voltage)
        expect(page.locator("#check-arm")).to_contain_text(reason or "可发送解锁请求")
        expect(page.locator("#arm-hint")).to_contain_text(reason or "保持机身静止")
    assert page.evaluate("framesSent.every(f => !(f[3] & 1))")
    page.evaluate("window.nextTelemetrySeq += 3; window.rejectOnce = true")
    expect(page.locator("#diag-status")).to_have_text("正在接收")
    expect(page.locator("#diag-hz")).to_have_text(hz)
    expect(page.locator("#diag-rx-hz")).to_have_text(hz)
    expect(page.locator("#diag-write-failures.attention")).to_have_text("1 次")
    expect(page.locator("#diag-seq-gaps.attention")).to_have_text("3 帧")
    expect(page.locator("#diag-last-rx")).to_have_text(timestamp)
    page.evaluate("window.pauseTelemetry = true")
    expect(page.locator("#diag-status")).to_have_text("遥测超时")
    expect(page.locator("#check-telemetry")).to_have_text("BLE · 遥测超时")
    expect(page.locator("#check-arm")).to_have_text("等待飞控遥测")
    expect(page.locator("#diag-rx-hz.stalled")).to_have_text("0 Hz")
    expect(page.locator("#diag-last-rx.stalled")).to_have_text(timestamp)
    expect(page.locator("#diag-hz")).to_have_text(hz)
    expect(page.locator("#m1-value")).to_have_text("—")
    expect(page.locator("#arm-hint")).to_contain_text("等待飞控遥测")
    page.evaluate("window.pauseTelemetry = false")
    expect(page.locator("#diag-status")).to_have_text("正在接收")
    expect(page.locator("#diag-rx-hz")).to_have_text(hz)
    expect(page.locator("#diag-seq-gaps")).to_have_text("3 帧")
    expect(page.locator("#check-arm")).to_have_text("可发送解锁请求")
    close.click()
    # An interlock that changes during the 600 ms hold must veto the request.
    arm.focus()
    page.keyboard.down("Enter")
    expect(arm).to_have_class(re.compile(r"\bholding\b"))
    page.evaluate("window.mockVbatMv = 3400")
    expect(page.locator("#alert-banner")).to_contain_text("电池低于 3.50 V")
    page.keyboard.up("Enter")
    assert page.evaluate("framesSent.every(f => !(f[3] & 1))")
    page.evaluate("window.mockVbatMv = 3950")
    expect(page.locator("#arm-hint")).to_contain_text("保持机身静止")
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "true")
    expect(connect).to_be_disabled()
    page.locator("#btn-kill").click()
    page.wait_for_function("framesSent.filter(f => (f[3] & 3) === 2).length >= 3", timeout=2000)
    expect(page.locator("#flight-state-pill")).to_have_text("已上锁")
    connect.click()
    expect(page.locator("#conn-label")).to_have_text("未连接")
    page.evaluate("window.bootFault = window.mockMotorActive = true")
    connect.click()
    expect(page.locator("#flight-state-pill")).to_have_text("故障急停")
    settings.click()
    expect(page.locator("#check-arm")).to_contain_text("飞控故障锁存")
    close.click()
    expect(connect).to_be_disabled()
    page.evaluate("window.mockMotorActive = false")
    expect(connect).to_be_enabled(timeout=1500)
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "false")
    connect.click()
    expect(page.locator("#conn-label")).to_have_text("未连接")

    # Lose the write path while armed. The local lock must survive reconnection.
    page.evaluate("window.bootFault = false")
    connect.click()
    expect(page.locator("#flight-state-pill")).to_have_text("已上锁")
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "true")
    expect(page.locator("#tx-hz-val")).to_have_text(re.compile(r"^[1-9]\d* Hz$"))
    page.evaluate("window.rejectWrites = true")
    expect(page.locator("#conn-label")).to_have_text("未连接")
    expect(page.locator("#alert-banner")).to_contain_text("连续 5 次写入失败")
    expect(arm).to_have_attribute("aria-pressed", "false")
    expect(page.locator("#val-thr")).to_have_text("0%")
    expect(page.locator("#tx-hz-val")).to_have_text("0 Hz")
    settings.click()
    expect(page.locator("#diag-status")).to_have_text("上次 BLE")
    expect(page.locator("#check-telemetry")).to_have_text("未连接")
    expect(page.locator("#check-arm")).to_have_text("连接飞控或开启仿真")
    expect(page.locator("#diag-write-failures")).to_have_text("5 次")
    expect(page.locator("#diag-last-tx")).to_have_text(timestamp)
    expect(page.locator("#diag-last-rx")).to_have_text(timestamp)
    expect(page.locator("#diag-rx-hz")).to_have_text("0 Hz")
    expect(page.locator("#diag-hz")).to_have_text("0 Hz")
    close.click()
    page.evaluate("window.rejectWrites = false; framesSent.length = 0")
    connect.click()
    expect(page.locator("#arm-hint")).to_contain_text("急停已锁存")
    page.wait_for_function("framesSent.length >= 4")
    assert page.evaluate("framesSent.every(f => !(f[3] & 1) && f[4] === 0 && f[5] === 0)")
    settings.click()
    expect(page.locator("#check-arm")).to_contain_text("急停已锁存")
    expect(page.locator("#diag-write-failures")).to_have_text("0 次")
    expect(page.locator("#diag-seq-gaps")).to_have_text("0 帧")
    close.click()
    page.evaluate("window.stallWrites = true")
    expect(page.locator("#conn-label")).to_have_text("未连接")
    expect(page.locator("#alert-banner")).to_contain_text("蓝牙写入超时")
    expect(page.locator("#tx-hz-val")).to_have_text("0 Hz")
    expect(page.locator("#diag-write-failures")).to_have_text("1 次")


def verify_sim_link(page):
    """Exercise both link directions with the simulator and the real settings buttons."""
    settings = page.locator("#btn-settings")
    close = page.locator("#btn-settings-close")
    arm = page.locator("#btn-arm-toggle")
    rx_loss = page.locator("#sim-telemetry-loss")
    tx_loss = page.locator("#sim-control-loss")
    gap = page.locator("#sim-telemetry-gap")
    status = page.locator("#diag-status")
    hz = re.compile(r"^[1-9]\d* Hz$")
    settings.tap()
    expect(page.locator("#diag-rx-hz")).to_have_text(hz)
    gap.tap()
    expect(page.locator("#diag-seq-gaps.attention")).to_have_text("3 帧")
    expect(status).to_have_text("离线仿真")

    page.locator("#sim-sequence-freeze").tap()
    expect(rx_loss).to_be_disabled()
    expect(status).to_have_text("遥测冻结")
    expect(page.locator("#check-telemetry")).to_have_text("仿真 · 遥测冻结")
    expect(page.locator("#diag-rx-hz")).to_have_text(hz)
    expect(status).to_have_text("离线仿真")
    expect(page.locator("#diag-seq-gaps")).to_have_text("3 帧")

    # No new arming when RX is stale, even though periodic TX continues.
    rx_loss.tap()
    expect(tx_loss).to_be_disabled()
    expect(gap).to_be_disabled()
    expect(status).to_have_text("遥测超时")
    expect(page.locator("#check-telemetry")).to_have_text("仿真 · 遥测超时")
    expect(page.locator("#check-arm")).to_have_text("等待飞控遥测")
    expect(page.locator("#diag-rx-hz")).to_have_text("0 Hz")
    expect(page.locator("#diag-hz")).to_have_text(hz)
    expect(page.locator("#m1-value")).to_have_text("—")
    close.tap()
    arm.click(delay=750)
    expect(page.locator("#alert-banner")).to_contain_text("等待飞控遥测")
    expect(page.locator("#flight-state-pill")).to_have_text("已上锁")
    settings.tap()
    expect(page.locator("#diag-rx-hz")).to_have_text(hz)
    assert int(page.locator("#diag-seq-gaps").inner_text().split()[0]) > 3
    close.tap()

    # Missing telemetry alone must not be taken as a confirmed stop.
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "true")
    settings.tap()
    rx_loss.tap()
    expect(status).to_have_text("遥测超时")
    expect(page.locator("#btn-sim-toggle")).to_be_disabled()
    expect(page.locator("#btn-ble-connect")).to_be_disabled()
    page.locator("#btn-dialog-kill").tap()
    expect(page.locator("#val-thr")).to_have_text("0%")
    expect(page.locator("#flight-state-pill")).to_have_text("已上锁")
    expect(page.locator("#arm-hint")).to_contain_text("急停已锁存")
    for i in range(1, 5):
        expect(page.locator(f"#m{i}-value")).to_have_text("0%")

    # Losing commands instead should trip the simulated failsafe with RX still fresh.
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "true")
    settings.tap()
    tx_loss.tap()
    expect(rx_loss).to_be_disabled()
    expect(page.locator("#flight-state-pill")).to_have_text("故障急停")
    expect(status).to_have_text("离线仿真")
    expect(page.locator("#diag-rx-hz")).to_have_text(hz)
    expect(tx_loss).to_be_enabled()
    expect(page.locator("#flight-state-pill")).to_have_text("故障急停")
    close.tap()
    expect(page.locator("#arm-label")).to_contain_text("上锁复位")
    arm.click(delay=750)
    expect(page.locator("#flight-state-pill")).to_have_text("已上锁")


def verify_mobile(page):
    """Check independent touch pointers, release, cancellation and rate selection."""
    # Permission denied from the start must not cancel touch inputs or arming.
    page.evaluate("""() => {
      navigator.getGamepads = () => { throw new DOMException('Access denied', 'SecurityError'); };
    }""")
    cdp = page.context.new_cdp_session(page)

    def touch(kind, *points):
        cdp.send("Input.dispatchTouchEvent", {"type": kind, "touchPoints": list(points)})

    def pos(selector, pointer, dx=0, dy=0):
        box = page.locator(selector).bounding_box()
        return {"x": box["x"] + box["width"] * (0.5 + dx),
                "y": box["y"] + box["height"] * (0.5 + dy), "id": pointer}

    def check_axes(thr="0%", yaw="0°/s", pitch="0.0°", roll="0.0°"):
        # Chromium can deliver coalesced moves on the next frame.
        for field, value in (("thr", thr), ("yaw", yaw), ("pitch", pitch), ("roll", roll)):
            expect(page.locator("#val-" + field)).to_have_text(value, timeout=1500)

    def settings():
        page.locator("#btn-settings").tap()

    def close():
        page.locator("#btn-settings-close").tap()

    for w, h in [(320, 568), (390, 844), (568, 320), (667, 375), (844, 390), (915, 412)]:
        page.set_viewport_size({"width": w, "height": h})
        for selector in ["#btn-kill", "#btn-settings", "#btn-arm-toggle", "#btn-ble-connect",
                         "#stick-left-zone", "#stick-right-zone", ".horizon-bezel",
                         "#val-thr", "#val-yaw", "#val-pitch", "#val-roll"]:
            box = page.locator(selector).bounding_box()
            assert box and box["width"] > 0 and box["height"] > 0, (w, h, selector, box)
            assert 0 <= box["x"] <= w - box["width"] and 0 <= box["y"] <= h - box["height"], (w, h, selector, box)
        settings()
        expect(page.locator("#diag-status")).to_have_text("离线仿真")
        expect(page.locator("#diag-write-failures")).to_have_text("—")
        expect(page.locator("#diag-seq-gaps")).to_have_text("0 帧")
        expect(page.locator("#diag-rx-hz")).to_have_text(re.compile(r"^[1-9]\d* Hz$"))
        assert page.locator(".dialog-body").evaluate("el => el.scrollWidth <= el.clientWidth + 1"), (w, h)
        expect(page.locator(".preflight .diag-grid")).to_be_in_viewport(ratio=1)
        expect(page.locator(".telemetry-section .diag-grid")).to_be_in_viewport(ratio=1)
        page.locator("#sim-telemetry-loss").scroll_into_view_if_needed()
        expect(page.locator("#sim-link")).to_be_in_viewport(ratio=1)
        expect(page.locator("#btn-dialog-kill")).to_be_in_viewport(ratio=1)
        page.locator(".frame-details").scroll_into_view_if_needed()
        expect(page.locator("#btn-dialog-kill")).to_be_in_viewport(ratio=1)
        close()

    left, right = "#stick-left-zone", "#stick-right-zone"
    touch("touchStart", pos(left, 1, dy=0.25), pos(right, 2))
    check_axes()
    touch("touchMove", pos(left, 1, dy=-0.1), pos(right, 2, dy=-0.38))
    check_axes(thr="50%", pitch="-25.0°")
    touch("touchMove", pos(left, 1, 0.38, -0.1), pos(right, 2, 0.38))
    check_axes(thr="50%", yaw="180°/s", roll="25.0°")
    touch("touchEnd")
    check_axes(thr="50%")
    touch("touchStart", pos(left, 1))
    touch("touchMove", pos(left, 1, -0.38))
    check_axes(thr="50%", yaw="-180°/s")
    touch("touchCancel")
    check_axes(thr="50%")
    arm = page.locator("#btn-arm-toggle")
    arm.click(delay=720)
    expect(arm).to_have_attribute("aria-pressed", "false")

    settings()
    expect(page.locator("#check-arm")).to_contain_text("油门降至 5% 以内")
    page.locator("#layout-split").tap()
    page.locator("#rate-half").tap()
    expect(page.locator("#val-thr")).to_have_text("0%")
    close()
    touch("touchStart", pos(left, 1), pos(right, 2))
    touch("touchMove", pos(left, 1, -0.4), pos(right, 2, dy=-0.4))
    check_axes(pitch="-12.5°")
    touch("touchEnd")
    touch("touchStart", pos("#yaw-left", 1))
    check_axes(yaw="-65°/s")
    touch("touchEnd")
    check_axes()
    touch("touchStart", pos("#btn-arm-toggle", 1))
    touch("touchMove", pos("#btn-arm-toggle", 1, dy=-1.2))
    page.wait_for_timeout(680)
    touch("touchEnd")
    expect(arm).to_have_attribute("aria-pressed", "false")
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "true")
    expect(page.locator("#btn-ble-connect")).to_be_disabled()
    settings()
    expect(page.locator("#btn-sim-toggle")).to_be_disabled()
    expect(page.locator("#layout-mode2")).to_be_disabled()
    expect(page.locator("#rate-standard")).to_be_disabled()
    expect(page.locator("#hex-frame-view")).to_have_text(re.compile(r"^AA 55 .. 05 "))
    page.locator("#btn-dialog-kill").tap()
    expect(arm).to_have_attribute("aria-pressed", "false")
    check_axes()
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "true")
    touch("touchStart", pos(left, 1), pos(right, 2))
    touch("touchMove", pos(left, 1, dy=-0.35), pos(right, 2, 0.4))
    check_axes(thr="50%", roll="12.5°")
    # A third finger must stop the motors before any of the fingers lift.
    touch("touchStart", pos(left, 1, dy=-0.35), pos(right, 2, 0.4), pos("#btn-kill", 3))
    expect(arm).to_have_attribute("aria-pressed", "false")
    check_axes()
    touch("touchMove", pos(left, 1, dy=-0.42), pos(right, 2, -0.35), pos("#btn-kill", 3))
    touch("touchEnd")
    check_axes()


if __name__ == "__main__":
    dist = Path(__file__).resolve().parents[1] / "dist"
    if not (dist / "index.html").is_file():
        raise SystemExit("Run npm --prefix controller run build first")
    handler = partial(SimpleHTTPRequestHandler, directory=str(dist))
    with ThreadingHTTPServer(("127.0.0.1", 0), handler) as server, sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", headless=True)
        Thread(target=server.serve_forever, daemon=True).start()
        try:
            page = browser.new_page(viewport={"width": 915, "height": 412}, has_touch=True)
            errors = []
            page.on("pageerror", lambda err: errors.append(str(err)))
            page.goto(f"http://127.0.0.1:{server.server_port}", wait_until="networkidle")
            verify_preflight(page)
            print("[PASS] Web and native preflight, blocked connection preserves simulation, no automatic picker")
            page.reload(wait_until="networkidle")
            verify_connection_recovery(page)
            print("[PASS] BLE cancel, late result during simulation, connection timeout and locked retry")
            page.reload(wait_until="networkidle")
            verify_arm_confirmation(page)
            print("[PASS] Motor command consistency, repeated sequence, late, fault and overdue arm responses")
            page.reload(wait_until="networkidle")
            verify_gamepad_faults(page)
            print("[PASS] Gamepad faults during hold, armed control and pending confirmation, KILL bytes and recovery")
            page.reload(wait_until="networkidle")
            verify_frozen_telemetry(page)
            print("[PASS] Frozen telemetry, silence, recovery, arm lockout, fault and KILL with repeated sequence")
            page.reload(wait_until="networkidle")
            verify_web_ble(page)
            print("[PASS] Web BLE diagnostics, telemetry loss/recovery, arm, KILL, write faults and locked reconnect")
            page.reload(wait_until="networkidle")
            verify_sim_link(page)
            print("[PASS] Offline telemetry gaps, stale arm lockout, KILL during RX loss and TX failsafe")
            page.reload(wait_until="networkidle")
            verify_mobile(page)
            page.reload(wait_until="networkidle")
            verify_controls(page)
            if errors:
                raise RuntimeError(errors)
            print("[PASS] Mobile layouts, dual-touch, split yaw, rate frame, arm hold, kill, focus loss and gamepad disconnect")
        finally:
            server.shutdown()
            browser.close()
