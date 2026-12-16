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


def verify_web_ble(page):
    """Exercise the production Web Bluetooth adapter with an in-memory GATT peer."""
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
      window.bootFault = false;
      telemetry.startNotifications = async () => telemetry;
      const control = {writeValueWithoutResponse: async view => {
        const frame = new Uint8Array(view.buffer, view.byteOffset, view.byteLength);
        if (frame.length !== 13 || frame[0] !== 170 || frame[1] !== 85 ||
            crc8(frame.slice(0, 12)) !== frame[12]) return;
        framesSent.push(Array.from(frame));
        const state = bootFault ? 4 : frame[3] & 1;
        const reply = new Uint8Array(19);
        reply.set([85, 170, frame[2], state, 110, 15]); // 3950 mV
        if (state === 1 || window.mockMotorActive) reply.fill(12, 12, 16);
        reply[18] = crc8(reply.slice(0, 18));
        telemetry.value = new DataView(reply.buffer);
        telemetry.dispatchEvent(new Event('characteristicvaluechanged'));
      }};
      device.name = 'UAV-test';
      device.gatt = {
        connected: false,
        async connect() { this.connected = true; return this; },
        async getPrimaryService(id) { if (id === uuid(1)) return this; },
        async getCharacteristic(id) {
          if (id === uuid(2)) return control;
          if (id === uuid(3)) return telemetry;
        },
        disconnect() {
          this.connected = false;
          device.dispatchEvent(new Event('gattserverdisconnected'));
        },
      };
      Object.defineProperty(navigator, 'bluetooth', {
        value: {requestDevice: async () => device}, configurable: true
      });
    }""")
    connect = page.locator("#btn-ble-connect")
    arm = page.locator("#btn-arm-toggle")
    connect.click()
    expect(page.locator("#conn-label")).to_have_text("UAV-test")
    expect(page.locator("#flight-state-pill")).to_have_text("已上锁")
    assert page.evaluate("framesSent[0][3] & 3") == 0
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
    expect(connect).to_be_disabled()
    page.evaluate("window.mockMotorActive = false")
    expect(connect).to_be_enabled(timeout=1500)
    arm.click(delay=750)
    expect(arm).to_have_attribute("aria-pressed", "false")
    connect.click()
    expect(page.locator("#conn-label")).to_have_text("未连接")


def verify_mobile(page):
    """Check independent touch pointers, release, cancellation and rate selection."""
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
        for selector in ["#btn-kill", "#btn-settings", "#btn-arm-toggle",
                         "#stick-left-zone", "#stick-right-zone", ".horizon-bezel",
                         "#val-thr", "#val-yaw", "#val-pitch", "#val-roll"]:
            box = page.locator(selector).bounding_box()
            assert box and box["width"] > 0 and box["height"] > 0, (w, h, selector, box)
            assert 0 <= box["x"] <= w - box["width"] and 0 <= box["y"] <= h - box["height"], (w, h, selector, box)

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
            verify_web_ble(page)
            print("[PASS] Web BLE mock connection, arm acknowledgement, emergency stop and fault disconnect")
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
