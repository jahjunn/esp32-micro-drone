# UAV-ESP32S3 跨平台低延迟蓝牙手柄与地面站 (`controller/`)

与机载通信模块 [`firmware/src/comm/protocol.h`](../firmware/src/comm/protocol.h) 严格字节级对齐的前端与移动端遥控工程（**Web Bluetooth API + Web Gamepad API + Capacitor 原生壳**）。

| 主操控界面（人工地平仪 / 实时电压 / 双拇指触控摇杆） | 设置与仿真测试弹窗（原生 `<dialog>` / 极简操作） |
|:---:|:---:|
| ![地面站主界面](../docs/images/controller-cockpit.jpg) | ![设置与仿真面板](../docs/images/controller-dialog.jpg) |

---

## 1. 核心架构与低延迟特性

1. **13 字节紧凑二进制下行帧 (`0xAA 0x55`) + 19 字节遥测上行帧 (`0x55 0xAA`)**：
   - 全程小端序 (`Little-Endian`) 二进制 `DataView` 打包，带 `CRC-8 (poly=0x07)` 校验；
   - 单包低于 BLE 默认 20 字节 ATT 载荷上限，无需分包。
2. **输入采样与蓝牙发包解耦（目标 50 Hz）**：
   - 触屏 `PointerEvents` 与实体手柄 `Gamepad API` 仅更新内存变量；
   - 独立 `20ms (50Hz)` 定时器使用 `Write Without Response` 发送最新帧，若上一帧尚未完成则自动跳过，减少应用层排队。固件按 20 Hz 目标发送遥测通知，实际频率与延迟待测。
3. **触屏双摇杆与安全联锁**
   - **Mode 2 双杆（默认）**。左杆纵向调油门，横向转机头。两轴独立限幅，松手后偏航归零，油门保持。右杆前推为负俯仰，右推为正横滚，松手两轴回中。
   - **独立油门**。左杆忽略横向移动，按住左转或右转键控制机头，松手停止转向。两种触屏布局下，实体手柄均采用 Mode 2。
   - **舵量**。右杆保持 4% 中心死区和 0.35 三次方 Expo。标准档最大目标倾角为 ±25°，小舵量档通过控制帧 bit 2 切换至 ±12.5°。偏航仍按 ±180°/s 换算。布局和舵量仅在上锁或未连接时可切换，切换会将摇杆归零，刷新后恢复默认。
   - **解锁确认**：地面站检查当前遥测、上锁、电压 ≥3.50 V、综合倾角 ≤60° 和油门 ≤5%，长按后最多等待 1.5 秒确认。等待期间发送零油门和零姿态指令，超时撤回请求。陀螺校准与当前 IMU 样本条件由飞控判定。
   - **安全护栏**：`KILL 急停` 尝试连发 3 帧急停包，送达依赖 BLE，切后台或锁屏自动上锁和归零。已解锁时断链会在飞控侧锁存停机，重连后地面站先发上锁帧，重新解锁需再次长按。
4. **内置离线飞控仿真闭环 (`QuadSimulator`)**：
   - 页面默认进入离线仿真，读取编码后的 13 字节指令，可在右上角齿轮中演练解锁联锁、低压告警、严重低压锁存、大倾角保护和控制帧中断。仿真使用简化姿态模型验证安全状态与混控规则。

---

## 2. 手机使用须知（横屏双拇指）

- **布局**。建议横屏双拇指操作，可点右上角全屏图标。竖屏时仪表移到双杆上方。横竖屏切换会释放当前触点，保留油门，偏航和右杆回中。若切换伴随窗口失焦或页面隐藏，按失焦保护处理。
- **摇杆手感**。在任意一侧的摇杆区域落指后相对拖动，落指本身不抬高油门。下方显示操纵输入，中央仪表显示飞控回传姿态，电机输出在齿轮菜单中查看。解锁时油门在 5% 以内属于地面怠速区。
- **遥测**。上行超过 500 ms 未收到有效遥测时，隐藏旧姿态、电压和电机读数并阻止新解锁。此时仍可操作急停。遥测超时与飞控判定下行失联是两件事。
- **防误触**：`解锁/上锁` 需**长按 0.6 秒**（触屏或按钮聚焦后按住 Enter）。解锁被拒后等待上锁确认，再重新长按。手柄急停后先松开 B 键，增量油门回中；红色 `急停` 在触点按下时执行。解锁和等待确认期间不能切换连接或操控配置。
- **安全联动**。页面会尝试申请屏幕常亮。失焦、隐藏、离开页面或手柄断开时清空输入，已解锁时尝试急停。浏览器事件、振动和蓝牙写入均需真机验证。
- **蓝牙环境**。确认页面处于安全上下文且浏览器提供 `navigator.bluetooth`。局域网 HTTP 地址只适合界面和仿真。可用受信任的 HTTPS 页面，或在 Android 调试环境执行 `adb reverse tcp:5173 tcp:5173`，再从手机访问 `http://localhost:5173`。
- **实机范围**。当前 BLE 控制特征未配置操作者身份认证，仅在受控环境按[无桨验收表](../docs/BENCH.md)联调。浏览器模拟回归不验证真机连接或原生 App。

---

## 3. 快速运行指南

### 方式 A：零依赖极速启动（立即可用，无需等待 `npm install`）

项目内置了基于 Node.js 24 类型剥离功能的开发服务器，直接在项目根目录执行：

```bash
# 1. 运行协议与摇杆数学自检单测
node controller/test/verify_protocol.mjs

# 2. 启动地面站与手柄 Web 服务 (http://localhost:5173)
node controller/dev_server.mjs
```

电脑可用 Chrome / Edge 打开 `http://localhost:5173`。手机访问电脑局域网 HTTP 地址可调试界面与离线仿真；真实 Web Bluetooth 连接需要手机信任证书的 HTTPS 页面，或使用 Capacitor 原生 App。手机上的 `localhost` 指手机本身。

Web Bluetooth 的安全上下文要求见 [Chrome 官方文档](https://developer.chrome.com/docs/capabilities/bluetooth#https_only)。

### 方式 B：Vite 开发与 Capacitor 工程准备

仓库包含[平台配置](capacitor.config.json)和 BLE 适配代码。下面以 Android 为例，先安装对应平台工具链。平台目录只在首次添加时生成。原生权限、构建、安装及实机蓝牙尚待验证。

```bash
cd controller
npm ci

# 启动 Vite 热重载开发服务器
npm run dev

# 停止开发服务器后，构建 Web 资源并准备 Android 工程
npm run build
npx cap add android
npx cap sync android
npx cap open android
```

### 可选的浏览器回归

先在仓库根目录运行 `npm --prefix controller ci` 安装前端依赖。在已安装 Chrome 和 Python Playwright 的电脑上，从仓库根目录执行以下命令。脚本使用临时本机端口、模拟 Web Bluetooth 设备与离线仿真，检查连接与解锁回执、故障停机后断开、横竖屏布局、双指联动、偏航回中、舵量帧、长按、第三指急停、失焦与模拟手柄掉线，结束时自动退出。

```sh
npm --prefix controller run build
python controller/test/verify_browser.py
```
