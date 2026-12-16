# 纠错清单（ERRATA / 修复进度台账）

> **用途**：把每一次代码复核发现的问题固化下来，下次复核时**逐条勾选**，形成可追踪的修复进度。
> **怎么维护**：查出问题 → 在 §2 主表加一行（分配新 ID）→ §3 写详情与验收标准 → 修好后把状态改成 ✅ 并补证据 → 复核通过后移到 §4 归档 → §7 追加一行变更记录。
> **最近复核**：2026-11-25。开机解锁、断链锁存与闭环仿真见 §10；第三方审查复核见 §9。

---

## 0. 使用约定

### 0.1 状态图例

| 图标 | 含义 | 谁来改 |
|:---:|---|---|
| ⬜ | 已确认，未动工 | — |
| 🟨 | 部分修复 / 修了但缺验收 | 修复者 |
| ✅ | 代码已改，**待复核** | 修复者 |
| ✔ | 复核通过，已归档 | 复核者 |
| ⛔ | 判定不修（附理由） | 复核者 |

### 0.2 「修好了」的判定标准（三条全满足才算 ✅）

1. **代码改对了** —— 不是绕过去，也不是改测试迁就代码；
2. **有断言兜底** —— 至少一条 `CHECK()` 会在旧代码上失败、在新代码上通过；
3. **在干净环境跑过** —— 删掉编译产物重新编译，全绿，且失败时退出码非 0。

> 只满足第 1 条的，状态一律记 🟨，不算完成。这条规则就是防「假绿灯」。

### 0.3 级别定义

| 级别 | 含义 |
|:---:|---|
| **P0** | 会让飞机摔掉、飞丢，或者根本飞不起来 |
| **P1** | 首飞前必须解决，否则现场必然踩坑 |
| **P2** | 首飞后优化，不影响安全性 |
| **P3** | 文档 / 可读性 |

---

## 1. 总览

| 统计项 | 数量 |
|---|---|
| 待修总计（未进 §4 归档） | **17**（其中 `✅待复核` 9 / `🟨进行中` 0 / `⬜未动工` 8） |
| 已闭环归档 | 9 |
| 判定不修 | 1 |
| 其中通过「有断言」验收的 | 8 / 9（仅 R4 靠配置检查，无断言） |
| 第 3 轮新增（F-01~F-06） | 6（P1 × 3 / P2 × 3，详见 §3 第 3 轮小节） |

**当前验证**：9 套 C 测试、3 套 Node 测试、前端生产构建与 ESP32-S3 固件构建通过。控制器身份认证、磁力计融合和设备验证仍待完成。

---

## 2. 待修主表

> 按级别排序。下次复核时**只改「状态」列**，不动其他列，便于 diff。

| ID | 级别 | 问题（一句话） | 位置 | 状态 | 首次记录 |
|:---:|:---:|---|---|:---:|:---:|
| E-01 | **P0** | 偏航杆输入无人读取，打偏航电机无差动 | `controller.h:85,300` | ✅ | 11-07 |
| E-02 | **P0** | 倾角 >60° 立即断电机 → 本可救回的姿态直接坠机 | `safety.h:94-96,122` | ✅ | 11-07 |
| E-07 | **P0** | 无 `main.cpp` / `config.h` / MPU6050 驱动，控制器无硬件入口 | `firmware/src/` | ✅ | 11-07 |
| E-03 | P1 | 陀螺校准单窗口微振过于严苛 + 缺少校准状态可见性 | `controller.h:148-176` | ✅ | 11-07 |
| E-04 | P1 | 手柄断连/切后台只回中弹簧轴，不 disarm，油门轴不归零 | `main.ts` / `flight_logic.ts` | ✅ | 11-07 |
| F-01 | **P1** | 控制任务无心跳监控，卡死时 PWM 保持最后占空比 → 定速飞走 | `main.cpp:65-152` / `main.cpp:155+` | ✅ | 11-08 |
| F-02 | **P1** | I2C 失败帧用「假水平」加速度喂 Mahony，40 拍可拉偏 5.7° | `controller.h:231-236,272-275` | ✅ | 11-08 |
| F-03 | **P1** | BLE 断连回调上下文里直接 `startAdvertising()`，可能卡死协议栈 | `ble_server.cpp:44-54` | ✅ | 11-08 |
| E-05 | P2 | 怠速→飞行存在占空比阶跃；5% 分界点不连续 | `controller.h:267-272,306` | ✅ | 11-07 |
| E-06 | P2 | 满油门时四路同时顶满，姿态权限归零 | `controller.h` / `mixer.h` | ✅ | 11-07 |
| F-04 | P2 | `ble_comm_get_command()` 的 `millis()` 竞态 → 4.29e9 ms 假失联 → 锁存 FAILSAFE | `ble_server.cpp:127-146` | ✅ | 11-08 |
| F-05 | P2 | 内环积分权限仅 0.016（4%），2 mm 偏心需 ≈0.07 → 恒定 2~3° 倾角 | `controller.h:127-129` | ✅ | 11-08 |
| F-06 | P2 | 5% 油门门槛处推力≈0 但差动权限满格（四路 12%~47% 抖） | `controller.h:335-341` | ✅ | 11-08 |
| C-01 | P2 | 磁力计驱动已写但暂未接入融合，阶段1为偏航角速度保持 | `mahony.h` / `qmc5883p.cpp` | ⬜ | 11-06 |
| C-02 | P2 | PID 的 `output_limit` 固定，不随混控余量收紧 | `controller.h:279-302` | ⬜ | 11-06 |
| C-03 | P2 | 内环 `dt` 固定 0.0025，上板后需实测循环 `dt` 并钳位 | `controller.h` / `main.cpp` | ✅ | 11-06 |
| C-04 | P3 | 头文件统一补齐物理单位注释（rad/s、rad、[0,1]、[g]） | 全 `flight/*.h` | ✅ | 11-06 |

---

## 3. 待修详情

### E-01　偏航杆完全不生效　P0
- **根因**：`controller.h` 外环计算后遗漏 `fc->desired_rate.z = cmd.yaw_rate_target;`，导致 `desired_rate.z` 恒为 `0`。
- **修法**：恢复 `fc->desired_rate.z = cmd.yaw_rate_target;`，并在 `test_controller.c` 补齐四通道（Throttle / Roll / Pitch / Yaw）端到端差动断言。
- **进度**：✅ 已改并编译运行全绿（`test_controller.exe` 断言 `5a/5b` 通过）。

### E-02　倾角 >60° 立即切电　P0
- **根因**：瞬时阵风吹过 `60°` 与真倒扣（`>110°`）或持续失控未区分，第 1 拍直接切电导致本可自稳救回的姿态直接坠机。
- **修法**：基于三维投影 `cos_tilt = cosf(roll) * cosf(pitch)`（消除仰角万向锁盲区并防 NaN）做分级保护——`>110°`（倒扣）及地面怠速（`≤5%`）翻倒单拍立即 `FAILSAFE`；飞行中（`>5%`）处于 `>60°` 时归零摇杆目标并将油门上限压至 `45%`（保留 `LOWBAT_LAND` 25% 上限覆盖；悬停推力及恢复性能尚未标定），滞回退出角设 `45°` 防撞墙反弹清零计时，连续 `0.8s`（320 拍）未回到 `≤45°` 则判定失控切入 `FAILSAFE`。
- **进度**：✅ 代码与 `test_safety.c`（含 `9a~9f` 与 `5c`）已于本机清理重编（`test_safety.exe`）并全绿通过，待最终复核归档。

### E-03　陀螺仪校准容差与状态提示　P1
- **根因**：`0.15 rad/s` 峰峰值在桌面风扇微振下易反复清零，且未向遥测暴露“正在校准”状态（注：**严禁在手晃未校准通过时超时强行解锁起飞**，必须保证安全底线）。
- **修法**：按 `AGENTS.md` 保持静止峰峰值阈值 `0.15 rad/s`，通过校准标志提供可观测性；校准失败时检查运动与振动来源。
- **进度**：2026-11-23 已将历史放宽的 `0.25f` 恢复为 `0.15f`，并补充 `0.18 rad/s` 必须重采、`0.10 rad/s` 可完成校准的断言。保留 `controller_is_calibrating()` 与状态灯提示。

### E-04　手柄断连 / 切后台不上锁 + 前端 FRD/仿真器对齐　P1
- **根因**：`visibilitychange`、`blur`、`gamepaddisconnected` 仅回中弹簧轴，未强制 `disarm` 与归零油门；同时复核发现地面站还存在三处高危隐蔽缺陷：① 右杆前推/`▲ 前微调` 直传正值 `pitch = +1000` 与固件 FRD（`+Pitch=抬头`）符号相反导致前推反飞；② Xbox 弹簧左摇杆在 `50%` 居中死区跳过更新导致悬停段油门卡死跳跃；③ `ble_adapter.ts` 离线仿真器仍沿用旧版混控符号与立即 >60° 切电，且缺少 `LOWBAT_LAND` 单向锁存。
- **修法**：抽离零 DOM 依赖的 `controller/src/flight_logic.ts`——统一 `visibilitychange`/`blur`/`pagehide`/`gamepad-disconnect`（含 `GamepadPoller` 掉线下降沿）与 `ble-disconnect` 的强制 `disarm` + 油门归零 + `KILL` 急停包；将 Mode-2 前推与 `▲ 前微调` 映射为 FRD 负俯仰；补齐增量油门与直映 Soft-Takeover 防暴冲；将 `QuadSimulator` 与新版 `mixer.h`/`safety.h`（E-02/§6）1:1 对齐。
- **进度**：✅ 已完成重构，`verify_protocol.mjs`（4 项）与 `verify_controller.mjs`（6 大组全链路断言，含 `stripTypeScriptTypes`）均在 Node 24 实测全绿通过。

### E-05 & E-06　怠速→飞行连续衔接与满油门姿态余量　P2
- **根因**：`throttle = 0.05` 怠速输出 `0.12`，`0.06` 跳变至 `0.1728`；`throttle = 1.0` 时无姿态差动余量。
- **修法**：将飞行区间 `(0.05, 1.0]` 平滑线性映射至混控输入 `(0.0, 0.95]`，使 `0.05` 处精确衔接 `0.12` 零阶跃，同时在 `1.0` 满杆时保留 `5%` 混控余量供三轴纠偏。
- **进度**：✅ 已改并编译运行全绿（`test_controller.exe` 断言 `6`、`7` 通过）。

### E-07　硬件驱动与 `main.cpp` 上板集成　P0
- **范围**：新增 `config.h`、`drivers/mpu6050.*`、`drivers/motor_out.*`、`drivers/vbat.*`、`drivers/status_led.*` 与双核调度入口 `main.cpp`（`Core1` 由 400Hz `esp_timer` 触发控制 + I2C、`Core0` BLE + 20Hz 遥测 + LED）。
- **进度**：✅ 代码落盘并由用户执行 `pio run -d firmware` 编译成功，生成 `firmware.bin` 镜像（RAM 14.0%，Flash 14.9%）；待硬件到货台架烧录实测。
- **验收标准**：`pio run` 编译通过；拆桨台架实测姿态与 BLE 回传平稳对齐真实倾斜方向。

### C-01 ~ C-04　后续结构优化清单　P2/P3
- **C-01（航向观测，P2）**：`qmc5883p.cpp` 暂未接入 `mahony_update_imu()`，阶段 1 定位于偏航角速度保持，后续阶段补齐磁力计 9 轴融合并核实文档表述。
- **C-02（动态混控余量，P2）**：大机动时内环 `pid.output_limit` 宜结合油门与差动余量动态收紧，进一步抑制极端饱和反冲。
- **C-03（实测循环 `dt`，P2）**：✅ `controller_step_dt()` 已通过 `test_controller.exe` 桌面断言；`main.cpp` 基于 `esp_timer_get_time()` 的实测采集（钳位至 `[0.5, 1.5] × CTRL_DT`）已随 `pio run` 编译通过生成固件。
- **C-04（物理单位注释，P3）**：✅ 已统一在 `types.h`、`biquad_lpf.h`、`mahony.h`、`pid.h`、`mixer.h`、`safety.h`、`controller.h` 补齐 `[rad/s]`、`[rad]`、`[g]`、`[V]`、`[0.0, 1.0]` 等物理单位注释，且 7 套 C 单测 `-Wall -Wextra` 清理重编零警告全绿通过。

---

### 第 3 轮新增（2026-11-08 全量复审）　F-01 ~ F-06

> **给修复者的执行顺序**：F-02（最小、可写断言）→ F-05 / F-06（纯参数与一行乘法）→ F-01 / F-03 / F-04（集成层，涉及 `main.cpp` 与 `ble_server.cpp`）。
> **共同门槛**：当前为 8 套 C 单测 + 3 套 Node 单测全绿，且固件及前端生产构建通过。第三轮条目保留历史背景。
> **⚠ 注意**：第 3 轮复核已确认 `E-01/E-02/E-07/E-03/E-04/E-05/E-06/C-03/C-04` 在代码层成立，**本轮不要回改这些**，尤其是串级结构、分级倾角保护与 `norm_thr` 映射（`controller.h:337-338`），改动它们会破坏已验证过的闭环行为。

#### F-01　控制任务无心跳监控，卡死即定速飞走　P1
- **位置**：`main.cpp:65-152`（`vControlTask`）、`main.cpp:155+`（`vCommTask`）
- **现象**：`vControlTask` 一旦停摆（栈溢出、`Wire` 死锁、内存踩踏），`motor_out_write()` 不再被调用，LEDC 保持最后一次占空比 —— 20 kHz PWM 持续驱动四路电机，飞机会以固定推力飞走。`main.cpp:131-136` 的总闸门是**逻辑层**判断，任务不跑就永远执行不到；`platformio.ini` 也未把该任务挂到 `esp_task_wdt`。
- **修法**：
  1. 新建 `firmware/src/flight/heartbeat.h`（纯 C、无 Arduino 依赖，可桌面单测）：
     ```c
     #pragma once
     #include <stdint.h>
     #include <stdbool.h>

     // 心跳超时判定：now / last 均为 millis() 毫秒计数，uint32 差值天然回绕安全
     static inline bool heartbeat_stale(uint32_t last_seen_ms, uint32_t now_ms, uint32_t timeout_ms) {
         return (uint32_t)(now_ms - last_seen_ms) > timeout_ms;
     }
     ```
  2. `config.h` 增加 `#define CTRL_HEARTBEAT_TIMEOUT_MS 200U`（= 80 个控制周期）。
  3. `main.cpp` 增加 `static volatile uint32_t s_ctrl_heartbeat_ms = 0U;`；在控制任务**每拍末尾**（`portEXIT_CRITICAL(&s_telem_mux);` 之后）写 `s_ctrl_heartbeat_ms = (uint32_t)millis();`；`!s_imu_boot_ok` 的提前 `continue` 分支（`main.cpp:89-100`）里也要写一次，避免上电未接 MPU 时误触发。
  4. `vCommTask` 每轮 20 Hz 开头：
     ```c
     if (heartbeat_stale(s_ctrl_heartbeat_ms, (uint32_t)millis(), CTRL_HEARTBEAT_TIMEOUT_MS)) {
         motor_out_stop_all();   // 控制拍停摆 → 强制断桨
     }
     ```
- **验收**：新增 `firmware/test/test_heartbeat.c`，四条断言：`(1000,1100,200)==false`、`(1000,1300,200)==true`、回绕 `(0xFFFFFF00u,0x00000100u,200)==true`、`(0xFFFFFF00u,0xFFFFFF10u,200)==false`；并把 `heartbeat` 追加进 §5 测试数组。

#### F-02　NaN 帧把「假水平」灌进 Mahony，40 拍可拉偏 5.7°　P1
- **位置**：`controller.h:231-236`（NaN 替换）、`controller.h:272-275`（Mahony 调用）、`main.cpp:105-121`（I2C 失败传 NAN）
- **现象**：`mpu6050_read()` 失败时传入全 NAN，`controller.h:233` 用 `{0,0,1}` 顶替加速度并**照常**调用 `mahony_update_imu()`。Mahony 的误差项 `e = a × v` 会把这帧假水平当成真实量测：机身实际倾 30° 时 `|e| ≈ 0.5`，kp = 2.0 下每拍拉 0.14°，连续 40 拍（100 ms）累计 **≈ 4~5.7°**（经 40 Hz 加计 LPF 后约 4°），再以 τ ≈ 0.5 s 缓慢回正。这把「NaN 防火墙」的意图用反了——防火墙应只保证滤波器不中毒，而不是伪造一个姿态量测。
- **修法**：
  1. `mahony.h` 增加「只积分、不修正」入口（**复用**现有四元数积分段，抽成内部函数，勿复制粘贴）：
     ```c
     static inline void mahony_update_gyro_only(Mahony_t *m, Vector3_t gyro, float dt) {
         Vector3_t g = { gyro.x - m->ix, gyro.y - m->iy, gyro.z - m->iz };  // 已学零偏仍要持续补偿
         mahony_quat_integrate(m, g, dt);                                    // 抽出现有积分段
         mahony_normalize(m);
     }
     ```
  2. `controller.h`：在 `controller.h:232` 之前求 `bool sample_valid = controller_vec3_is_finite(raw_gyro_frd) && controller_vec3_is_finite(raw_accel_frd);`；NaN 分支仍把 `raw_gyro_frd = fc->gyro_bias`（保证 LPF 与校准器不吃 NAN），但把 `controller.h:275` 改为：
     ```c
     if (sample_valid) {
         mahony_update_imu(&fc->ahrs, gyro_filt, accel_filt, dt);
     } else {
         mahony_update_gyro_only(&fc->ahrs, gyro_filt, dt);
     }
     mahony_to_euler(&fc->ahrs, &fc->attitude);
     ```
  3. 加计 LPF 仍每拍喂 `accel_filt`（保持滤波器连续），只是该拍不参与修正。
- **验收**：`test_controller.c` 新增断言——先喂 300 拍倾斜数据（例如 `accel = {0.0f, 0.5f, 0.866f}`，约 30° 倾角）让姿态收敛并记录 `roll_before`；再注入 40 拍全 NAN 帧；断言 `fabsf(fc.attitude.roll - roll_before) < 1.0°`。**用变化量而不是绝对角**，避免符号/轴争议。旧代码在这 40 拍里会变化 4° 以上，断言必失败。

#### F-03　BLE 断连回调里直接重开广播　P1
- **位置**：`ble_server.cpp:44-54`（`onDisconnect` 内 `ble_server.cpp:53`）
- **现象**：Bluedroid 的 GATT 回调运行在协议栈任务上下文，此处直接调 `BLEDevice::startAdvertising()` 有概率返回 `ESP_ERR_NO_MEM` 或阻塞协议栈，表现为**断连后再也搜不到设备、必须复位**。控制环在 Core1 不受影响，属可用性问题而非安全问题。
- **修法**：新增 `static volatile bool s_need_readvertise = false;`，`onDisconnect` 只置位；新增 `void ble_comm_poll(void)`（`ble_server.h` + `ble_server.cpp`）：
  ```c
  void ble_comm_poll(void) {
      if (s_need_readvertise) {
          s_need_readvertise = false;
          BLEDevice::startAdvertising();
      }
  }
  ```
  `vCommTask` 中每 50 ms 调用一次 `ble_comm_poll();`（可用 `tick % 2` 分频，20 Hz→10 Hz 略慢无妨，建议直接 20 Hz 调用）。
- **验收**：`pio run` 编译通过 + 实机：手机主动断开后 3 s 内能重新扫到 `UAV-ESP32S3`，连续断连 10 次无卡死。

#### F-04　`millis()` 竞态导致假失联　P2
- **位置**：`ble_server.cpp:127-146`（`now_ms` 在锁外读取）、`ble_server.cpp:69-74`（写入端同理）
- **现象**：写端在临界区内写 `s_last_rx_ms = now_ms`（该 `now_ms` 读于进锁之前），读端也在锁外读 `now_ms` 再进锁。极窄窗口下 `last_ms > now_ms`，`(uint32_t)(now_ms - last_ms)` 下溢成 ≈ 4.29e9 ms → 单拍判成失联 → **锁存 FAILSAFE（需拨杆才解除）**。按 50 Hz 写、约 200 ns 窗口估算，概率约 1e-5 / 秒。
- **修法**：
  1. `ble_comm_get_command()` 把 `uint32_t now_ms = millis();` 移到 `portENTER_CRITICAL` **之后**；
  2. 计算年龄时加防御：`uint32_t age = (now_ms >= last_ms) ? (now_ms - last_ms) : 0U;`
  3. `onWrite()` 同样把 `millis()` 挪进临界区。
- **验收**：代码审查（窗口无法稳定复现）；在代码注释中写明「必须在锁内取时，否则会下溢为 4.29e9 假失联」。

#### F-05　内环积分权限仅 4%，配不平重心偏心　P2
- **位置**：`controller.h:127-129`（`integral_limit = 0.20`、`ki = 0.08`）
- **量化**：`i_term` 上限 = 0.08 × 0.20 = **0.016**，占内环输出上限 0.40 的 4%。按 45 g 整机、21 mm 力臂估算，2 mm 电池偏心需 ≈ 0.07 的归一化力矩配平 —— **超出积分能力 4 倍**，表现为「总往一边飘、打杆修正后松杆又飘回去」的恒定 2~3° 倾角，而不是发散。
- **修法**：`pid_init(&fc->rate_roll_pid, 0.25f, 0.08f, 0.004f, 1.20f, 0.40f);` 与 `rate_pitch` 同步（`i_term` 上限 0.096 ≈ 24%）；`rate_yaw` 保持 `0.20f` 不动。
- **验收**：`test_pid.c` 新增：`ki = 0.08, int_limit = 1.2`，setpoint = 0、measured 恒 0.2（等效 0.2 rad/s 稳态偏差，dt 取 0.0025）跑 **1200 拍（3 s）**，断言 **`fabsf(pid.integral * pid.ki) >= 0.04`**（误差为负、积分为负，务必取绝对值；旧参数最多到 0.016，断言必失败）。

#### F-06　5% 油门门槛处推力≈0、差动权限满格　P2
- **位置**：`controller.h:335-341`
- **现象**：`throttle = 0.051` 时 `mix_throttle ≈ 0.001`，但三轴力矩仍可达 ±0.40，经 `mixer_apply_idle` 映射后四路落在 **12%~47%**。地面推杆略过 5% 时电机会剧烈抽动甚至侧倾；空中低油门段则是「没有推力却有满舵权限」。
- **修法**：增加随油门渐入的权限系数：
  ```c
  #define CTRL_AUTH_FULL_THROTTLE 0.15f   // 15% 油门以上给满力矩权限
  float auth = clampf((cmd.throttle - SAFETY_ARM_MAX_THROTTLE) /
                      (CTRL_AUTH_FULL_THROTTLE - SAFETY_ARM_MAX_THROTTLE), 0.0f, 1.0f);
  mixer_quad_x(mix_throttle, roll_torque * auth, pitch_torque * auth, yaw_torque * auth, out_motors);
  ```
  15% 油门对应 `mix_throttle ≈ 0.105`（`apply_idle` 后 0.21），此时满权限差动 0.21 ± 0.35 仍在安全区。
- **验收**：`test_controller.c` 新增：`throttle = 0.051`、`roll_target = 25°`、初始姿态 0°，跑 1 拍后断言 `(max(m1..m4) - min(m1..m4)) < 0.06`（旧代码 ≈ 0.70，必失败）。

#### 本轮观察项（**不列入本轮修复**，避免与已验证行为冲突）
- **vbat ADC 400 Hz 采样**（`main.cpp:86`）：每 2.5 ms 调一次 `analogReadMilliVolts()`，约占 4~8% CPU。可改为 8 拍分频（50 Hz）并把 `CTRL_VBAT_LPF_ALPHA` 由 0.02 提到 0.16（时间常数同为 0.125 s）。**改动的安全性需台架复核，暂缓。**
- **地面怠速分支绕过总闸门**（`controller.h:292-301` 在 `safety_apply_motor_gate` 之前 `return`）：低压锁存态下 12% 怠速不受 25% 缓降门限约束，影响极小。
- **C-02（动态混控余量）**：仍为 ⬜，属 P2 优化，不阻塞首飞。

---

## 4. 已闭环归档

| 编号 | 原问题 | 闭环方式 | 证据 | 日期 |
|:---:|---|---|---|---|
| A1-1 | 无级联环，全局只有一个通用 PID | 新增 `controller.h`：外环 100 Hz 角度 P / 内环 400 Hz 角速度 PID | 311 行总控 + `test_controller.c` | 11-07 |
| A1-2 | 无电机怠速，混控下限 0 | `mixer_apply_idle()` + `MOTOR_IDLE_DEFAULT = 0.12` | `test_mixer.c` 断言四路 ≥ 0.12 | 11-07 |
| A1-3 | 无陀螺零偏标定（靠 ki 自学，τ≈200 s） | `controller.h` 200 拍静止采样 + 未校准禁止解锁 | 零偏误差 < 1e-5 | 11-07 |
| A2-1 | Mahony 无重力窗、积分无界 | 0.5–1.5 g 窗 + ±0.10 rad/s 限幅 + 窗外持续补偿 | 四姿态真值收敛误差 < 0.01° | 11-07 |
| A2-2 | PID 的 D 对误差求导，打杆出尖峰 | 改为测量值微分 + `has_prev` 保护 + 条件抗积分风up | 首拍 −20.0 精确、阶跃 D = 0 | 11-07 |
| A2-3 | LPF 写了但无人调用，加计裸奔 | 陀螺 80 Hz / 加计 40 Hz + 首拍 `biquad_reset_to` 预充电 | 直流增益 1.00000、150 Hz 残余衰减 | 11-07 |
| A3-1 | 5 个测试是假绿灯，永远 exit 0 | 7 套全部带 `CHECK` 宏，失败返回 1 | 全部断言 PASS | 11-07 |
| A3-2 | `types.h` 与 `mixer.h` 符号矛盾 | 统一到 AGENTS.md 的 FRD 契约 | 三轴符号逐一实测符合 | 11-07 |
| R4 | `platform = espressif32` 未锁版本 | 锁定 `espressif32@6.9.0`（core 2.0.17） | `platformio.ini:6` | 11-07 |
| — | 失联 500 ms 对 BLE 太短 | **判定不修**：上行 50 Hz，500 ms = 丢 25 帧，确实该停 | 理由记录，不改代码 | 11-07 |

---

## 5. 复核命令（每次改完跑一遍，PowerShell 5.1）

```powershell
New-Item -ItemType Directory -Force firmware/test/output | Out-Null
foreach ($t in @("biquad_lpf", "mahony", "pid", "mixer", "safety", "controller", "protocol", "heartbeat")) {
  Remove-Item "firmware/test/output/test_$t.exe" -ErrorAction SilentlyContinue
  gcc -O2 -std=c11 -Wall -Wextra -Werror=return-type "firmware/test/test_$t.c" -lm -o "firmware/test/output/test_$t.exe"
  if ($LASTEXITCODE -ne 0) { Write-Error "BUILD_FAIL: $t"; break }
  & ".\firmware\test\output\test_$t.exe"
  if ($LASTEXITCODE -ne 0) { Write-Error "TEST_FAIL: $t"; break }
}
D:\Nodejs\node.exe controller/test/verify_protocol.mjs
D:\Nodejs\node.exe controller/test/verify_controller.mjs
```

> `firmware/test/output/` 与 `*.exe` 不应提交至 git。

---

## 6. 评分趋势（历史基线留档）

| 维度 | 11-06（第 1 轮） | 11-07（第 2 轮） | 11-08（第 3 轮） | 说明 |
|---|:---:|:---:|:---:|---|
| 需求定义 | 9.0 | 9.0 | 9.0 | — |
| 硬件 | 2.0 | 2.0 | 2.0 | 板框 v8 仍待改 φ8.6 8520 孔位 |
| 固件算法 | 7.0 | 8.5 | 8.5 | 串级/标定/怠速/分级救机均已闭环，1-DOF 仿真验证 |
| 固件集成 | 0.5 | 0.5 | 5.0 | 驱动 + 双核调度落盘且 `pio run` 构建通过，待台架 |
| 地面站 | 6.5 | 6.5 → 升级中 | 7.5 | Step 3 重构后断连保护 / 防暴冲 / 仿真器对齐 |
| 测试 | 3.0 | 7.0 | 7.5 | 64 条 C 断言零告警 + 2 套 Node 全链路 |
| 文档 | 8.0 | 8.0 | 8.0 | 统一维护 `docs/ERRATA.md` |
| 工程化 | 3.0 | 4.0 | 5.5 | 版本锁定 + 构建可复现，缺看门狗与黑匣子 |
| **综合** | **4.7** | **6.8** | **7.6** | 无 P0；3 条 P1 属「平时不显形、出事要命」型 |

---

## 7. 变更记录

| 日期 | 轮次 | 动作 | 执行者 |
|:---:|---:|---|---|
| 11-06 | 1 | 首轮全仓审查 | AI |
| 11-07 | 2 | 二次复核：关闭 9 条、建立 `docs/ERRATA.md` 持续追踪台账 | 协作 |
| 11-08 | 2.1 | Step 1（E-01/E-05/E-06 ✅，E-03 🟨）实测全绿；落地 Step 2（E-02 分级倾角保护待编译验收） | 协作 |
| 11-08 | 2.2 | Step 3（E-04 ✅）：地面站断连/切后台强制上锁归零、Mode-2->FRD 俯仰方向纠偏、防暴冲油门、仿真器 1:1 对齐及 Node 全链路单测全绿 | 协作 |
| 11-08 | 2.3 | 合并保留原中文稿中的复核命令/评分基线/详情条目，删除重复文件 `docs/纠错清单.md` | 协作 |
| 11-08 | 2.4 | 移动端地面站体验升级：用原生 `<dialog>` 修复设置弹窗无法退出缺陷；按手机触控极简诉求移除舵量/双微调按钮、隐藏无物理手柄时的油门切换项；修正摇杆视觉位移与手指 1:1 比例 | 协作 |
| 11-08 | 2.5 | Step 4（E-07 / E-03 / C-03 / C-04 🟨）：补齐 `config.h`、`mpu6050`、`motor_out`、`vbat`、`status_led`（WS2812 五态+校准灯语）、双核 `main.cpp`（400Hz `esp_timer` + 实测 `dt` 钳位）及全算法头文件单位注释 | 协作 |
| 11-08 | 2.6 | 本机 `gcc` 清理重编 7 套 C 单测与 2 套 Node 单测全绿通过，`E-02`、`C-04` 转 ✅；`E-07`/`E-03`/`C-03` 待 PlatformIO 编译及实机台架验收 | 协作 |
| 11-08 | 2.7 | 沉淀第 8 章《错题反思与工程实战经验总结》（坐标系契约、移动端防死锁、单向锁存与真断言哲学）；同步更新工作看板 | 协作 |
| 11-08 | 2.8 | ESP32-S3 交叉工具链拉取就绪，pio run -d firmware 一次编译成功生成 firmware.bin（RAM 14.0% / Flash 14.9%），E-07、E-03、C-03 全面转 ✅ 闭环 | 协作 |
| 11-08 | 3.0 | **第 3 轮全量复审**：独立复验轴系映射（8 组姿态误差 < 0.01°）与 1-DOF 闭环仿真（20° 阶跃 1.7 s 稳定、零超调、内外环带宽比 3.4×），确认 E-01/E-02 闭环成立；新增 F-01~F-06 | AI |
| 11-08 | 3.1 | 修正上一轮「固件从未编译」的误判：`firmware/.pio/build/.../firmware.bin`（09:37）晚于全部源码（08:18），构建产物有效；本轮不再把「未编译」列为阻断项 | AI |

---

## 8. 错题反思与工程实战经验总结（Lessons Learned）

> **导语**：每一次踩坑，都是物理规律对工程傲慢的严厉修正。以下提炼自本项目在全栈重构、审查与移动端实飞调试过程中的五大核心实战经验，作为团队后续软硬件开发、上板调参和版本迭代的避坑指南。

### 8.1 坐标系与符号链必须建立“端到端全链路契约”
- **原生传感器坐标不等于飞控坐标**：MPU6050 驱动先按[贴装角](HARDWARE_PIN_AND_FIRMWARE_CHANGES.md)将芯片数据转换为机体 **FLU（前左上）** 系，静止时测得的垂直支撑比力为 $+1g$。飞控算法统一以 **FRD（前右下）右手系**为唯一物理基准。**严禁直接把驱动层的原始读数裸传给姿态解算**，必须经过 `controller_map_flu_to_frd()` 转换（角速度映射为 `{gx,-gy,-gz}`；加计比力先旋转至 FRD，再额外取反得到 Mahony 的重力观测 `{-ax,+ay,+az}`，故输出 z 保持正号），否则加计与重力向量反相，滤波一开机即向倒扣发散。
- **人机操控习惯与动力学姿态的转换边界**：地面站或遥控手柄的航模美国手（Mode-2）习惯是“右摇杆前推向前方加速”，但这在飞行力学中对应的是**低头前飞（FRD 负俯仰，$-Pitch$）**。若遥控链路不假思索地把前推直传为 $+1000$，飞机起飞推杆就会瞬间仰头倒扣。输入合成层（`buildControlInput`）必须在最前端清晰划分职责边界，确保“操作直觉”与“物理定律”各司其职。
- **混控器必须推导力矩差动符号**：不能凭感觉写混控矩阵。必须紧扣物理力矩：Roll 右滚（$+Roll$）要求左侧电机（M3/M4）增速、右侧电机（M1/M2）减速；Pitch 抬头（$+Pitch$）要求前侧电机（M1/M4）增速、后侧电机（M2/M3）减速；Yaw 顺时针（$+Yaw$）要求逆时针桨（M1/M3, CCW）增速、顺时针桨（M2/M4, CW）减速。

---

### 8.2 移动端 Web 地面站的“人机交互与防死锁设计”
- **自遮挡浮层死锁陷阱**：在小屏手机上使用原生 CSS 浮动卡片或 `<details>` 标签展开高级设置时，浮动面板极易在高度超出视口时遮挡触发展开的 `<summary>` 按钮自身，导致“进得去出不来”。**正解是使用现代浏览器原生 `<dialog>` 元素**，配合全屏遮罩点击退出、ESC 键监听和显式关闭按钮，杜绝页面卡死。
- **相对位移触控（Relative Drag）与零阶跃防暴冲**：手机玻璃没有实体航模控的物理弹簧与阻尼。手指落下的瞬间，绝不能直接按触控点的绝对坐标计算油门，否则在悬停或低油门时手指重新触碰屏幕就会引发推力瞬间从 10% 跳变到 60% 导致暴冲炸机。**必须采用“落指处即原点”的相对位移机制**：按下时只记录锚点、拖拽时才累加位移，手指抬起重新按下时必须稳固锁存当前已有油门。
- **CSS `translate(%)` 相对位移陷阱**：在纯 CSS/JS 渲染摇杆滑块时，`transform: translate(x%, y%)` 中的百分比是**相对于滑块（Knob）自身尺寸**，而非外层底盘轨道直径。若滑块直径为轨道的 26%，位移就必须换算为 $135\%$ 左右，否则滑块只会在底盘中心微弱蠕动，造成手感严重粘滞。
- **界面极简主义才是最高安全性**：室外阳光下飞手心理极度紧张，繁复的舵量切换、双向微调在移动端不但没有实用价值，反而极易导致误触。将复杂配置沉淀到弹窗中，在未连接实体手柄时自动隐藏手柄油门切换，能最大限度降低人因失误。

---

### 8.3 安全状态机的“单向锁存”与“分级自稳”哲学
- **低压反弹陷阱与单向锁存（Sticky）**：1S 锂电池内阻较大，大油门机动时电池端电压被大电流压降拉低；一旦飞控收油门试图降落，放电电流骤降导致电压立即回弹到 3.5V 以上。若安全逻辑只写瞬态 `if (vbat < 3.3V)`，飞机会在空中陷入“低压降油门 → 电压回弹恢复大油门 → 再次低压”的往复振荡抽搐（发羊癫疯）。**正解是低压迫降（`LOWBAT_LAND`）必须设计为单向锁存状态**，一经触发，除非飞手主动拨动摇杆上锁归零，否则绝不自动退回正常飞行态；同时送入安全状态机的模拟量必须经过数字低通滤波（`vbat_filtered`），消除 20kHz 电机 PWM 开关毛刺。
- **瞬时阵风倾角与真倒扣的分级救机（E-02）**：单纯写 `tilt > 60° 立即断电` 是机械教条主义——户外一阵强侧风吹过，飞机倾角瞬时达到 62° 但机身姿态完全受控，此时直接切断电机只会让原本能自稳救回的飞机直接自由落体坠毁。**正解是分级保护**：
  - `>110°`（真倒扣）：单拍立即 `FAILSAFE` 断电停机，防止倒地后桨叶刮地烧毁 MOS 管或伤人；
  - `>60°`（大角度失稳）：摇杆指令强制归零，油门上限设为45%，归零姿态目标请求回平；实际差动还受混控饱和限制，恢复能力待测；设置 45° 滞回退出角与 0.8 秒（320 拍）失控保护计时，超时无法自救才执行切电。
- **失联与切后台的绝对安全底线（E-04）**：手机切后台、来电弹窗、微信消息下拉、手柄蓝牙意外断连，若系统仅回中弹簧轴而不强制归零油门，如果飞机此前正处于 60% 油门推力，飞机将直接定速飞丢。**必须实施组合保护**：强制 `armed = false` + 油门归零 + 连发 3 帧急停帧，任何输入链路异常一律进入最高安全待命态。

---

### 8.4 测试哲学：向“假绿灯”和“凑参数过关”宣战
- **杜绝 Fake Green Tests**：没有任何断言、只在末尾 `printf("PASS\n")` 并无条件 `return 0` 的测试是工程自欺欺人。所有的测试用例必须内置带非零退出的 `CHECK(cond, msg)` 断言，并在编译阶段开启 `-Wall -Wextra -Werror=return-type`。当测试出现超调、发散或偏差时，**严禁通过盲目修改阈值或迁就测试数据来强行刷绿**，必须追查滤波器冷启动、积分累加边界与时序分频的真实根因。
- **桌面单测与交叉编译完全解耦**：核心算法头文件（LPF、Mahony、PID、混控、安全状态机）必须保持高移植性的纯 C 语言编写（无任何单片机专有库依赖）。这样在没有物理单片机硬件或交叉编译工具链尚未下完的情况下，也能在 PC 宿主机上 50 毫秒内完成全逻辑自动化验收，极大解放了敏捷迭代效率。

---

### 8.5 交叉编译环境与工程资产管理
- **本地庞大工具链与版本库严格隔离**：PlatformIO 下载的交叉编译器和官方 SDK（通常几百 MB）属于本地机器运行环境，必须放入 `.gitignore`。代码仓库只应当保留轻量纯净的配置文件（如锁定版本号 `espressif32@6.9.0` 的 `platformio.ini`）与业务源代码。
- **开发节奏不被环境安装卡脖子**：由于算法和协议已经在桌面测试矩阵中取得了真绿灯闭环，开发者完全可以先推进代码归档、文档撰写与物料采购，工具链下载完全可以后台异步进行，保持高效稳健的开发心流。

## 9. 2026-11-23 落地前增量审查

本轮在已有未提交修改上增量修复，未重置工作区。

| 问题 | 修复与验证 |
|---|---|
| 连续 IMU 失败时主循环伪造 `armed=false`，恢复后可能低油门自动重新解锁 | 将无效帧计数移至 `controller.h`；连续 40 拍无效帧（名义 100ms）锁存 FAILSAFE，恢复后必须由飞手主动上锁复位；覆盖单独 gyro、单独 accel、完整帧三类故障 |
| 校准晃动阈值与 AGENTS.md 不符，且无效帧未中断校准累计 | 恢复 `0.15 rad/s`，校准期间任一 IMU 向量无效均重新计数；新增 0.18 峰峰值拒绝及断帧重采断言 |
| N16R8 的 Flash 配置键无效，镜像仍声明 8MB | `board_build.flash_size` 改为构建脚本实际读取的 `board_upload.flash_size=16MB` |
| 心跳超时只停电机，未锁存且两核可能交错写 PWM | 心跳故障与 PWM 共用跨核锁，故障恢复必须收到新鲜的主动上锁命令；定时通知超时也锁存故障；任务创建失败中止启动 |
| ADC 返回 0 时被忽略，历史正常电压可能永久掩盖故障 | 0V 进入原有 LPF；单拍毛刺不误锁存，持续异常触发 LOWBAT_LAND，恢复后仍锁存 |
| 手机局域网 HTTP 不能连接 Web Bluetooth | 修正文档，连接入口明确提示 HTTPS/localhost 要求；新增无安全上下文的错误路径测试 |
| 文档将航向锁定、悬停和仿真保真度描述为已实现 | README 明确实现与实测状态；说明仿真姿态模型简化，磁力计未接入融合，GPIO10 开关尚未读取 |

验证：八套 C 桌面测试与两套 Node 测试通过；PlatformIO 固件交叉编译通过。以上是软件验证，尚未完成上板与无桨故障注入验收。40 拍故障门限依赖实际控制频率，台架阶段需核对实测失效响应时间。

### 实机与发布前待办

| 待办 | 验收依据 |
|---|---|
| 8520 安装与桨间隙 | v8 仍为旧电机螺栓安装方案；先实测电机尺寸再改板。除平面桨间隙外，还需检查桨盘与中心 PCB、元件和线束的高度间隙 |
| 重量、推力与供电 | 称整机起飞重量，测四电机/桨在不同电压下的推力、电流、MOS 温升及 5V/3.3V 压降；当前无数据证明动力余量或续航 |
| 控制时序与停机时限 | I2C 配置超时 5ms 已大于 2.5ms 控制周期；重复起始读在当前 Wire 实现中为一次组合事务；40 个失败拍不能直接等同实测 100ms。无桨测故障停机延迟、最长周期和心跳恢复锁存；禁止据桌面单测宣称已完成时序验收 |
| 低压限油门与倾角救机 | 25%/45% 是控制上限，尚无实测推力对应关系；当前无高度反馈，不能保证受控下降速度。用单轴架核对响应后再确定默认参数 |
| 传感器与引脚 | 实物确认轴向及电机纠偏方向；GPIO3 是绑带脚，核对复位时外部电路电平；核对具体开发板 RGB 引脚和上拉供电，禁止按通用图直接下板 |
| 开源发布 | 远端与本地 HEAD 均为 `902e1e5`，修复尚未提交；本地 origin 仍为旧账号地址。仓库未发现 LICENSE，需维护者确定授权后补齐 |

依据：[ESP32-S3 GPIO 官方说明](https://docs.espressif.com/projects/esp-idf/en/v5.3.2/esp32s3/api-reference/peripherals/gpio.html)、[Web Bluetooth 安全上下文要求](https://developer.chrome.com/docs/capabilities/bluetooth#https_only)。

### 软件目录复核

| 目录 | 本轮结果 |
|---|---|
| `firmware/src/flight` | 复核姿态、PID、混控与安全状态衔接；八套桌面测试通过。带宽与时序的实机表现仍依赖实际采样数据 |
| `firmware/src/comm` | 增加非有限数打包保护，避免 NaN/Inf 转整数；协议测试统一为 CHECK 宏，失败返回非零 |
| `firmware/src/drivers`、`main.cpp` | ESP32-S3 编译通过；磁力计驱动仍未接入主循环，外设读写行为需由硬件贡献者回传验收结果 |
| `controller/src` | 修复失焦后长按计时器残留、键盘重复急停/空格焦点误触、多手柄失联静默接管、取消中的 BLE 连接覆盖模式、异常输入打包；补充多手柄及异步取消回归测试 |
| `controller/test`、开发服务器 | 增加入口/TypeScript 转换及相邻目录访问拦截测试。键盘与长按涉及真实浏览器事件，仍需浏览器交互验收 |
| 前端构建配置 | TypeScript 严格检查与 Vite 生产构建通过；删除重复插件类型声明，使用依赖实际类型；新增 package-lock.json，安装使用 npm ci |
| `docs`、`hardware` | 硬件目录由硬件贡献者维护；旧架构图与历史进度不构成软件验收结论，以当前代码和测试为准 |

本轮验证入口：`npm test`（三套 Node 测试）、`npm run build`、八套 C 测试、`platformio run -d firmware`。原生移动端 BLE、浏览器焦点/触控和真实双核故障注入尚未经过设备测试。

### 第三方报告逐项复核

来源：[`reviews/REVIEW-2026-11-23.md`](reviews/REVIEW-2026-11-23.md)，原报告保留，结论以以下独立复核为准。

| 条目 | 复核与处理 |
|---|---|
| D-01～D-04 | 成立。同步混控矩阵、抗饱和算法描述、80/40Hz LPF、分级倾角、目录/任务/测试数量及 F-01～F-06 状态。加计输出为 FRD 重力观测 `-f`，不改变已验证的映射符号；新增三轴映射断言 |
| D-05 | 5ms 超过控制周期的风险成立；“两个函数分别阻塞5ms所以10ms”不适用于锁定版本。Arduino 2.0.17 的 `Wire.cpp` 中 `endTransmission(false)` 只标记 nonStop，随后 `requestFrom` 调用一次 `i2cWriteReadNonStop`；调度/锁/驱动总耗时仍须实测，不盲改超时或搬移控制采样 |
| D-06 | 持续低压会触发锁存，属于当前保护行为；没有带载测量，不能判定误触发，不据推断更改 alpha 或阈值 |
| D-07 | 保留定时通知超时锁存。BLE 断开期间禁止复位；重连后在健康周期收到新鲜 `armed=false` 命令可复位，不要求必然断电重启 |
| D-08 | 成立且未关闭：当前 BLE 链路无控制器身份认证。生产使用前需确定首次绑定/换控流程及手机兼容性；CRC 和公开固定 token 不能代替身份认证 |
| D-09～D-10 | 推力非线性与起转占空比需测量；“推力普遍等于占空比平方”证据不足。混控只保平均占空比并等比缩小差动，不能声称完全保留力矩；已修正文档，未改标定参数 |
| D-11 | HALF_RATE 是协议支持能力，Trim 是已测的输入合成接口，当前精简 UI 不提供入口；保留协议兼容，不为此增加 UI 控件 |
| D-12 | 不成立为无用字段：last_seq 经 `ble_comm_get_stats` 对外提供诊断；不用于拒收，避免重复 KILL/复位帧因去重被丢弃 |
| D-13 | 共享连接状态读取竞态成立，已按同一跨核锁取快照。保留 ESP_TIMER_TASK；不能未经 ISR API 审核直接改派发方式 |
| D-14 | 已知未完成功能；文档明确磁力计尚未融合，未将其标记完成 |
| D-15 | 新增 GitHub Actions，执行8套C测试、3套Node测试、前端及固件构建；lockfile 已在工作区。工作流未推送，远端执行未验证；LICENSE 由维护者选择，保留当前未提交修改 |

报告另有三点需纠正：权重合计110%，按给定分数归一化为7.56，软件1～8项均值8.09；`[PASS]` 输出数不等于断言数；PowerShell 复现脚本失败时只 `break`，不能保证进程返回非零。软件结论以实际检查结果为准。

地面怠速此前已在 LOCKED/FAILSAFE 提前返回之后执行，未发现可绕过锁定的路径；现补调统一电机闸门，以保持所有非零输出路径一致。

## 10. 2026-11-25 开机与断链回归

- 倒扣开机时，初始估计与重力观测反向，Mahony 叉积为零。静止校准完成时用可信重力初始化横滚和俯仰，清除陀螺滤波器中的旧零偏。校准需要有效重力观测，解锁还要检查本拍 IMU 和倾角。
- BLE 断开时传输层会清空 `armed` 并标记指令过期。此前安全机先处理 `armed=false`，可能跳过或清除急停锁存。现在仅新鲜的上锁帧能复位故障，断链停机后只重发解锁命令不会复转。
- `test_flight_scenarios.c` 直接调用生产协议和飞控。两种操纵方向 × 三种合成电机滞后（0/20/40ms）× 三种合成力矩增益，共 18 组。每组跑双轴阶跃、回中、阵风扰动、两拍 IMU 丢帧、周期抖动、低压回弹、断链与重连，另检查倒扣、倾斜和无效重力开机。
- 18 组全过，扰动后各轴最终偏差绝对值小于 0.3°。电机与机体参数均为测试假设。实际推力、供电压降、振动和调度时延须用台架数据验证。GitHub Actions 会从 `test_*.c` 自动发现该测试。

在项目根目录用 PowerShell 单独复跑场景测试：

```powershell
New-Item -ItemType Directory -Force firmware/test/output | Out-Null
gcc -O2 -std=c11 -Wall -Wextra -Werror=return-type firmware/test/test_flight_scenarios.c -lm -o firmware/test/output/test_flight_scenarios.exe
if ($LASTEXITCODE -eq 0) { & .\firmware\test\output\test_flight_scenarios.exe }
```
