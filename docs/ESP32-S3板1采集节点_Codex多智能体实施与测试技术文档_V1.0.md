# ESP32-S3 板1采集节点：Codex 多智能体实施与测试技术文档

[返回项目 README](../README.md)

> 版本：V1.0  
> 日期：2026-08-28  
> 适用对象：Codex Desktop 主控智能体、固件子智能体、测试智能体、ESP32 工程师  
> 节点定位：采集节点 `sensor_camera`

## 1. 任务目标与强约束

在不重写板1现有摄像头、DHT11、光敏电阻驱动和定时拍照逻辑的前提下，完成以下链路：

1. 温湿度通过 Wi-Fi 上报 `POST /api/sensor`。
2. 现有定时拍照结果上传 `POST /api/vision?trigger=schedule`。
3. 通过光敏值变化模拟冰箱门状态：默认 `>3000` 为开门，`<2000` 为关门；一次完整的“开门→关门”后拍照并上传 `POST /api/vision?trigger=door`。
4. 板1使用统一身份：

```text
device_id = fridge_002
node_id   = collector
role      = sensor_camera
```

5. 开发联调阶段允许使用本地忽略文件中的 Wi-Fi 凭据和固定 FastAPI IP；正式模式优先使用 mDNS/DNS-SD 查询 `_fridge-agent._tcp.local.`，固定 IP 仅作降级。
6. JPEG 必须以原始二进制上传，不使用 Base64。
7. 现有 BLE 传输代码暂不删除，通过编译配置与 Wi-Fi 业务链路隔离；禁止同一张图片同时经 BLE 和 HTTP 上传。
8. 不修改后端现有业务语义：`schedule` 和 `door` 都属于监测快照，只做库存对账，不按首次录入处理。

### 1.1 本次不做

- 不修改板2代码。
- 不实现 ASR、TTS、屏幕或喇叭功能。
- 不重写摄像头底层驱动和现有定时器。
- 不实现 OTA、公网 HTTPS 或新的视觉模型。
- 后端尚未提供批量传感器接口时，不通过 `/api/sensor` 伪造历史补传时间。

---

## 2. 目标架构

```mermaid
flowchart LR
    DHT[DHT11采样任务] --> SR[SensorReporter]
    LDR[光敏ADC采样] --> DD[DoorDetector]
    TIMER[现有定时拍照逻辑] --> VQ[VisionJobQueue]
    DD -->|OPEN→CLOSED| VQ

    VQ --> VW[VisionUploadWorker]
    VW --> CAM[现有摄像头取帧]

    SR --> HTTP[Board1AgentClient]
    VW --> HTTP
    NET[Wi-Fi + mDNS管理器] --> HTTP
    HTTP --> API[本地 FastAPI]

    API -->|POST /api/sensor| DB[(SQLite)]
    API -->|POST /api/vision?trigger=schedule| VLM[视觉监测]
    API -->|POST /api/vision?trigger=door| VLM
```

### 2.1 并发原则

- 摄像头只能由 `VisionUploadWorker` 单点调用，定时任务和门事件不得直接取帧或直接发 HTTP。
- 传感器上报与视觉上传可并行，但 HTTP 客户端必须限制连接数，避免摄像头、PSRAM 和网络同时形成无界缓冲。
- `schedule` 队列最多保留一个待处理任务；新的定时任务可以合并旧任务。
- `door` 任务优先于 `schedule`，但不抢占已经开始的 JPEG 上传。
- 门处于打开状态时不执行定时监测拍照；待门关闭稳定后再执行，避免后端用不稳定画面对账。

---

## 3. 建议模块与改动边界

Codex 必须先遍历仓库，再根据真实目录调整文件名；下表是职责边界，不要求机械复制路径。

| 模块 | 职责 |
|---|---|
| `board1_identity` | `device_id/node_id/role/firmware_version/boot_id` |
| `board1_network` | Wi-Fi STA、断线重连、固定 IP 降级、网络状态事件 |
| `board1_discovery` | mDNS/DNS-SD 查找 FastAPI，并用 `/health` 验证 |
| `board1_agent_client` | `/api/sensor`、`/api/vision` 的 HTTP 请求封装 |
| `board1_sensor_reporter` | DHT11有效值缓存、周期上报、失败保留最新值 |
| `board1_door_detector` | 光敏滤波、滞回、稳定时间和开关门周期识别 |
| `board1_vision_queue` | `schedule/door` 任务去重、优先级和重试 |
| `board1_request_id` | `boot_id + 单调序号` 请求 ID |
| `board1_dev_config` | 本地开发 Wi-Fi、Agent IP 模板；真实文件不入 Git |

板级文件只做最小接线：

```cpp
// 伪接口，实际名称按仓库风格调整
SensorReporter_OnReading(temperature, humidity);
DoorDetector_OnLightSample(light_raw, monotonic_ms);
VisionQueue_Enqueue(VISION_TRIGGER_SCHEDULE);
```

不要在 DHT、ADC 或定时器回调中直接执行 DNS、HTTP、JPEG 上传、NVS 或长时间阻塞操作。

---

## 4. 网络、身份与配置

### 4.1 开发配置

仓库提交：

```text
boards/dht11-s3/dev_secrets.example.h
```

本地使用且加入 `.gitignore`：

```text
boards/dht11-s3/dev_secrets.local.h
```

示例：

```c
#pragma once
#define BOARD1_DEV_WIFI_SSID      "Your_2.4G_WiFi"
#define BOARD1_DEV_WIFI_PASSWORD  "Your_WiFi_Password"
#define BOARD1_DEV_AGENT_HOST     "192.168.1.20"
#define BOARD1_DEV_AGENT_PORT     8000
#define BOARD1_DEV_NODE_TOKEN     "dev-token"
```

不得把真实 Wi-Fi 密码、节点 Token 或任何后端模型 API Key 提交到仓库。

### 4.2 正式发现顺序

```text
获得 IP
→ DNS-SD 查询 _fridge-agent._tcp.local.
→ GET /health 验证候选地址
→ 失败时尝试 fridge-agent.local
→ 失败时使用 NVS 最近成功地址
→ 开发构建最后使用固定 IP
```

后端未完成 mDNS 时，先用固定局域网 IP 联调，不阻塞 `/sensor` 和 `/vision` 开发。

### 4.3 请求公共 Header

```http
Authorization: Bearer <collector_token>
X-Device-ID: fridge_002
X-Node-ID: collector
X-Firmware-Version: <version>
X-Request-ID: collector-<boot_id>-<seq>
X-Captured-At: <ISO-8601，可用时发送>
```

- 现有后端未启用鉴权时允许开发配置关闭 `Authorization`。
- 设备时间未同步时不伪造 `X-Captured-At`；请求 ID 仍必须唯一。
- body 中的 `device_id` 必须与 Header 一致。

---

## 5. 接口实现契约

### 5.1 温湿度 `POST /api/sensor`

请求：

```http
POST /api/sensor
Content-Type: application/json
```

```json
{
  "temperature": 4.0,
  "humidity": 50.0,
  "device_id": "fridge_002"
}
```

实现规则：

1. DHT11采样周期保持现有值，默认按当前工程的 2 秒采样。
2. 网络上报周期独立配置，建议开发环境 5 秒、正常运行 10～30 秒；不得因 HTTP 阻塞 DHT 采样。
3. `NaN`、校验失败或超出传感器物理范围的值不上传，并计入错误计数。
4. 启动后第一条有效读数立即上报，之后按固定周期执行。
5. 同一时刻只允许一个传感器请求在途。
6. 请求失败时只保留“最新未发送有效值”；后端没有批量历史接口前，不把旧读数逐条当作当前读数补发。
7. 成功条件为 HTTP 2xx 且响应 JSON 中 `ok=true`；JSON 解析失败必须记录状态码和响应前若干字节。

建议配置：

```text
SENSOR_SAMPLE_INTERVAL_MS = 2000
SENSOR_UPLOAD_INTERVAL_MS = 10000
SENSOR_HTTP_TIMEOUT_MS     = 5000
```

### 5.2 定时监测 `POST /api/vision?trigger=schedule`

现有定时拍照逻辑继续决定“何时触发”，只修改触发后的执行路径：

```text
现有定时事件
→ VisionJobQueue(schedule)
→ 等待门处于 CLOSED
→ 获取 JPEG
→ HTTP 上传
→ 归还摄像头帧缓冲
```

请求：

```http
POST /api/vision?trigger=schedule
Content-Type: image/jpeg
X-Device-ID: fridge_002
X-Node-ID: collector
X-Request-ID: <固定到本次任务>
Content-Length: <jpeg_size>

<JPEG原始字节>
```

规则：

- 不进行 Base64 编码。
- 只保留一个待处理 `schedule` 任务，防止网络断开时积压大量旧照片。
- 若门打开，则延迟到门关闭稳定后执行；若达到现有定时周期的下一次触发，仍只保留最新一个任务。
- 失败重试必须复用同一个 `X-Request-ID`，防止后端重复处理。
- JPEG 长度为 0、缺少 `FFD8/FFD9` 标记或超过后端上限时不得发送。

### 5.3 门事件监测 `POST /api/vision?trigger=door`

#### 5.3.1 默认光敏映射

```text
light_raw > 3000  → OPEN 候选
light_raw < 2000  → CLOSED 候选
2000..3000        → 滞回区，保持上一个稳定状态
```

默认采用 `LIGHT_OPEN_IS_HIGH=true`。不同分压接法可能使极性相反，必须通过串口读取实测值确认；若相反，只修改配置，不改状态机代码。

#### 5.3.2 去抖与状态机

建议参数：

```text
LIGHT_SAMPLE_INTERVAL_MS = 100
LIGHT_STABLE_SAMPLES      = 5
DOOR_POST_CLOSE_DELAY_MS  = 1500
DOOR_MIN_CYCLE_MS         = 3000
```

```mermaid
stateDiagram-v2
    [*] --> Unknown
    Unknown --> Open: 连续5次满足OPEN候选
    Unknown --> Closed: 连续5次满足CLOSED候选

    Closed --> Open: 连续5次满足OPEN候选
    Open --> ClosingDelay: 连续5次满足CLOSED候选
    ClosingDelay --> Closed: 关闭状态持续1500ms
    ClosingDelay --> Open: 延时期间重新满足OPEN

    Closed --> Closed: 2000..3000保持
    Open --> Open: 2000..3000保持
```

关键行为：

- 启动阶段首次判定只建立基线，不触发拍照。
- 记录开门和关门两个状态，但默认仅在完整 `OPEN → CLOSED` 且关闭稳定 1500 ms 后，排队一次 `door` 照片。
- 这样上传的是用户完成取放后的稳定快照，避免刚开门时就对账。
- 每个开关门周期最多产生一个 `door` 任务；光照抖动不得重复触发。
- 若产品现场确认必须开门即拍，仅通过 `DOOR_CAPTURE_EDGE=OPEN` 配置切换，不复制一套状态机。
- `door` 任务优先级高于待处理 `schedule`；若两者紧邻，只执行 `door`，并把该次 `schedule` 视为已被更及时的快照覆盖。

上传协议与定时拍照相同，仅查询参数改为：

```http
POST /api/vision?trigger=door
```

---

## 6. 视觉任务队列与重试

任务结构建议：

```cpp
struct VisionJob {
    VisionTrigger trigger;       // schedule / door
    char request_id[64];
    int64_t created_monotonic_ms;
    uint8_t retry_count;
};
```

队列策略：

| 条件 | 行为 |
|---|---|
| 新 `schedule`，队列已有 `schedule` | 合并，不新增 |
| 新 `door`，队列已有 `schedule` | 删除待处理 `schedule`，加入 `door` |
| 新 `door`，队列已有 `door` | 同一门周期内忽略 |
| 相机或上传正在工作 | 等待，不并发取帧 |
| Wi-Fi 离线 | 保留最多一个最新视觉任务 |
| HTTP 5xx/超时 | 1s、2s、4s退避，最多3次，复用 request ID |
| HTTP 4xx | 除408/429外不自动重试，打印响应 |
| 成功 | 释放帧、清理任务、更新统计 |

无论请求成功或失败，摄像头帧缓冲都必须在统一清理路径归还，禁止早退泄漏。

---

## 7. Codex 多智能体执行方案

### 7.1 总体规则

主控智能体负责仓库分析、任务拆分、最终集成和验收。子智能体必须使用隔离分支或 worktree；若运行环境不支持，则严格按文件所有权串行合入。任何子智能体不得宣称硬件测试通过，除非提供串口日志、FastAPI 请求日志或数据库查询证据。

执行阶段：

```mermaid
flowchart LR
    A[主控: 仓库审计] --> B1[网络/HTTP智能体]
    A --> B2[传感器智能体]
    A --> B3[门状态智能体]
    A --> B4[视觉队列智能体]
    B1 --> I[主控集成]
    B2 --> I
    B3 --> I
    B4 --> I
    I --> T[测试智能体]
    T --> R[审查智能体]
    R -->|发现问题| I
    R -->|通过| O[交付报告]
```

### 7.2 智能体分工与文件所有权

#### Agent 0：`repo-auditor`（只读）

任务：

- 确认 ESP-IDF 版本、构建目标和现有 BLE/Wi-Fi 配置。
- 定位 DHT11、光敏、摄像头、定时拍照、Agent Link Core 的真实入口。
- 输出 GPIO、任务、队列、互斥锁、内存和调用关系图。
- 找出已有 HTTP、mDNS、JSON、NVS 组件，禁止重复造轮子。
- 只写审计报告，不修改源码。

交付：`docs/codex/board1/00_repo_audit.md`。

#### Agent 1：`network-http-agent`

独占：新建的网络、发现和 HTTP 客户端文件；不修改板级主文件。

任务：

- 实现 Wi-Fi 连接状态接口、mDNS 查询和固定 IP 降级。
- 实现 `AgentHealthCheck`、`AgentPostSensor`、`AgentPostVision`。
- 实现公共 Header、请求 ID、超时、状态码和错误日志。
- 提供可注入的 transport 接口，便于 mock 测试。

#### Agent 2：`sensor-agent`

独占：`sensor_reporter*` 及其测试。

任务：

- 把 DHT11采样与 HTTP 上报解耦。
- 过滤无效值，保持最新有效样本，周期上报。
- 编写 JSON 构造与调度测试。
- 不直接修改 Wi-Fi、相机或门状态代码。

#### Agent 3：`door-detector-agent`

独占：`door_detector*` 及其纯逻辑测试。

任务：

- 实现 2000/3000 滞回、连续样本稳定和完整开关门周期。
- 支持高电平开门/低电平开门配置。
- 输出单一 `DOOR_CYCLE_COMPLETED` 事件。
- 用表驱动测试覆盖抖动、滞回区、启动基线和重复开关门。

#### Agent 4：`vision-queue-agent`

独占：`vision_queue*`、`vision_upload_worker*` 及其测试。

任务：

- 复用现有摄像头取帧函数。
- 实现 schedule/door 去重、优先级、延迟和重试。
- 确保所有路径归还 frame buffer。
- 不修改视觉后端业务规则。

#### Agent 5：`integration-test-agent`

在主控完成集成后运行；优先只改测试、脚本和文档。

任务：

- 编译固件，运行现有测试和新增测试。
- 对本地 FastAPI 执行 `/health`、`/api/sensor`、`schedule`、`door` 冒烟测试。
- 若后端仓库在同一工作区，为 `test_api.sh` 增加 `trigger=schedule` 用例；否则创建独立联调脚本。
- 收集串口日志模板和后端验证命令。

#### Agent 6：`review-agent`（只读审查）

任务：

- 检查任务竞争、帧缓冲泄漏、未界定队列、重复请求、凭据泄露和错误重试。
- 对照本文档逐条给出 PASS/FAIL/NOT-TESTED。
- 不直接“顺手重构”；问题交还主控修复后复审。

### 7.3 主控集成专属文件

以下内容只能由主控智能体修改，避免多智能体冲突：

- 板级入口文件，如 `boards/dht11-s3/dht11_s3.cc`。
- 顶层 `CMakeLists.txt`、组件依赖和 `Kconfig`。
- 公共事件枚举、全局初始化顺序。
- 最终 README、变更日志和配置模板。

---

## 8. 可直接交给 Codex Desktop 的主控提示词

```text
你是本仓库的主控固件工程师。目标是实现 ESP32-S3 板1采集节点的 Wi-Fi 上报：
1) 温湿度 POST /api/sensor；
2) 现有定时拍照 POST /api/vision?trigger=schedule；
3) 光敏 raw >3000 默认判定开门、raw <2000 判定关门，使用滞回和稳定样本，在完整 OPEN→CLOSED 后只上传一次 /api/vision?trigger=door。

必须先完整审计仓库，确认 ESP-IDF 版本、真实入口、已有组件和构建方法，不得根据文档中的建议路径臆造文件。随后启动多个子智能体，并严格执行文件所有权：repo-auditor 只读；network-http-agent 负责新网络/HTTP文件；sensor-agent 负责传感器上报；door-detector-agent 负责纯状态机；vision-queue-agent 负责视觉队列；integration-test-agent 负责测试；review-agent 只读复审。板级入口、CMake/Kconfig 和最终集成只由你修改。

硬约束：
- device_id=fridge_002，node_id=collector，role=sensor_camera；
- JPEG 原始二进制上传，禁止 Base64；
- schedule/door 是监测，不是首次录入；
- 相机只能由一个上传 worker 调用；
- 门打开时不执行 schedule；door 优先并可覆盖待处理 schedule；
- 请求重试复用 X-Request-ID；
- 真实 Wi-Fi 密码和 Token 不得入 Git；
- 后端 mDNS 未完成时允许固定 IP 联调；
- 不删除当前 BLE 功能，只通过构建配置隔离；
- 不得把未实际运行的硬件测试标记为通过。

完成后必须输出：
A. 仓库审计；B. 修改文件清单；C. 模块接口；D. 构建和测试命令；E. 测试结果证据；F. 未验证项；G. 回滚方法。
失败时继续定位和修复，不能只给建议而不修改代码。
```

---

## 9. 测试方案

### 9.1 纯逻辑测试

门状态机至少覆盖：

| 用例 | 输入 | 预期 |
|---|---|---|
| 启动即高值 | 5次 `>3000` | 建立 OPEN 基线，不拍照 |
| 启动即低值 | 5次 `<2000` | 建立 CLOSED 基线，不拍照 |
| 抖动 | 1900/3100交替 | 不产生稳定切换 |
| 滞回区 | 2500连续 | 保持上一状态 |
| 正常周期 | CLOSED→OPEN→CLOSED | 只产生1个完成事件 |
| 关门延时又开门 | 进入 closing delay 后 `>3000` | 取消拍照，回 OPEN |
| 多次低值 | 关门后继续 `<2000` | 不重复事件 |
| 极性反转 | `LIGHT_OPEN_IS_HIGH=false` | 状态含义正确反转 |

传感器测试至少覆盖：有效值、NaN、超范围、重复上报、HTTP 失败后保留最新值、恢复后只发送最新值。

视觉队列测试至少覆盖：schedule 合并、door 覆盖 schedule、同一门周期去重、重试复用 request ID、任何失败路径归还帧缓冲。

### 9.2 后端冒烟测试

先在电脑确认：

```bash
curl http://<电脑局域网IP>:8000/health
```

温湿度：

```bash
curl -X POST http://<IP>:8000/api/sensor \
  -H 'Content-Type: application/json' \
  -d '{"temperature":4.0,"humidity":50.0,"device_id":"fridge_002"}'
```

定时监测：

```bash
curl -X POST 'http://<IP>:8000/api/vision?trigger=schedule' \
  -H 'Content-Type: image/jpeg' \
  -H 'X-Device-ID: fridge_002' \
  -H 'X-Node-ID: collector' \
  --data-binary @photo.jpg
```

门监测：

```bash
curl -X POST 'http://<IP>:8000/api/vision?trigger=door' \
  -H 'Content-Type: image/jpeg' \
  -H 'X-Device-ID: fridge_002' \
  -H 'X-Node-ID: collector' \
  --data-binary @photo.jpg
```

### 9.3 硬件联调矩阵

| 编号 | 操作 | 验收证据 |
|---|---|---|
| H1 | USB上电，连接2.4 GHz Wi-Fi | 串口显示 got_ip 和 Agent health OK |
| H2 | DHT11稳定运行至少2分钟 | 后端 `/api/sensors` 持续新增，固件无阻塞/复位 |
| H3 | 等待一次现有定时拍照 | 后端收到 `trigger=schedule`，请求 ID 唯一 |
| H4 | 光敏从 `<2000` 稳定切到 `>3000` | 只记录 OPEN，不立即上传 |
| H5 | 再从 `>3000` 稳定切回 `<2000` | 1.5秒后仅上传1次 `trigger=door` |
| H6 | 在2000～3000附近晃动 | 不上传 door |
| H7 | 门打开期间到达 schedule 时间 | 不拍；关门后由 door 快照覆盖或延迟执行 |
| H8 | 上传中断开 Wi-Fi再恢复 | 无崩溃；最多保留一个视觉任务；请求 ID 不变 |
| H9 | 连续执行30次开关门模拟 | 无 frame buffer 泄漏、任务堆积或随机复位 |
| H10 | 关闭后端再启动 | 设备自动恢复 health 和后续上报 |

### 9.4 构建与静态检查

Codex 根据实际仓库选择命令，至少执行：

```bash
idf.py reconfigure
idf.py build
```

若仓库已有格式化、clang-tidy、Unity、pytest 或自定义脚本，必须全部运行。不得删除失败测试来获得绿色结果。

---

## 10. 可观测性要求

统一日志标签：

```text
B1_NET   Wi-Fi、mDNS、health
B1_SENSOR 采样和上报
B1_DOOR  raw值、候选状态、稳定状态、周期ID
B1_VISION 队列、取帧、JPEG大小、HTTP状态、重试
B1_ID    boot_id、request_id（不打印Token）
```

关键日志示例：

```text
B1_DOOR raw=3260 candidate=OPEN stable=OPEN cycle=17
B1_DOOR raw=1850 stable=CLOSED cycle=17 capture_after_ms=1500
B1_VISION enqueue trigger=door req=collector-a81f-0042
B1_VISION upload trigger=door bytes=86421 http=200 elapsed_ms=1380
B1_SENSOR temp=4.1 hum=52.0 http=200
```

不得记录 Wi-Fi 密码、Bearer Token、后端模型 Key 或完整响应中的敏感字段。

---

## 11. 完成定义（Definition of Done）

只有同时满足以下条件才能标记完成：

- [ ] 固件可完整编译，现有功能未被删除。
- [ ] 温湿度可持续调用 `/api/sensor`，失败不会阻塞采样任务。
- [ ] 现有定时拍照通过 `trigger=schedule` 上传。
- [ ] 光敏滞回和稳定判定通过纯逻辑测试。
- [ ] 一个完整开关门周期只产生一次 `trigger=door` 上传。
- [ ] 门事件和定时事件不会并发访问摄像头。
- [ ] JPEG 使用原始字节，所有路径均归还 frame buffer。
- [ ] 请求 ID 在重试中保持不变。
- [ ] 固定 IP 联调可用；mDNS 可用时优先发现。
- [ ] Wi-Fi凭据和 Token 未进入 Git diff。
- [ ] 后端原有测试保持通过，并补充 `schedule` 接口冒烟验证。
- [ ] 最终报告明确区分“自动测试通过”“真实硬件通过”“未执行”。

---

## 12. 回滚与降级

建议保留编译开关：

```text
CONFIG_BOARD1_HTTP_ENABLED
CONFIG_BOARD1_MDNS_ENABLED
CONFIG_BOARD1_DOOR_MONITOR_ENABLED
CONFIG_BOARD1_SCHEDULE_UPLOAD_ENABLED
CONFIG_AGENT_TRANSPORT_BLE
```

出现问题时可单独关闭 Wi-Fi 上报或门监测，不删除现有 BLE 和本地采样功能。回滚必须只涉及功能开关或独立组件提交，避免恢复整个板级文件而丢失既有摄像头、DHT11 和显示逻辑。
