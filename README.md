# fridge-inside-board

ESP32-S3 冰箱内部采集板的独立 ESP-IDF 工程。固件保留 BLE Agent Link，并通过独立的 Wi-Fi STA/HTTP 通道向本地 FastAPI 后端发送温湿度、光敏状态和 JPEG 图片。

## 1. 代码与运行说明

建议按本节顺序操作：确认硬件和接线 → 配置 Wi-Fi/后端 → 启动后端 → 编译 → 烧录 → 查看设备与后端日志。

### 1.1 代码结构

| 路径 | 作用 |
| --- | --- |
| `CMakeLists.txt` | ESP-IDF 工程入口，工程名为 `fridge_inside_board` |
| `sdkconfig` | ESP32-S3、Flash、PSRAM、BLE/Wi-Fi 共存和摄像头配置 |
| `partitions.csv` | 16 MB Flash 的双 OTA 与 FAT 数据分区布局 |
| `main/app_main.cpp` | 启动 Wi-Fi、创建板级实例并启动 Agent Link |
| `main/board1_network.cpp` | Wi-Fi STA、自动重连和 30 秒后端健康检查 |
| `main/board1_agent_client.cpp` | 传感器、光敏、图片和音频 HTTP 客户端 |
| `main/dev_secrets.example.h` | 不含真实凭据的配置模板 |
| `main/dev_secrets.local.h` | 本机 Wi-Fi/后端配置；已被 `.gitignore` 忽略 |
| `boards/fridge-inside-board/config.h` | 本板 GPIO、地址、周期、门阈值和音频参数 |
| `boards/fridge-inside-board/fridge_inside_board.cc` | 采集、门状态、相机、异步上传、音频和显示主逻辑 |
| `boards/fridge-inside-board/sht30.*`、`spl07.*` | 温湿度与气压驱动 |
| `boards/fridge-inside-board/status_lcd.*` | ST7789 帧缓冲与分条 DMA 刷新 |
| `components/agent_link/` | 本地 BLE Agent Link 组件 |
| `components/vl53l0x/` | 本地 VL53L0X 驱动组件 |
| `docs/ESP32-S3板1采集节点_Codex多智能体实施与测试技术文档_V1.0.md` | 板 1 实施与测试技术文档 |
| `docs/ESP32-S3拍照上传阻塞修复复盘与outside-board迁移指南_20260829.md` | 拍照上传阻塞修复复盘与迁移指南 |
| `scripts/monitor-to-log.ps1` | 读取串口并保存脱敏 UTF-8 日志 |

### 1.2 硬件、接线与电气限制

所需硬件包括：ESP32-S3（16 MB Flash、8 MB Octal PSRAM）、GC2145、ST7789（240×240）、SHT30、SPL07-003、VL53L0X、光敏 AO 模块、烟雾/气体 AO 模块、PIR、I2S 数字麦克风、I2S 功放和扬声器、GPIO3 外接按键。

接线前注意：

- 所有外设与 ESP32-S3 必须共地。
- GPIO 和 ADC 输入最高 3.3 V；5 V 模块的模拟输出必须先分压或限幅。
- 烟雾模块只接 `AO`，`DO` 不接；其加热器供电按具体模块规格处理。
- GC2145 和 ST7789 若为板载器件，应保持原板走线，不要重复飞线。

#### 共享 I2C1

| 设备/信号 | ESP32-S3 | 7 位地址 | 备注 |
| --- | --- | --- | --- |
| 所有设备 `SDA` | GPIO4 | — | GC2145 上常标为 `SIOD` |
| 所有设备 `SCL` | GPIO5 | — | GC2145 上常标为 `SIOC` |
| SHT30 | GPIO4/GPIO5 | `0x44` | 温湿度 |
| SPL07 | GPIO4/GPIO5 | `0x77` 或 `0x76` | 按此顺序探测 |
| VL53L0X | GPIO4/GPIO5 | `0x29` | long-range profile |
| GC2145 SCCB | GPIO4/GPIO5 | `0x3C` | 与其他地址不冲突 |

SHT30、SPL07 和 VL53L0X 按模块标识连接 `3.3V` 与 `GND`。SPL07、VL53L0X 只有启动探测成功后才启用对应上报。

#### 模拟量、PIR 与按键

| 模块引脚 | ESP32-S3 | 电平/方向 | 备注 |
| --- | --- | --- | --- |
| 光敏 `AO` | GPIO14 | ADC，0～3.3 V | 每秒采样；黑暗值低、明亮值高 |
| 光敏 `VCC/GND` | 3.3V/GND | 电源 | 12 位原始值 0～4095 |
| 烟雾模块 `AO` | GPIO1 | ADC，0～3.3 V | `DO` 不连接 |
| PIR `OUT` | GPIO46 | 数字输入，高有效 | 每 100 ms 采样 |
| PIR `VCC/GND` | 3.3V/GND | 电源 | 模块需支持 3.3 V 供电 |
| 外接拍照键 | GPIO3 与 GND | 内部上拉，低有效 | 手动触发 Agent Link 拍照 |
| 板载 BOOT/ASR | GPIO0 与 GND | 内部上拉，低有效 | 长按 1 秒开始/停止转写 |

正常启动或复位时不要一直按住 BOOT/GPIO0，否则芯片可能进入下载模式。

#### 麦克风、功放与扬声器

音频格式为 PCM16、16 kHz、单声道、Philips I2S、左声道槽。

| 设备引脚 | ESP32-S3 | 控制器/方向 |
| --- | --- | --- |
| 麦克风 `BCLK/SCK` | GPIO41 | I2S0，ESP32 输出时钟 |
| 麦克风 `WS/LRCLK` | GPIO42 | I2S0，ESP32 输出帧时钟 |
| 麦克风 `DOUT/SD` | GPIO2 | I2S0，数据输入 ESP32 |
| 功放 `BCLK` | GPIO39 | I2S1，ESP32 输出时钟 |
| 功放 `WS/LRC` | GPIO40 | I2S1，ESP32 输出帧时钟 |
| 功放 `DIN` | GPIO38 | I2S1，ESP32 输出音频 |
| 麦克风/功放 `GND` | GND | 必须共地 |
| 麦克风/功放电源 | 按模块规格 | GPIO 信号必须为 3.3 V 逻辑 |
| 扬声器 | 功放 `SPK+`/`SPK-` | 不连接 ESP32 GPIO |

若麦克风模块有 `L/R` 选择脚，应按模块手册设置为左声道。

#### ST7789

| ST7789 引脚 | ESP32-S3 | 备注 |
| --- | --- | --- |
| `SCK` | GPIO21 | SPI2，40 MHz |
| `MOSI/SDA` | GPIO47 | 不使用 MISO |
| `CS` | GPIO44 | 片选 |
| `DC` | GPIO43 | 数据/命令 |
| `RST` | 不由 GPIO 控制 | 使用板级复位 |
| `VCC/GND/BL` | 按板卡原理图 | 固件没有独立背光 GPIO |

GPIO43/GPIO44 已用于 LCD，日志应优先使用 ESP32-S3 原生 USB Serial/JTAG，不要再把这两个引脚接作外部 UART0。

#### GC2145 DVP

| GC2145 信号 | ESP32-S3 | GC2145 信号 | ESP32-S3 |
| --- | --- | --- | --- |
| `XCLK` | GPIO15 | `PCLK` | GPIO13 |
| `SIOD/SDA` | GPIO4 | `SIOC/SCL` | GPIO5 |
| `D7` | GPIO16 | `D6` | GPIO17 |
| `D5` | GPIO18 | `D4` | GPIO12 |
| `D3` | GPIO10 | `D2` | GPIO8 |
| `D1` | GPIO9 | `D0` | GPIO11 |
| `VSYNC` | GPIO6 | `HREF` | GPIO7 |
| `PWDN` | 未连接 | `RESET` | 未连接 |

摄像头使用 20 MHz XCLK、单个 PSRAM RGB565 帧缓冲、`240 x 240` 帧和 `CAMERA_GRAB_WHEN_EMPTY`；拍照时以质量参数 80 转为 JPEG。不要照搬其他板子的 GPIO 或 PSRAM DMA 配置。

### 1.3 SDK、关键配置与依赖

开发环境：Windows PowerShell、ESP-IDF `5.5.4`、ESP32-S3 USB Serial/JTAG 驱动和数据线。

| 配置 | 当前值 |
| --- | --- |
| Target | ESP32-S3 |
| Flash | 16 MB，DIO，80 MHz |
| PSRAM | 8 MB Octal，40 MHz |
| Display | ST7789，240×240，SPI2 40 MHz |
| 分区 | 两个 3 MB OTA 分区和 FAT 数据分区 |
| Bluetooth | NimBLE BLE 已开启 |
| Wi-Fi/BLE 共存 | `CONFIG_ESP_COEX_SW_COEXIST_ENABLE=y` |
| Camera PSRAM DMA | 当前关闭 |
| Camera sensor | GC2145 支持已开启 |

| 组件 | 来源 | 当前版本 |
| --- | --- | --- |
| ESP-IDF | Espressif | `5.5.4` |
| `espressif/esp32-camera` | Component Manager | `2.1.7` |
| `espressif/esp_jpeg` | 相机传递依赖 | `1.3.1` |
| `agent_link` | 本地组件 | `0.1.0` |
| `vl53l0x` | 本地组件 | `1.0.0` |

`main/idf_component.yml` 声明相机依赖，`dependencies.lock` 固定实际版本，通常无需手工安装单个库。

### 1.4 配置 Wi-Fi 与后端

只在本地配置不存在时复制模板：

```powershell
Set-Location 'E:\VentureD\fridge-inside-board'
if (-not (Test-Path -LiteralPath '.\main\dev_secrets.local.h')) {
    Copy-Item '.\main\dev_secrets.example.h' '.\main\dev_secrets.local.h'
}
```

编辑 `main/dev_secrets.local.h`：

```cpp
#pragma once
#define BOARD1_DEV_WIFI_SSID "YOUR_2G4_WIFI_SSID"
#define BOARD1_DEV_WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define BOARD1_DEV_AGENT_HOST "192.168.1.20"
#define BOARD1_DEV_AGENT_PORT 8000
#define BOARD1_DEV_NODE_TOKEN ""
```

- 使用板子可连接的 2.4 GHz Wi-Fi。
- `BOARD1_DEV_AGENT_HOST` 填电脑局域网 IPv4，不带协议、端口或路径。
- ESP32 不能通过电脑的 `127.0.0.1` 访问后端；后端必须监听 `0.0.0.0:8000`。
- 后端未启用鉴权时 Token 保持为空；真实凭据不得写入 README 或提交记录。

启动 `fridge-agent` 后，在电脑上依次检查回环地址和局域网地址：

```powershell
curl.exe -fsS 'http://127.0.0.1:8000/health'
curl.exe -fsS -o NUL -w "docs_http=%{http_code}`n" 'http://127.0.0.1:8000/docs'
curl.exe -fsS 'http://192.168.1.20:8000/health'
Get-NetTCPConnection -State Listen -LocalPort 8000
```

最后一条 `curl` 的 IP 应替换为电脑实际局域网地址。若回环成功但局域网失败，检查监听地址、Windows 防火墙、AP 客户端隔离和两端子网。

### 1.5 编译

先激活 ESP-IDF 5.5.4；安装路径按本机实际位置修改：

```powershell
$FridgeIdfRoot = 'C:\Espressif\frameworks\esp-idf-v5.5.4'
. "$FridgeIdfRoot\export.ps1"
idf.py --version
```

如果 `export.ps1` 指向不存在的 Python 环境，可通过现有 Python 3.13 环境生成临时激活脚本：

```powershell
$FridgeIdfRoot = 'C:\Espressif\frameworks\esp-idf-v5.5.4'
$FridgeIdfPython = Join-Path $env:USERPROFILE '.espressif\python_env\idf5.5_py3.13_env\Scripts\python.exe'
$FridgeActivateScript = (& $FridgeIdfPython "$FridgeIdfRoot\tools\activate.py" --export | Select-Object -Last 1).Trim()
. $FridgeActivateScript
idf.py --version
```

工程已固定 ESP32-S3，正常情况下无需再次执行 `idf.py set-target`：

```powershell
Set-Location 'E:\VentureD\fridge-inside-board'
idf.py reconfigure
idf.py build
idf.py size
```

主要产物：

```text
build\bootloader\bootloader.bin
build\partition_table\partition-table.bin
build\fridge_inside_board.bin
```

`idf.py build` 只编译、不烧录。仅要求编译验证时应在这里停止，并注明真实硬件、网络、上传和音频尚未验证。

### 1.6 烧录、运行与日志

连接数据线后查找串口：

```powershell
Get-CimInstance Win32_SerialPort | Format-Table DeviceID, Name
```

把 `COMx` 替换为实际端口：

```powershell
Set-Location 'E:\VentureD\fridge-inside-board'
idf.py -p COMx flash
idf.py -p COMx monitor
```

ESP-IDF monitor 通常用 `Ctrl+]` 退出。也可一次执行 `idf.py -p COMx flash monitor`。若无法自动进入下载模式，可按住 BOOT、短按 RESET、松开 BOOT 后重试；烧录结束后正常复位。

需要保存脱敏日志时，不要同时运行 `idf.py monitor`：

```powershell
.\scripts\monitor-to-log.ps1 -Port COMx
.\scripts\monitor-to-log.ps1 -Port COMx -DurationSeconds 30
```

脚本以 115200 波特率读取串口，日志保存为 `logs\fridge-inside-board-yyyyMMdd-HHmmss.log`。系统只枚举一个串口时可省略 `-Port`，按 `Ctrl+C` 停止。

在另一个窗口查看后端日志：

```powershell
Get-Content '..\fridge-agent\logs\fridge-agent.log' -Tail 100 -Wait
```

## 2. 运行逻辑

### 2.1 当前行为

- 上电后 ST7789 先显示两秒“食鲜生冰箱贴”，再进入相机预览或传感器状态页。
- SHT30 每秒采样，每 10 秒向 `/api/sensor` 上报最新有效温湿度。
- 光敏每秒采样，通常每 2 秒向 `/api/light` 上报；状态变化立即发送，失败后退避 5 秒。
- `raw <= 2000` 表示黑暗/关门，`raw >= 3000` 表示明亮/开门，中间区间保持原状态。
- `OPEN -> CLOSED` 时先播放 1 kHz、120 ms 提示音，再异步上传门事件图片；成功后播放中文“拍摄完成”。
- 每 60 秒创建一次定时任务，仅在关门状态上传；开门时保持待处理，关门拍摄优先。
- GPIO3 和 Agent Link `camera0` 触发的手动图片通过 BLE 发送，不走 `door`/`schedule` 后端接口。
- Wi-Fi 断线自动重连；获得 IP 后立即检查 `/health`，之后每 30 秒检查一次。

### 2.2 系统结构

```mermaid
flowchart LR
    subgraph Input[传感器与输入]
        ENV[SHT30 SPL07 VL53L0X]
        ADC[光敏与烟雾 AO]
        PIR[PIR 与按键]
        MIC[I2S 麦克风]
    end

    subgraph Board[ESP32-S3]
        LOGIC[采集与门状态]
        CAMERA[GC2145 与上传队列]
        HTTP[Wi-Fi HTTP]
        BLE[BLE Agent Link]
        LCD[ST7789]
        AUDIO[I2S 功放]
    end

    API[FastAPI]
    CLIENT[Agent Link 客户端]

    ENV --> LOGIC
    ADC --> LOGIC
    PIR --> LOGIC
    LOGIC --> CAMERA
    LOGIC --> HTTP
    LOGIC --> LCD
    CAMERA --> HTTP
    CAMERA --> LCD
    HTTP <--> API
    API --> AUDIO
    MIC --> BLE
    BLE <--> CLIENT
```

### 2.3 启动流程

```mermaid
flowchart TD
    POWER[上电或复位] --> NET[初始化 NVS TCP-IP 与 Wi-Fi]
    NET --> BOARD[初始化 ADC PIR LCD 双 I2S]
    BOARD --> I2C[初始化共享 I2C1]
    I2C --> PROBE[探测传感器并初始化 GC2145]
    PROBE --> TASKS[启动采集 显示 相机和上报任务]
    TASKS --> BLE[启动 BLE Agent Link]
    NET --> IP{获得 IPv4}
    IP -- 否 --> RETRY[自动重连]
    RETRY --> IP
    IP -- 是 --> HEALTH{后端 health 为 200}
    HEALTH -- 是 --> REPORT[允许 HTTP 上报]
    HEALTH -- 否 --> WAIT[继续本地采集并等待复查]
    WAIT --> HEALTH
```

`BOARD1_DEV_WIFI_SSID` 为空时，`app_main` 会在创建板级任务前停止，因此真机运行必须提供有效的 `dev_secrets.local.h`。

### 2.4 门状态

```mermaid
stateDiagram-v2
    [*] --> WAIT
    WAIT --> CLOSED: raw <= 2000
    WAIT --> OPEN: raw >= 3000
    WAIT --> WAIT: 2000 < raw < 3000
    CLOSED --> OPEN: raw >= 3000
    CLOSED --> CLOSED: raw < 3000
    OPEN --> CLOSED: raw <= 2000 / 触发关门拍照
    OPEN --> OPEN: raw > 2000
```

阈值在 `boards/fridge-inside-board/config.h` 中。标定时分别收集多组稳定关门值和开门值，再在两组分布之间设置迟滞区，且必须保持 `LIGHT_DOOR_CLOSED_MAX_RAW < LIGHT_DOOR_OPEN_MIN_RAW`。

### 2.5 门事件拍照上传

```mermaid
sequenceDiagram
    participant L as 光敏任务
    participant C as 相机任务
    participant S as I2S 功放
    participant Q as 上传队列
    participant B as FastAPI

    L->>L: 检测 OPEN 到 CLOSED
    L->>C: 请求 door 拍照
    C->>S: 播放滴声
    C->>C: RGB565 转 JPEG
    C->>Q: 非阻塞入队
    Q->>B: POST /api/vision?trigger=door
    B-->>Q: 2xx 与 JSON ok=true
    Q->>B: GET /api/audio/capture-complete
    B-->>S: 拍摄完成 PCM 流
```

视觉队列深度为 2，上传在独立任务中进行。图片最大 2 MiB、超时 45 秒，当前每张 JPEG 只发送一次，避免后端已处理但响应超时时重复变更库存。只有 `door` 上传成功后才播放“拍摄完成”；定时和手动拍摄不播放该语音。

## 3. 后端接口

| 方法和路径 | 请求内容/周期 | 成功条件 |
| --- | --- | --- |
| `GET /health` | 获得 IP 后立即检查，之后每 30 秒 | HTTP 200 |
| `POST /api/sensor` | 温度、湿度、`device_id`；通常每 10 秒 | 2xx 且 JSON `ok=true` |
| `POST /api/light` | 原始值、当前/上次门状态、阈值和 `device_id`；通常每 2 秒 | 2xx 且 JSON `ok=true` |
| `POST /api/vision?trigger=door` | 关门事件的 `image/jpeg` | 2xx 且 JSON `ok=true` |
| `POST /api/vision?trigger=schedule` | 60 秒定时任务的 `image/jpeg` | 2xx 且 JSON `ok=true` |
| `GET /api/audio/capture-complete` | 获取完成提示语音 | HTTP 200、非空 PCM16/16 kHz/单声道 |

请求携带 `X-Device-ID`、`X-Node-ID` 和 `X-Firmware-Version`；业务 POST 还携带 `X-Request-ID`。Token 非空时增加 Bearer 认证。HTTP 客户端串行请求并要求服务器关闭连接，图片上传期间暂停传感器和健康检查占用 HTTP 槽。

## 4. 验收

### 编译与后端

1. `idf.py --version` 为 5.5.4，`idf.py build` 成功，应用未超过 3 MB OTA 分区。
2. 回环和局域网 `/health` 都返回 HTTP 200，`/docs` 中存在本固件所需接口。
3. 业务接口返回 2xx 和 `{"ok":true}`，音频接口返回非空且格式正确的 PCM。

### 真机

1. 串口出现 Wi-Fi IPv4、`backend health OK`、I2C、麦克风、功放和 ST7789 初始化成功日志。
2. 后端持续收到 `B1_LIGHT` 和 `B1_SENSOR` 对应请求；未接的 SPL07/VL53L0X 应明确记录为禁用，不能算作已通过。
3. 关门时光敏值低且状态为 `CLOSED`；开门时值高且状态为 `OPEN`。
4. 至少完成三个自然开关门周期，每次只出现一次滴声、一次 `trigger=door` 图片和一次“拍摄完成”。
5. 保持关门超过 60 秒，确认一次 `trigger=schedule` 上传；定时任务不播放门事件语音。

典型成功日志：

```text
B1_LIGHT ... http=200 json_ok=1
B1_SENSOR ... http=200 json_ok=1
B1_AUDIO door capture beep result=ESP_OK
B1_VISION queued trigger=door ...
B1_VISION upload trigger=door ... http=200 json_ok=1 result=ESP_OK
B1_AUDIO played capture-complete prompt ... http=200
B1_VISION upload trigger=schedule ... http=200 json_ok=1 result=ESP_OK
```

编译成功、烧录成功、生成 JPEG、HTTP 200 或听到提示音都只是局部证据；完整验收需要串口、后端日志和实际硬件行为一致。

## 5. 故障排查与维护

| 现象 | 优先检查 |
| --- | --- |
| `BOARD1_DEV_WIFI_SSID is empty` | 创建并填写本工程的 `main/dev_secrets.local.h` |
| Wi-Fi 已连接但 `/health` 失败 | LAN IP、`0.0.0.0` 监听、防火墙、AP 隔离和子网 |
| 回环成功但 LAN 地址失败 | 主机监听或防火墙；不是板子代码问题 |
| `B1_LIGHT upload failed` | `/api/light` 是否存在，响应是否为 2xx 且 `ok=true` |
| 门状态相反 | 确认传感器确实暗时值低、亮时值高；当前逻辑是低值关门、高值开门 |
| 门状态抖动 | 用后端日志重新统计暗/亮分布并扩大迟滞带 |
| 定时图片不上传 | 门必须为 `CLOSED`；检查 `schedule job pending`、后端在线状态和队列 |
| 上传卡住 | 检查 45 秒超时、后端耗时、图片大小、网络和 JSON 响应 |
| `json_ok=0` | 后端响应不是完整 JSON，或缺少布尔值 `ok=true` |
| 相机/LCD 花屏或卡顿 | 固定接线、稳定供电、Octal PSRAM 40 MHz；不要盲目开启相机 PSRAM DMA 或双缓冲 |
| 相机初始化失败 | GPIO4/5、GC2145 地址、电源、DVP 排线和 PSRAM 日志 |
| 传感器不可用 | 共地、GPIO4/5、I2C 地址和启动探测日志 |
| 无滴声 | I2S1 GPIO39/40/38、功放供电、扬声器和 `Speaker ready` |
| 有滴声但无“拍摄完成” | 先确认 `door` 上传成功，再检查音频接口的 PCM 格式 |
| BOOT 长按无 ASR | I2S0、`Microphone ready`、Agent Link READY 和客户端音频通道 |
| 串口不可用 | 数据线、USB Serial/JTAG 驱动及其他占用 COM 口的程序 |
| 依赖解析失败 | ESP-IDF 5.5.4 环境和 Component Manager；不要混入其他项目头文件 |

维护约束：

- Wi-Fi、后端和 Token 只放在本工程自己的 `main/dev_secrets.local.h`，不得导入其他项目的 `.h`。
- 修改接线前先核对 `config.h`、GPIO 占用、共享 I2C 和 3.3 V 限制。
- 修改相机、PSRAM、LCD DMA 或 Wi-Fi/BLE 共存配置后，重新验证预览、上传、屏幕、BLE、音频和至少三个开关门周期。
