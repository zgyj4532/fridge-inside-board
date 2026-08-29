# ESP32-S3 拍照上传阻塞修复复盘与 outside-board 迁移指南

[返回项目 README](../README.md)

日期：2026-08-29  
当前验证工程：`fridge-inside-board`  
后续目标工程：`fridge-outside-board`

## 1. 文档目的

本文复盘 `fridge-inside-board` 定时拍照后上传阻塞、JPEG 请求体上传不完整、后端返回 HTTP 499 的诊断与修复过程，并给出迁移到 `fridge-outside-board` 的执行顺序和验收标准。

本文不是让 outside-board 直接复制 inside-board 的文件或头文件。可复用的是 HTTP 生命周期、任务优先级、上传队列和验收方法；摄像头、PSRAM DMA、LCD/OLED、GPIO 和响应解析必须按 outside-board 当前实现重新核对。

## 2. 最终结论

本次故障不是单一的“后端接口失效”，而是以下因素叠加：

1. 板端误把 `esp_http_client_config_t.keep_alive_enable = false` 当成关闭 HTTP/1.1 持久连接。这个字段控制 TCP keepalive 探测，不等价于发送 `Connection: close`。
2. 光敏每秒一次、温湿度每 10 秒一次、健康检查每 30 秒一次，持续创建短连接；网络出现高延迟或丢包后，超时请求在后端残留为多条长期 `Established` 连接。
3. 图片、光敏、温湿度和健康检查共用一个 HTTP 通道，但图片在等待通道时，小请求仍可能排队并不断消耗无线发送窗口。
4. 摄像头连续取帧和 LCD 预览会继续使用 DVP、PSRAM 和总线资源，图像上传期间若不暂停，会加重 Wi-Fi 抖动。
5. 后端 `/api/vision` 在收到完整 JPEG 后执行同步视觉处理；如果直接运行在 FastAPI 事件循环中，会拖慢同进程内的健康检查和其他接口。

有效修复由五部分组成：

- 所有板端 HTTP 请求显式发送 `Connection: close`。
- 全部 HTTP 请求继续使用一个互斥通道，图片任务在排队阶段就声明最高优先级。
- 图片上传期间暂停健康检查、光敏上报、温湿度上报和摄像头继续取帧。
- 光敏保持每秒本地采样，但降低网络上报频率，状态变化立即上报，失败后退避。
- 后端把同步视觉处理移入线程池，避免阻塞 ASGI 事件循环。

## 3. 修复前的真实表现

### 3.1 请求体固定在中途断开

后端多次看到：

```text
received=5466 expected=7319 -> HTTP 499
received=5466 expected=7420 -> HTTP 499
received=5466 expected=7370 -> HTTP 499
```

更早一次故障也停在：

```text
received=5760 expected≈7000
ESP_ERR_HTTP_WRITE_DATA
```

这类证据说明故障发生在“ESP32 发送 JPEG 请求体”阶段，后端视觉模型甚至还没有拿到完整图片。此时不应优先修改模型提示词、JSON 解析或库存逻辑。

### 3.2 偶尔成功不等于稳定

修复前也出现过一次 7343 字节 JPEG 最终完整到达，但请求体传输耗时 32.454 秒。前面连续三张图片已经 499，因此它只能证明链路偶尔能通，不能证明阻塞问题已经解决。

### 3.3 连接积压证据

修复前，主机上同时存在 8 到 10 条来自同一 ESP32 的长期 `Established` 连接。部分连接保持数分钟，新的光敏、传感器和健康请求仍在继续创建连接。

这会形成恶性循环：

```text
网络抖动
  -> 小请求超时并留下未正常结束的连接
  -> 新请求继续创建连接
  -> Wi-Fi/TCP 资源更加紧张
  -> JPEG 更难获得连续发送窗口
  -> JPEG 中途断开并返回 499
```

### 3.4 串口监视会干扰复现

长时间打开 COM 口时，板端网络延迟和丢包显著增加，打开或关闭端口还可能触发 USB UART 复位。因此真实稳定性验收必须在短时串口确认启动后关闭 COM 口，再观察至少三个自然定时周期。

## 4. 修复后的真实结果

关闭 COM 口后，干净验证窗口内连续四轮定时上传结果如下：

| 轮次 | JPEG 完整字节 | 请求体接收耗时 | `/api/vision` 总耗时 | HTTP |
| --- | ---: | ---: | ---: | ---: |
| 1 | 7051/7051 | 3368.7 ms | 7548.1 ms | 200 |
| 2 | 7032/7032 | 4499.8 ms | 8379.4 ms | 200 |
| 3 | 7057/7057 | 6451.0 ms | 10260.0 ms | 200 |
| 4 | 7165/7165 | 5338.5 ms | 9577.7 ms | 200 |

干净窗口统计：

```text
CompleteBodies = 4
Vision200      = 4
Vision499      = 0
```

连接状态也从多条长期 `Established` 变为请求完成后进入可回收的 `TIME_WAIT`，只有正在处理的单个请求可能短暂显示为 `Established`。

固件结果：

```text
fridge_inside_board.bin = 0x154270 bytes
应用分区剩余 = 56%
SHA256 = 61BDE6A4FBEED3D7497A18067ACF6AEF400FD5C322F6074C543E96DA13613348
```

COM4 烧录的所有区域哈希校验通过，后端全量测试 178 项通过。

## 5. 板端实现详解

### 5.1 显式关闭 HTTP/1.1 连接

位置：`main/board1_agent_client.cpp`

所有请求的公共 Header 中增加：

```cpp
esp_err_t err = esp_http_client_set_header(client, "Connection", "close");
```

随后再设置设备标识、节点标识、固件版本、请求 ID 和认证 Header。

注意：

- `keep_alive_enable = false` 仍可保留，但不能把它当成 HTTP 断连实现。
- GET、POST、图片、音频请求都应经过同一套公共 Header 逻辑。
- 每次 `esp_http_client_perform()` 后仍必须调用 `esp_http_client_cleanup()`。
- outside-board 若复用已有 client handle，需要明确决定是“严格单次连接”还是“受控连接池”，不能处于语义不清的中间状态。

### 5.2 所有 HTTP 请求串行化

位置：`main/board1_agent_client.cpp`

当前使用全局互斥锁：

```cpp
std::mutex s_http_mutex;
```

每次请求创建 client 前获取锁，收到响应并 cleanup 后释放锁。这样可以防止多个 FreeRTOS 任务同时调用 ESP HTTP client 和 Wi-Fi socket。

outside-board 已有 `Board2AgentHttpAcquire()`、`Board2AgentHttpRelease()` 和 busy 标志时，不需要照搬 `std::mutex`；应保留其 FreeRTOS semaphore 方案，只补齐图片优先级和 HTTP 关闭语义。

### 5.3 图片任务从排队阶段获得优先级

位置：

- `main/board1_agent_client.h`
- `main/board1_agent_client.cpp`
- `main/board1_network.cpp`
- `boards/fridge-inside-board/fridge_inside_board.cc`

新增全局原子状态：

```cpp
void Board1AgentSetVisionUploadActive(bool active);
bool Board1AgentVisionUploadActive();
```

上传任务在调用 HTTP 前就执行：

```cpp
Board1AgentSetVisionUploadActive(true);
vision_upload_active_.store(true, std::memory_order_release);
```

请求结束后再清除两个标志。标志必须在等待 HTTP 互斥通道之前设置，否则小请求仍可能连续抢在 JPEG 前面。

健康检查循环看到图片活跃标志时只短暂延迟，不发起 `/health`。传感器上报循环也直接跳过本轮光敏和温湿度请求。

### 5.4 拍照与上传解耦

位置：`boards/fridge-inside-board/fridge_inside_board.cc`

摄像头任务只做以下工作：

1. 获取当前 RGB565 帧。
2. 使用 `frame2jpg()` 编码 JPEG。
3. 把 JPEG 指针、字节数和触发原因放入 `VisionJob` 队列。
4. 把 JPEG 所有权转移给上传任务，不在摄像头任务中等待 HTTP。

上传任务从队列获取 `VisionJob`，生成请求 ID，调用 `/api/vision?trigger=schedule|door`，记录 HTTP、JSON 解析结果和耗时，最后释放 JPEG。

所有权规则必须保持清楚：

```text
frame2jpg 分配 JPEG
  -> 入队成功：上传任务负责 free
  -> 入队失败：摄像头任务负责 free
```

否则迁移时容易产生重复释放、内存泄漏或队列中悬空指针。

### 5.5 上传期间暂停取帧

inside-board 在图片上传期间不再调用 `esp_camera_fb_get()`，LCD 保留最后一帧：

```cpp
if (vision_upload_active_.load(std::memory_order_acquire)) {
    vTaskDelay(pdMS_TO_TICKS(20));
    continue;
}
```

这不是关闭 LCD，也不是反复重建摄像头。它只是暂时不取新帧，上传完成后继续预览，因此比在上传期间反复初始化相机或清屏稳定。

### 5.6 inside-board 的相机配置

本板当前使用：

```cpp
cfg.fb_count = 1;
cfg.fb_location = CAMERA_FB_IN_PSRAM;
cfg.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
```

预览周期为 100 ms，即上限约 10 FPS。

本板当前 `sdkconfig` 为：

```text
# CONFIG_CAMERA_PSRAM_DMA is not set
```

这是 inside-board 当前已验证组合，不是所有板子的通用答案。

outside-board 的成功案例曾依赖：

```text
CONFIG_CAMERA_PSRAM_DMA=y
单个按需 PSRAM frame buffer
```

因此迁移时应保留 outside-board 已验证的 PSRAM DMA 配置，不能因为 inside-board 关闭了它，就把 outside-board 也关闭。反过来，也不能把 outside-board 的 `CONFIG_CAMERA_PSRAM_DMA=y` 强行打开到 inside-board。两块板必须分别验收。

### 5.7 光敏采样与网络上报分离

inside-board 保持：

```text
本地采样：1 秒
正常上报：2 秒
失败退避：5 秒
门状态变化：立即上报
```

这样既能从后端日志观察阈值，又不会每秒建立一次 TCP 连接。

当前正确的冰箱场景逻辑是：

```text
低照度、黑暗：CLOSED，冰箱门关闭
高照度、明亮：OPEN，冰箱门打开
```

当前阈值实现：

```cpp
raw <= LIGHT_DOOR_CLOSED_MAX_RAW -> CLOSED
raw >= LIGHT_DOOR_OPEN_MIN_RAW   -> OPEN
中间区域                            -> 保留上一状态
```

迁移 outside-board 时必须先确认其光敏分压方向。若硬件电路导致“越亮 ADC 越低”，阈值比较方向可能与 inside-board 不同；应依据实测 ADC，而不是依据变量名猜测。

### 5.8 定时、门事件和重试策略

inside-board 的定时周期仍为 60 秒，只有状态为 `CLOSED` 时才执行定时拍照。门完成一个开关周期产生的拍照优先于已排队的定时拍照。

JPEG 当前只发送一次：

```cpp
#define BACKEND_VISION_RETRY_ATTEMPTS 1
```

原因是“板端超时”不能证明后端没有完成库存对账。自动重传同一张图片可能产生重复新增、更新或删除。

如果 outside-board 必须重试，应同时满足：

1. 同一图片复用相同 `X-Request-ID`。
2. 后端对请求 ID 实现真正的幂等处理。
3. 日志能区分传输重试和新的定时/门事件。

在没有幂等保证前，优先采用“一张 JPEG 只发一次，等待下一次真实触发”。

## 6. 后端配合修复

位置：`../fridge-agent/app/main.py`

### 6.1 流式读取请求体并记录实际进度

后端按 chunk 读取图片，记录：

- `Content-Length` 预期值。
- 实际接收字节数。
- 请求体接收耗时。
- 客户端在上传完成前断开时返回 HTTP 499。

因此看到：

```text
received < expected + 499
```

可以直接判定是请求体传输未完成，而不是模型处理失败。

### 6.2 同步视觉处理移入线程池

请求体完整后使用：

```python
return await run_in_threadpool(
    agent.process_vision,
    body,
    media_type=content_type,
    trigger=trigger,
    device_id=device_id,
)
```

这保证慢速同步视觉识别不会阻塞 `/health`、光敏和传感器接口所在的 ASGI 事件循环。

回归测试位于 `../fridge-agent/tests/test_api.py`：

```text
test_vision_processing_does_not_block_health
```

迁移 outside-board 时通常不需要再次修改这个共享后端，但必须确认运行中的后端确实加载了这版代码，而不是只看工作区文件。

## 7. outside-board 迁移执行顺序

以下步骤要求一次只改变一个可观测变量。不要同时修改 PSRAM DMA、LCD 时钟、相机缓冲、HTTP client 和任务优先级，否则出现花屏或超时时无法定位原因。

### 阶段 0：保存基线并重新核对板级差异

先记录 outside-board 当前状态：

- 当前 `config.h`、`sdkconfig`、`sdkconfig.defaults`。
- GC2145 引脚、SCCB I2C、OLED/LCD 引脚和 SPI/I2C 端口。
- 八线 PSRAM 占用的 GPIO。
- `CONFIG_CAMERA_PSRAM_DMA` 当前值。
- frame buffer 数量、位置、grab mode、像素格式和帧尺寸。
- 当前 HTTP 互斥、响应缓冲和 JSON 解析上限。
- 当前定时、按钮、门事件和音频逻辑。
- 当前可成功编译的固件大小和 SHA256。

outside-board 不是 Git 仓库时，应先复制待改文件到项目内明确命名的备份目录，或生成只读 diff 记录。不要导入 inside-board 的 `.h`，也不要复制真实 Wi-Fi 密钥。

### 阶段 1：只修 HTTP 连接生命周期

在 outside-board 公共 Header 设置函数中增加：

```cpp
esp_http_client_set_header(client, "Connection", "close");
```

确认所有图片、健康、传感器、聊天和音频请求都走公共 Header，且所有退出路径都 cleanup/release HTTP client 和互斥锁。

编译、烧录后先只观察小请求。PASS 标准：

- 后端接口持续 200。
- ESP32 每次请求后连接进入 `TIME_WAIT`。
- 不再累积多条数分钟的 `Established`。

### 阶段 2：增加图片优先级

outside-board 已有 HTTP semaphore 时：

1. 新增“视觉任务已经排队或上传中”的原子标志。
2. 在等待 HTTP semaphore 之前置为 true。
3. 健康、传感器、光敏、聊天等周期任务看到标志后暂缓请求。
4. 图片收到响应或失败退出后清除标志。
5. 所有异常退出路径都必须清标志并释放 semaphore。

不要只使用“已经拿到 HTTP 锁”的 busy 标志，因为那无法阻止小请求在 JPEG 排队期间插队。

### 阶段 3：将拍照和 HTTP 上传解耦

若 outside-board 当前在摄像头/LCD 任务里同步执行 `esp_http_client_perform()`，应改为：

```text
摄像头任务：取帧 -> JPEG -> 入队 -> 立即返回预览循环
上传任务：出队 -> HTTP -> 解析响应 -> 释放 JPEG
```

队列深度不宜无限扩大。对库存拍照而言，积压多张过期图片通常比丢弃旧定时任务风险更高。门事件应优先于定时事件。

### 阶段 4：上传期间暂停摄像头取帧

先保留 outside-board 当前已经稳定的 LCD/OLED 初始化和刷新代码，只在图片上传期间停止请求新 frame buffer，保留最后一帧显示。

如果屏幕再次花屏：

1. 先确认是否只在上传期间发生。
2. 检查是否误改 LCD SPI/I2C 引脚或时钟。
3. 检查相机 frame buffer 是否在 LCD DMA 尚未完成时被归还。
4. 检查 PSRAM DMA/cache 同步。
5. 不要通过同时更改五个相机参数来碰运气。

### 阶段 5：降低非图片 HTTP 压力

保留传感器本地采样频率，把网络上报频率单独配置。推荐从以下值开始：

```text
光敏本地采样：1 秒
光敏正常上报：2 秒
光敏失败退避：5 秒
温湿度上报：10 秒
健康检查：30 秒
状态跳变：立即上报
```

如果 outside-board 没有光敏高频接口，不要为了与 inside-board 一致而新增无用流量。

### 阶段 6：核对 outside-board 的响应解析

outside-board 曾出现：

```text
HTTP status=200
response=8191B
json_ok=0
```

这表示后端已经处理成功，但板端固定约 8 KiB 的响应累加器截断了 JSON。迁移完成的 PASS 标准必须包含：

```text
HTTP 200
response_truncated=false
JSON 可解析
ok=true
json_ok=1
```

只看到后端 HTTP 200 不能宣布板端端到端成功。

## 8. 编译、烧录和短串口确认

ESP-IDF 5.5.4 环境异常时，可用安装的 Python 调用 `activate.py --export`，在当前 PowerShell 中执行其输出，再运行 `idf.py`。

示意命令：

```powershell
$idfRoot = '<ESP-IDF-5.5.4路径>'
$idfPython = '<idf5.5 Python路径>'
$activateOutput = & $idfPython "$idfRoot\tools\activate.py" --export
Invoke-Expression ($activateOutput -join "`n")
idf.py build
idf.py -p COMx flash
idf.py -p COMx monitor
```

串口只确认以下启动证据后立即关闭：

- Wi-Fi 已关联并获得局域网 IPv4。
- 后端 `/health` 返回 200。
- GC2145 PID 正确且 camera ready。
- OLED/LCD 初始化成功且无刷新错误。
- 图片上传队列和任务已创建。
- BLE、麦克风、功放等原有能力仍初始化成功。

不要长时间占用 COM 口做网络稳定性验收。

## 9. 后端与连接观测命令

以下命令只用于观测，不应把主机 curl 当作板端验收。

### 9.1 健康检查

```powershell
Invoke-RestMethod -Uri 'http://127.0.0.1:8000/health' -TimeoutSec 5
```

### 9.2 查看图片日志

```powershell
rg -n "api/vision|\[vision\]|status=499|请求体接收完成" `
  '..\fridge-agent\logs\fridge-agent.log'
```

### 9.3 查看设备连接状态

先从串口或后端 access log 确认设备 IP，再执行：

```powershell
Get-NetTCPConnection -LocalPort 8000 |
  Where-Object RemoteAddress -eq '<ESP32局域网IP>' |
  Group-Object State |
  Select-Object Name, Count
```

正常情况允许短暂 `Established` 和较多 `TIME_WAIT`，异常情况是同一设备长期残留多条 `Established`，数量持续增长。

## 10. outside-board 最终验收表

| 阶段 | PASS 标准 | 不能替代的证据 |
| --- | --- | --- |
| 编译 | `idf.py build` 成功，分区空间充足 | 不能证明硬件运行 |
| 烧录 | 所有写入区域 Hash verified | 不能证明 Wi-Fi 或相机正常 |
| 启动 | 串口有 Wi-Fi/IP、camera ready、显示初始化 | 不能证明图片上传成功 |
| 定时触发 | 至少三个自然周期，每周期一个 `trigger=schedule` | 手工 curl 不能替代 |
| 请求体 | 每轮 `received == expected`，JPEG 首尾完整 | JPEG 编码成功不能替代 |
| 后端 | 每轮 `/api/vision` HTTP 200，无 499 | HTTP 200 不能证明板端解析 |
| 板端响应 | `response_truncated=false`、`json_ok=1` | 后端 access log 不能替代 |
| 去重 | 一张图只产生一次库存对账 | 多次 200 反而可能是重复上传 |
| 连接 | 无持续增长的长期 `Established` | 单次连接快照不能替代多周期观察 |
| 显示 | 用户目视 OLED/LCD 无花屏，上传后预览恢复 | 串口无报错不能替代 |
| 门事件 | 实际开关门触发一次拍照，电气方向正确 | 手动按钮不能替代 |
| 音频 | 按需求完成提示音和中文播报 | 仅打印 `speak` 文本不能替代播放 |

推荐连续观察至少三个自然 60 秒周期。每一轮都应满足：

```text
仅一个 schedule 触发
完整 JPEG 请求体
HTTP 200
板端 json_ok=1
无 499
无 ESP_ERR_HTTP_WRITE_DATA
无重复库存对账
上传完成后显示和小请求恢复
```

## 11. 故障分流速查

| 现象 | 优先检查 | 暂时不要先改 |
| --- | --- | --- |
| `received < expected`、HTTP 499 | ESP32 发送、Wi-Fi、连接积压、相机与上传竞争 | 模型提示词、库存解析 |
| 请求体完整，但等待响应超时 | 后端处理耗时、事件循环阻塞、板端超时 | 摄像头引脚 |
| 后端 200，板端 `json_ok=0`、约 8191B | 响应缓冲截断、JSON 解析 | 重拍和重复上传 |
| `wifi:m f null` | 相机缓冲、PSRAM DMA、Wi-Fi 内存、任务栈 | 防火墙 |
| `ESP_ERR_HTTP_CONNECT` | 后端局域网地址、防火墙、AP 隔离、同网段路由 | 视觉模型 |
| OLED/LCD 花屏，但 JPEG 正常 | 显示 DMA、buffer 生命周期、SPI/I2C 时序 | 后端接口 |
| JPEG 和预览同时损坏 | DVP、XCLK/PCLK、PSRAM DMA/cache、供电 | HTTP Header |
| HTTP 200 但模型返回非 JSON 文本 | 后端模型输出约束和容错解析 | 板端网络重传 |

## 12. 已知边界与后续事项

1. inside-board 的四轮图片传输均完整并 HTTP 200；前三轮后端正常解析为空食材列表。
2. 第四轮模型返回了中文说明而不是约定 JSON，后端记录“视觉识别结果不是合法 JSON”。这不属于上传阻塞，但说明模型输出契约仍需单独加固。
3. 为避免串口干扰，干净的四轮验证主要使用后端请求体和 HTTP 日志；outside-board 最终验收还应补一轮短时串口 `json_ok=1` 证据。
4. 主机后端 PID、设备 IP、COM 端口都会变化，文档中的历史运行值不能作为下一次运行的当前值。
5. 不得把真实 Wi-Fi 密码、Token 或其他密钥写入本指南、Git 或公共日志。
6. outside-board 应保留自身已经验证的 `CONFIG_CAMERA_PSRAM_DMA=y`，除非新的单变量 A/B 测试证明它是故障源。

## 13. 本次 inside-board 涉及的文件

板端：

- `main/board1_agent_client.h`
- `main/board1_agent_client.cpp`
- `main/board1_network.cpp`
- `boards/fridge-inside-board/config.h`
- `boards/fridge-inside-board/fridge_inside_board.cc`
- `sdkconfig`
- `sdkconfig.defaults`

后端：

- `../fridge-agent/app/main.py`
- `../fridge-agent/tests/test_api.py`

迁移 outside-board 时，应在它自己的相应模块中重新实现，不要导入上述板端头文件。
