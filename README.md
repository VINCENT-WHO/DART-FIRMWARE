# DART-FIRMWARE

制导飞镖镖体固件：F103 负责读取 IMU，H750 负责相机、机载绿灯识别和 TF 卡记录。上电后待机，检测到发射加速度后自动记录约 10 秒，落地后用 USB 读卡器取出文件。

正常固件上电后F103持续输出PWM，并持续采样、发送IMU；H750独立决定是否记录。各路PWM初值由 `f103/control_mode.h` 中的配置决定，当前源码还包含控制相关逻辑，不能将运行中的PWM描述为始终固定1500 μs。正常/调试模式由编译配置决定，串口不能切换。模式、通信和测试范围见 [F103控制板模式与通信](docs/F103控制板模式与通信.md)。

**双板升级**　正常模式请配套使用 F103 `2.3.0-normal` 和 H750 `2.6.0-green-ekf`。从触发到自动控制窗口结束持续稳滚，跟踪期间叠加俯仰和偏航。旧 H750 丢目标后会要求四路强制回中，旧 F103 不支持新的导引释放包。变更见 [更新日志](CHANGELOG.md)。

## 功能

| 芯片 | 版本 | 职责 |
| --- | --- | --- |
| STM32F103C8T6 | 2.3.0-normal / 2.1.0-debug | 正常模式持续PWM和BMI088采样发送；独立调试固件支持手动测试；转发电脑命令 |
| STM32H750VBT6 | 2.6.0-green-ekf | OV5640固定1600 µs曝光、2x增益；ROI绿灯检测及六维EKF记录；JPEG/TF记录；兼容F103常时IMU数据流 |

一次记录的流程：

1. 上电后相机和 TF 卡完成初始化，进入待机。
2. X 轴（机体长轴）加速度绝对值超过 3g 并持续 20ms 时触发（每次上电只触发一次），同时保留触发前的 200 个 IMU 样本。
3. 记录 10 秒：视频和 IMU 全程保留。自动录像默认从触发确认后 0.700 s 开始识别和视觉滤波，0.800 s 起才允许下发导引。手动录像从首帧识别，不下发导引。
4. 写出文件，之后可以把数据线翻到 H750 方向，电脑会把 TF 卡识别为 U 盘。

TF 卡上每次记录是一个 `REC#####` 目录：

| 文件 | 内容 |
| --- | --- |
| `VIDEO.AVI` | 320×240 MJPEG录像，检出时画外接矩形并标出原始检测中心 |
| `DETECT.CSV` | 每帧质心、检出标志、跳点诊断和原始绿色/补孔/测量面积 |
| `FILTER.CSV` | 原始质心/面积、EKF预测与校正状态、协方差、状态码及估计耗时 |
| `IMU.CSV`、`IMU.DLG` | IMU 数据和原始记录。配套更新两板后，自动录像的 DLG 还包含滚转控制与 PWM 快照 |
| `TIMING.CSV` | 每帧检测、标注、编码、保存及EKF耗时；搜索框、回退原因、代表候选与[漏检诊断](docs/识别程序说明.md#漏检诊断) |
| `INFO.TXT` | 本次记录的汇总信息 |

## 目录结构

```
f103/                   F103 固件源码和链接脚本
h750/                   H750 固件源码和链接脚本
  green_detector.c/.h     机载绿灯识别
  green_filter.c/.h       六维EKF与FILTER.CSV格式化
  green_annotate.c        在图像上画矩形和坐标
  camera.c, camera_slots.h  相机采集与帧槽管理
  jpeg_hw.c, jpeg_mcu.c   硬件 JPEG 后端
  jpeg_enc.c              软件 JPEG 参考实现（固件不链接）
  record_profile.c        逐帧耗时记录
common/                 两块芯片共用的协议、自动触发、AVI 头
green_light_detector/   电脑端识别工程（C++17 + OpenCV）
vendor/                 第三方库：CMSIS、STM32 HAL、FatFs、USB、OV5640 驱动
cmake/                  交叉编译工具链和清单脚本
tests/                  主机端测试和验证脚本
tools/                  烧录、串口、解码、舵机标定工具
docs/                   说明文档
```

## 编译

需要 CMake 3.21 以上、Ninja 和 Arm GNU Toolchain。

```powershell
$env:ARM_GCC_BIN = '<arm-none-eabi-gcc 所在目录>'
cmake --preset dart
cmake --build --preset dart
```

使用上述预设时产物在 `build/native/`，当前源码对应的产物也在该目录，以各目录 `manifest.json` 为准（历史构建目录如 `build/fixed-gain-1x/`、`build/f103-dual-mode/`、`build/f103-debug-mode/` 已不在本仓库中）：

| 芯片 | 文件 | 大小 | Flash 上限 |
| --- | --- | ---: | ---: |
| F103 | `f103/dart_f103.bin`、`.hex`、`.elf` | 见manifest | 64KB |
| H750 | `h750/dart_h750.bin`、`.hex`、`.elf` | 见manifest | 128KB |

同目录下的 `manifest.json` 记录版本号、大小和校验值。默认构建正常模式；调试F103需在独立构建目录配置`-DDART_F103_DEBUG_MODE=ON`，与编译优化级别Debug无关。

编译时会出现几条 `_close is not implemented` 之类的链接警告，来自 newlib 的系统调用桩，可以忽略。

`tools/build.py` 是早期直接调用 gcc 的脚本，还没有加入识别和 JPEG 模块，H750 请用上面的 CMake 命令编译。

## 烧录

两个烧录脚本都会先把芯片原有的全部内容备份到仓库旁边的 `固件备份/` 目录，烧录后再回读核对。备份目录在仓库外，不会进入版本管理。

### F103

数据线接到 **F103/DartDAP 方向**。需要 OpenOCD：

```powershell
python tools/flash_f103.py --openocd <openocd可执行文件> --scripts <openocd的scripts目录> --build-dir build/f103-dual-mode --program
```

### H750

数据线翻到 **H750 方向**，然后让板子进入 DFU：按住 BOOT 不松，短按一下 RST，再松开 BOOT。需要 dfu-util：

```powershell
python tools/flash_h750_dfutil.py --dfu-util <dfu-util可执行文件> --build-dir build/native --program
```

固件必须整版烧录，没有增量升级。

## 串口与调试

电脑与 F103 之间是 115200 波特的串口，经板载 DartDAP 转接。安装依赖后可以用串口工具发命令：

```powershell
python -m pip install -r requirements.txt
python tools/console.py --port <串口号> --command <命令> --seconds 20
```

四路 PWM 调试界面支持滑块、可设步长的 ± 微调、通道备注和中立点保存：

```powershell
python tools/pwm_debug_ui.py
```

选择串口并连接后，点击开启输出，再逐路调整。界面只接受 STATUS 含 `DEBUG manual_pwm=1` 的 `2.1.0-debug` 调试固件；正常固件和没有该能力标记的旧调试固件会被拒绝，不发送 PWM、IMU 或 H750 控制命令。暂不连接硬件时可用 `python tools/pwm_debug_ui.py --simulate` 试用。界面不会烧录，也不会修改正常模式参数；完整操作、独立调试构建命令和确认值的含义见 [PWM调试界面](docs/PWM调试界面.md)。

Ozone 调试工程：

| 文件 | 用途 |
| --- | --- |
| `f103_dartdap_ozone.jdebug` | 经板载 DartDAP 调试 F103，需要先启动 OpenOCD 服务（`debug/f103_dartdap_server.cfg`，端口 3333） |
| `f103_external_jlink.jdebug` | 用外接 J-Link 调试 F103 |
| `h750_external_jlink.jdebug` | 用外接 J-Link 调试 H750 |

## 绿灯识别

当前机载采用固定 1600 µs 曝光、2x 增益和 RGB 绿色区域识别；电脑端保留历史 HSV 方案：

- **机载**（`h750/green_detector.c`）：要求G同时高于R和B，按原始绿色和局部中值支持筛选，弱候选另查峰值信噪比与跳点。仅补齐轮廓封闭的孔洞，外框不变，面积与质心计入补孔；检出后在上帧外接矩形的1.5倍范围搜索，左右各至少扩展 32 像素，上下各至少扩展 24 像素，越界裁边，丢失/内部触边时回退全图。录像画外接矩形，结果写进 `DETECT.CSV`。
- **电脑端**（`green_light_detector/`）：历史双掩膜离线程序，与当前机载算法不再等价。

入口、阈值对应关系和测试命令见 [docs/识别程序说明.md](docs/识别程序说明.md)，电脑端的使用说明见 [docs/绿灯识别程序.md](docs/绿灯识别程序.md)。

六维EKF模型、K标定、丢失处理和CSV字段见 [docs/绿灯滤波状态估计.md](docs/绿灯滤波状态估计.md)。未标定时输出相对距离倒数；估计结果只记录，不反馈ROI或姿态控制。当前main基于ROI稳定版，编码/写回优化仍在 `dev_writeback-optimize`。

## 测试

测试都在电脑上运行，不连接板子。需要本机的 gcc、Python，部分脚本还需要 OpenCV 和 Pillow 的 Python 库。

```powershell
python tests/run_tests.py
```

默认入口先运行离线工具与打包的Python回归测试，再验证协议编解码、AVI头、自动触发、耗时记录容量、RGB识别合成输入和固定曝光寄存器逻辑。它不进行ARM固件交叉编译、链接布局检查或硬件测试。Pillow/OpenCV缺失时，AVI解码检查标记为 `NOT RUN`，汇总结果为 `PASS_WITH_SKIPS`。

仅运行离线工具与打包回归测试时，无需gcc或图像库：

```powershell
python tests/run_tests.py --tools-only
```

JPEG检查为独立可选项，不包含在默认入口中：`python tests/verify_hw_jpeg.py` 检查适配层回调和输入重排，需要主机gcc及NumPy；`python tests/verify_jpeg_encoder.py --out build/jpeg-reference-check` 检查软件参考编码器，需要Windows主机gcc、NumPy和OpenCV，输出目录必须为空。识别验证说明见 [docs/识别程序说明.md](docs/识别程序说明.md)。

这些测试只说明算法在给定输入下的行为。实际检出率和帧耗时以飞行记录里的 `DETECT.CSV` 和 `TIMING.CSV` 为准。

## 其他工具

| 文件 | 用途 |
| --- | --- |
| `tools/decode_log.py` | 把 `IMU.DLG` 导出为 CSV |
| `tools/plot_flight.py` | [实飞一键出图](docs/实飞出图.md)：`uv run tools/plot_flight.py 75`，或 Mac 双击 `tools/实飞出图.command` 选择 REC 目录 |
| `tools/validate_capture.py` | 检查一次实际记录的 DLG 和 AVI |
| `tools/pwm_debug_ui.py` | 调试固件专用四路 PWM 界面，记录通道对应关系和中立点 |
| `tools/servo_calibrate.ps1` | 舵偏角标定的 PWM 输出工具 |
| `tools/servo_neutral.ps1` | 四路舵机回中（1500 微秒），用于安装零位 |

## 烧录

两块板子的烧录流程、工具路径与常见问题见 [docs/烧录教程.md](docs/烧录教程.md)。

## 坐标系与轴定义

弹体 +X（机头）、+Y（左）、+Z（上）的约定、IMU 轴对应关系、舵面编号与符号，
见 [docs/坐标系与轴定义.md](docs/坐标系与轴定义.md)。

## 离线记录校验

解码会重写 `imu.csv`、`frames.csv`、`clock_sync.csv` 和 `roll.csv`，没有记录的表也保留表头，因此复用输出目录不会混入上一次的数据。离线分析滚转请保留原始 `IMU.DLG`，详见[滚转内录](docs/F103控制板模式与通信.md#滚转内录)。

默认校验配对的日志和录像：要求有IMU样本、视频帧记录和对应AVI，且录像可解码、帧数一致；缺少OpenCV会报告视频未验证，不能判定通过。

```powershell
python tools/validate_capture.py path/to/IMU.DLG --out build/capture-check
```

仅检查日志时显式指定 `--mode log-only`；此模式仍要求IMU样本和成功的最终结束标记，报告会注明未验证录像。校验退出码：0通过，1检查未通过，2参数或文件读写错误。详细原因保存在输出目录的 `capture_validation.json`。

## 打包交付

打包前用 `--build-dir` 选择一套构建结果，默认为 `build/native`；`--targets` 可只选择一个目标。每个目标必须有与BIN的芯片型号、长度和SHA256一致的 `manifest.json`。

```powershell
python tools/package.py --build-dir build/native --output build/packages/release.zip
```

交付包包含Git跟踪的源码、所选目标的产物及包内 `release.json`；所选产物统一放在 `dart_firmware/build/selected/`。本机配置、依赖缓存、其他构建目录、仓库父目录中的备份及外部文档不会自动收录。新增源码需先纳入Git跟踪，才会进入交付包。校验失败时不会替换已有交付包。
