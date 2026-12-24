# Embedded Framework

基于 CMake 和 ARM GNU Toolchain 的嵌入式工程，支持 `h723_mc02` 和 `f407_cboard`。

## 目录与职责

| 目录 | 职责 |
| --- | --- |
| `boards` | CubeMX 工程、板级资源映射和启动入口；手写接入代码放在 wrapper 中 |
| `bsp` | GPIO、SPI、CAN、UART、PWM 等外设操作 |
| `libs` | 数学、控制、消息、CRC 等基础设施 |
| `devices` | 由应用驱动的 LED、电机、遥控器和裁判 UI，不创建后台线程 |
| `modules/imu` | BMI088/DMIMU 采集服务、姿态输出、ESKF 和 BMI088 温控 |
| `modules/rfid` | 显式初始化的 RFID data 读取、蜂鸣提示和遥控输入限制 |
| `modules/referee` | 裁判接收线程、协议解析、类型缓存和可选类型回调 |
| `configs` | 用户 JSON 配置及生成脚本、生成头文件 |

根工程链接 `modules`，通过它引入设备、BSP 和基础库。各服务由应用显式启动；
RFID 仅在调用 `rfid::init()` 后创建读取线程。不启动 RFID 时，遥控默认允许。
RFID 的遥控限制在设备解码层执行，应用之前缓存的控制目标仍需由应用处理。

## 配置与接入

板载 BMI088、LED 和固定 GPIO 接线随选板切换；AHRS 设备和应用串口选择集中在
[`configs/user_config.json`](configs/user_config.json)，生成结果为 `configs/include/user_config.hpp`。UI 当前以 USART1 为示例，
请按实际接线修改。配置头不初始化设备，调用方式见 [devices 文档](devices/README.md#应用资源选择)。

配置入口为 `configs/scripts/generate_config.cmake`，输入保持一个 JSON，输出保持一个头文件。
入口组织公共校验、通信参数、IMU 参数和板级资源选择，C++ 输出布局由独立模板描述：

| `configs/scripts/` 文件 | 职责 |
| --- | --- |
| `values.cmake` | 数值、布尔值和三维向量校验 |
| `communication.cmake` | UI、PS2、遥控与裁判接收参数 |
| `imu.cmake` | DMIMU、AHRS、ESKF 和温控参数 |
| `boards.cmake` | 板级资源、启用选择和资源冲突检查 |
| `user_config.hpp.in` | 生成头文件模板 |

添加配置项时，在对应参数文件中读取并校验，在模板中声明 C++ 字段。
CMake 配置阶段自动生成头文件，构建时会检测 JSON 修改并重新生成。只更新编辑器配置头、
不编译固件时运行 `cmake -P configs/scripts/generate_config.cmake`。
生成头文件随仓库提交，初次打开无需构建；不要直接编辑它。
资源名称引用各板 `config.hpp` 已有定义，`none` 表示未连接。串口协议格式由生成脚本固定，
不属于接线选择。

| JSON 字段 | 用途 |
| --- | --- |
| `boards.<板型>` | AHRS 后端、串口/CAN/PS2 资源、遥控器启用选择和板级温控参数 |
| `ahrs` | 采样周期、线程栈、恢复策略、传感器零偏及 ESKF 参数 |
| `dmimu` | 设备 ID、主动/请求模式、组帧及离线超时 |
| `bmi088_heater` | 温控周期、温度超时、稳定判定、线程优先级和栈大小 |
| `referee` | 接收线程优先级、周期、离线超时和 `stack_size`（默认 2048 字节） |
| `ui`、`ps2` | 发送超时、PS2 时序及死区 |
| `remoter` | 供应用组织遥控处理的调度参数，不会创建遥控线程 |
| `application.imu_offset` | 应用参考点到 IMU 的位移，设备服务不自动执行位置补偿 |

`boards.<板型>.ahrs_device` 选择 `bmi088`、`dmimu` 或 `none`，`ahrs` 保存调度参数。
通过 `imu::start_bmi088()` 或 `imu::start_dmimu()` 启动，在 `imu::attitude::output`
订阅姿态；配置项和共享 CAN 启动顺序见 [IMU 文档](modules/imu/README.md)。

裁判系统通过 `referee::init(user_config::referee)` 启动。接收线程完成组帧、校验和解析，
应用用 `referee::read(sample<T>&)` 读取已解析的数据；需要逐包处理时，在 `referee::callbacks`
中注册对应类型，回调直接接收 `sample<T>`，无需再次解包。缓存读取和回调示例见
[模块接入文档](modules/README.md#裁判接收)。

遥控输入选择、控制映射和失联策略由应用决定，使用方式见 [设备文档](devices/README.md)。
共享总线须按各接口约定协调所有权和互斥；裁判回调运行在接收线程中，不能阻塞。

### F407 视觉串口

底盘应用独占 USART6，115200、8N1。选目标仍用 3 字节命令。
相机回传 [21 字节帧](app/include/vision_rx.hpp)，保留 A5 帧头和原状态字节。
兑换失锁、兑换有效、结束失锁、结束有效依次为 00、01、02、03（十六进制）。
位姿后附图像 PTS 低 32 位（微秒）和中行曝光估计至发送前的年龄（毫秒，向上取整）。
多字节字段小端，末字节为前 20 字节累加和的低 8 位。失锁时状态与校验之间全部清零。
**两端必须配套升级。** 混用旧 15 字节和新 21 字节格式时，错位报文也可能碰巧通过校验。

相机启动或重置时须先发失锁帧，接收端据此重新接受从小值开始的 PTS。
[横向测速](app/vision.cpp)取相邻图像的 PTS 差，允许正常回绕。重复和逆序报文不刷新时效。
图像年龄、名义线耗 2 ms 和收包后的等待时间合计须小于 200 ms，合计值不含未知的传输排队时间。
调试可看 `vision_receiver.current` 中的接收序号 `sequence`、板上收包时间 `received_us`、
连续段 `generation` 和 `vision_receiver.bad_frames`。失锁、切目标或过期后重入会打断测速和开门确认。

在仓库根目录用主机 C++17 编译器运行接收测试，无需板卡或子模块。

```sh
mkdir -p build
g++ -std=c++17 -Iapp/include tests/vision_rx.cpp -o build/vision_rx_test
./build/vision_rx_test
```

## 开发环境

安装以下工具，并将其可执行文件所在目录加入本机 `PATH`：

- CMake 3.22 或更新版本。
- Ninja。
- ARM GNU Toolchain（`arm-none-eabi-gcc`、`arm-none-eabi-g++`）。

仓库不保存个人工具链的绝对路径。更改 `PATH` 后，重新启动编辑器使其生效。
不要复制其他电脑上的 `build/`；CMake 缓存包含本机路径，应在本机重新配置。
需要个人配置时使用已被 Git 忽略的 `CMakeUserPresets.json`。

## VS Code

1. 打开仓库根目录，安装工作区推荐的 **CMake Tools** 和 **C/C++** 扩展。
2. 执行 `C/C++: Select a Configuration`，选择 `h723_mc02` 或 `f407_cboard`。
3. 直接编辑源码，使用补全、跳转和诊断；不需要 Configure 或 Build，也不需要 `build/` 目录。

IntelliSense 使用仓库内 `.vscode/c_cpp_properties.json` 的独立配置，从 `PATH` 查找
`arm-none-eabi-g++`，查询系统头文件与内置宏。所有工程路径都相对于工作区，
不依赖本机绝对路径、CMake 配置提供者或编译数据库。
两块板卡的 wrapper、HAL、CMSIS 和 ThreadX 端口分别配置，避免同名头文件混用。
`libs/`、`bsp/`、`devices/`、`modules/` 下新增头文件可直接参与解析，无需先加入构建。
共享代码一次按所选板卡的 Debug 配置分析。修改板卡宏或第三方包含目录时，
需要同步更新此文件；编辑器可见不代表该文件已接入实际构建。

需要构建固件时，再通过 `CMake: Select Configure Preset` 选择同名板卡并执行构建。
CMake preset 与 IntelliSense 配置独立选择，切板时需保持两者一致。
工作区已关闭打开工程时自动运行 CMake Configure。

本仓库默认使用微软 C/C++ 扩展提供语言服务和基于 `.clang-format` 的格式化。
如果本机安装了 clangd，请在此工作区禁用 clangd 扩展，避免两套语言服务同时运行。

如果已有窗口仍沿用旧配置，重新选择上述 C/C++ 配置并执行 `Developer: Reload Window`。
若仍有异常红线，执行 `C/C++: Log Diagnostics`，检查实际采用的 ARM 编译器、宏和包含目录。
真正的语法错误仍会正常显示；不要通过关闭诊断隐藏错误。

## 命令行构建

在仓库根目录运行：

```sh
cmake --preset h723_mc02
cmake --build --preset h723_mc02
```

构建 F407 时将上述两个命令中的 preset 名称改为 `f407_cboard`。
构建产物位于 `build/<preset名称>/`，编译数据库由 CMake 自动生成，供其他工具按需使用。

RFID 显式初始化及底层遥控限制见 [RFID 服务](modules/README.md#rfid)。
