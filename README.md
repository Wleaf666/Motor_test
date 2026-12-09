# Motor_test

基于 **STM32G431RBT6** 的电机测试固件：保留电压调试控制，新增可显式启停的扭矩幅值外环；使用板载 ADC 进行电压内环控制，复用 ADS1220 与卡尔曼库采集、滤波扭矩，并通过串口调参、查询和保存。

**上电目标为零，PWM 停止，扭矩闭环默认关闭；参数恢复不会自动启动输出。**

## 开始前

- 上电后保持传感器无负载，等待校准、归零及首个串口反馈，不用固定等待时长代替就绪判断。开启扭矩环还须收到 `feedback_valid=1`，否则返回 `NotReady`。
- 目标电压上电为 **0 V**，允许范围为 **0～18 V**；此范围是软件限制，不是功率电路的安全认证。
- 扭矩目标按绝对值控制，默认范围为 **0～3**（沿用传感器标定的工程单位）。`TorqueLimit` 可通过串口动态调整并保存；降低上限会钳位当前扭矩目标。软件无法判断用户提高后的上限是否满足机械安全范围。
- **串口断联不会自动停机**，固件保持最后一次有效目标。发送 0 V 是软件控制命令，不能替代硬件急停或断电保护。
- ADC 换算、分压比例及扭矩标定必须与实际电路一致。更换硬件后不能直接沿用本工程参数。

## 工程组成

| 路径 | 职责 |
| --- | --- |
| `Motor_test.ioc` | CubeMX 外设、时钟、DMA、中断及 RTOS 配置 |
| `Core/` | CubeMX 生成的初始化、IRQ 分发和 HAL/RTOS 配置 |
| `UserCode/app.cpp`、`app.hpp` | 应用入口：对象组装与外设句柄/板级参数注入、ISR 回调绑定、静态任务栈与采样/发送任务循环、启动步骤表及 FreeRTOS `Init` |
| `UserCode/boot/` | 启动监督：首个失败记录（`boot_diagnostics`）、资源清理动作逆序回滚及 `0x83` 启动故障循环上报 |
| `UserCode/control/MotorControl.*` | 双闭环控制类：持有 PID 和控制状态，运行电压内环、扭矩外环与 PWM 模式状态机（`Stopped/Voltage/Torque`）；PWM 定时器与通道由 `app.cpp` 构造时注入，不依赖通信协议 |
| `UserCode/ADS1220/` | 外部 ADC 驱动及使用案例 |
| `UserCode/HostCommunication/` | 上位机协议、CRC 校验和 UART DMA 收发；`HostCommands` 将命令翻译为控制/参数模块调用并映射应答码 |
| `UserCode/parameters/` | `Tuning`：扭矩 PID、卡尔曼 Q/R 与目标上限的唯一所有者，校验后同时生效到控制和滤波，并在输出已停止时保存；以及双页 Flash 存储接口 |
| `UserCode/torque/` | 扭矩测量链 `TorqueSensor`（ADS1220 读数、无载归零、扭矩换算、滤波）及复用 Math::EKF 的幅值滤波适配 |
| `UserCode/voltage/` | `VoltageSensor`：板载 ADC2 校准、循环 DMA 缓冲及输出分压/辅助电压换算；参考电压与分压电阻由 `app.cpp` 传入 |
| `UserCode/arena.cpp` | 保留全局 `new` 的 4 KB 静态线性分配策略；当前启动和业务任务不再向它分配 |
| `libs/result/` | 可独立复用的 C++23 `std::expected` 薄封装 |
| `Modules/BasicComponents/` | Git 子模块，由 cpkg 管理组件依赖 |
| `Drivers/`、`Middlewares/` | STM32 HAL、CMSIS、FreeRTOS |
| `tests/` | 使用模拟 HAL 的主机端行为回归测试 |
| `cmake/`、`CMakePresets.json` | 工具链、组件链接和 Debug/Release 构建入口 |

模块细节不在本文重复维护：

- [ADS1220 接入和最小案例](UserCode/ADS1220/README.md)
- [串口协议及通信约束](UserCode/HostCommunication/README.md)
- [上位机接口与控制交接文档](UserCode/HostCommunication/HANDOFF.md)

## 复用 Result 和格式配置

将 `libs/result/` 复制到其他 CMake 项目，用 `add_subdirectory()` 引入并链接 `result::result`。只使用头文件时，把 `libs/result/include/` 加入头文件搜索路径，并启用支持 `<expected>` 的 C++23 工具链。库不依赖 STM32 或 HAL。

```cpp
#include <result/result.hpp>

namespace app {
    enum class Error { invalid };

    template <class T = void>
    using result = ::result::Result<Error, T>;
}
```

`app::result<>` 用于只有成功或错误状态的操作，`app::result<T>` 用于返回值的操作。两者都是 `std::expected` 本身，继续使用 `std::unexpected`、`and_then` 等标准接口。

根目录 `.clang-format` 可直接复制到其他 C/C++ 工程：4 空格缩进、100 列、同行大括号，不对齐相邻声明、赋值或宏。它借鉴 rustfmt 的布局，不用于格式化 Rust 源码。

## 当前硬件配置

以下是本工程的实际资源分配，不是通用板卡接线规范；接入前仍需核对原理图。

| 外设 | 引脚或资源 | 用途 |
| --- | --- | --- |
| ADC2 Rank 1 / IN12 | PB2，DMA 缓冲下标 0 | 辅助电压采集，当前任务记录为 `Vref_5V`，未参与 ADS1220 参考电压补偿 |
| ADC2 Rank 2 / IN15 | PB15，DMA 缓冲下标 1 | 输出电压分压反馈 |
| ADC2 DMA | DMA1 Channel1，Circular，Halfword | 两路扫描数据持续搬运 |
| SPI1 | PA5 SCK、PA6 MISO、PA7 MOSI | ADS1220 通信，模式 1，8 位，当前 SCLK 为 2.25 MHz |
| TIM1 CH1 | PA8 | PWM 输出，当前载波频率 20 kHz |
| TIM2 | 定时器更新中断 | 电压 PID，当前频率 10 kHz |
| TIM3 | 定时器更新中断 | 扭矩 PID 外环，沿用已配置的 100 Hz |
| USART3 | PC10 TX、PC11 RX | 上位机通信，115200、8N1，无流控 |
| USART3 RX DMA | DMA1 Channel2，Circular，Byte | 接收命令帧 |
| USART3 TX DMA | DMA1 Channel3，Normal，Byte | 发送测量反馈 |

频率基于当前 72 MHz 时钟及现有定时器分频。RTOS tick 为 1 kHz；当前工作区业务中的 `osDelay(1)`、`osDelay(10)` 分别对应约 1 ms、10 ms 的任务延时。

ADS1220 当前使用 AIN0-AIN1 差分输入、128 倍增益、正常模式 20 SPS、外部 REFP0/REFN0 的 5 V 参考、50/60 Hz 抑制。外部参考电压必须真实接入。驱动未管理 CS 引脚，接线与时序限制见其头文件和模块 README。

## 运行流程

FreeRTOS 调用 `app.cpp` 中的 `Init`，顺序执行启动流程并在返回时退出线程：

1. 使用有静态生命周期的对象读取已保存参数；没有有效记录时使用默认值，参数区布局非法则终止启动。构造对象只绑定依赖，不启动外设。
2. 初始化 ADS1220，执行内部短接偏移校准；启动板载 ADC 校准及循环 DMA。
3. 无负载等待 1 秒后，以约 60 ms 间隔平均 32 次有效传感器读数，保存业务零点。
4. 初始化主机串口接收，配置两个 PID 与卡尔曼滤波器，启动 TIM2/TIM3 中断；此时 PWM 仍保持停止。
5. 创建采样、发送任务，全部成功后发布就绪状态并退出 `Init`。两项任务使用独立的静态栈和控制块，栈仍为 1024 B 和 512 B，不从 arena 或 RTOS 堆分配。不改变任务周期或 CubeMX 配置。

启动步骤用 `result`（`std::expected` 的类型别名）报告失败。调试器可以查看 `boot_diagnostics.failure` 的步骤和原始状态码（UART 另有子步骤），以及 `boot_diagnostics.cleanup` 中独立记录的回滚错误。启动失败时不放行业务任务，并尝试回收已启动的任务、定时器、UART RX、ADC DMA 和 ADS1220：每个步骤取得资源后登记对应的清理动作，失败时按相反顺序执行；清理失败不覆盖首个故障。PWM 在启动成功并收到合法命令前不会使能。

若应用初始化失败，回滚后 `Init` 用已由 CubeMX 配置的 USART3 直接发送 [`0x83` 启动故障帧](UserCode/HostCommunication/README.md#上行启动故障-83)，约每秒一次。它不依赖应用串口的接收回调、DMA 或业务任务；后连接上位机也能看到错误，故障路径不接受控制命令。最近一次发送结果可在 Ozone 查看 `boot_diagnostics.report_status`。若 USART3 未能初始化、链路本身故障，或程序还没进入 `Init`，仍需用调试器定位。

内部短接校准消除 ADC 自身偏移；无载归零消除当前传感器链路的零点。**若在启动阶段施加载荷，这部分载荷也会被当作零点扣除。**

| 执行位置 | 工作内容 |
| --- | --- |
| `sampleTask`（`app.cpp`） | 消费有序命令并交给 `HostCommands` 处理（含参数应用与 Flash 保存）；调用 `TorqueSensor::poll()` 取得新样本的滤波扭矩幅值并交给控制模块，随后延时 1 tick |
| TIM2 → `MotorControl::voltageTick` | 读取板载 ADC 电压；输出运行时执行电压 PID，停止时将 PWM 比较值保持为零 |
| TIM3 → `MotorControl::torqueTick` | 已启用且反馈有效时，调用 cpkg `PIDMotor::calc(ref, fdb, ff)`；前馈与动态电压上限按目标扭矩计算 |
| `transmitTask`（`app.cpp`） | 每轮延时 10 tick，优先发送命令应答，没有待发应答时上传测量反馈；DMA 忙时保留应答、跳过反馈 |

ADS1220 的 `Update()` 返回 `NotReady` 时表示转换仍在进行，采样任务等待下一轮，不发布旧数据。`NotConverting`（例如进入休眠）和 SPI 故障都会使扭矩反馈失效，关闭扭矩闭环但不误停手动电压模式。准备好后仍使用同步 HAL SPI 收发。

扭矩 PID 的 `Kp/Ki/Kd` 直接交给 `PIDMotor`，采样周期已融入离散参数，不额外乘除 `dt`。TIM3 的 100 Hz 不等于传感器新数据率：当前驱动在 Normal20 下至少等待 57 ms 后才再次读取，卡尔曼只处理新读数。默认 `Kp=1, Ki=0, Kd=0, Q=0.01, R=0.01, TorqueLimit=3` 仅是起始调试值，不是已实板整定的稳定性保证。

扭矩外环采用暂定标定 **1 V 对应 0.5 N·m**：前馈保持 `Vff=min(目标扭矩/0.5,18 V)`，非零目标的电压上限为 `Vmax=min(Vff+1.5 V,18 V)`。TIM3 将 Vmax 交给库 `setOutputMax()`，仍以 Vff 作为前馈传入 `calc()`；1.5 V 仅增加 PID 补偿空间，不加到前馈。目标 3 N·m 时前馈 6 V、电压目标最多 7.5 V，零目标仍为 0 V。目标降低后下一次 TIM3 使用更低上限；持续零扭矩读数不能使其越过上限。该比例待实板标定，软件限制不保证实测电压无过冲，不等于硬件过压保护。手动电压模式仍为 0～18 V，不套用扭矩动态上限。

关闭扭矩环会清空两个 PID 状态并停止 PWM；使能需要有效反馈和显式命令。原 0 V 电压命令在任意模式下均停止输出；扭矩模式下非零电压命令返回 `ModeConflict`。SPI/数值错误使扭矩环关闭，不会在反馈恢复后自行重新使能。`TorqueLimit` 仍只限制目标值；前馈换算比例目前为编译期常量，不新增串口参数或 Flash 字段。

PWM 启停失败时，命令应答仍为 `HardwareError`；调试器中的 `control_diagnostics.pwm` 保留操作和原始 HAL 状态。停止失败时软件仍撤销输出许可并置零比较值，但不宣称 PWM 已物理停止，Flash 保存仍被拒绝。UART 提交的 `Busy` 是正常背压；真正的提交、恢复和发布错误保留在 `app_diagnostics` 的 `last_*_error` 字段中，存储错误保留在 `parameter_diagnostics.last_storage_error`，传感器与滤波错误保留在 `torque_sensor_diagnostics` 的 `last_sensor_error` / `filter_fault` 中，后续成功不覆盖最近一次故障。

任务与 ISR 之间的独立共享浮点值采用无锁 `std::atomic<float>` 交接；目标、使能和 PID 配置通过短中断临界区与 TIM3 串行化。电压与扭矩不保证来自同一采样时刻。当前工作区无命令应答时反馈约为 100 Hz；调参期间应答优先，反馈会让位，不是硬实时周期；上报加快不提高扭矩新测量率。

## 编译

### 环境

- CMake 3.22 或更新版本、Ninja。
- Arm GNU Toolchain：`arm-none-eabi-gcc`、`arm-none-eabi-g++` 等工具可从 `PATH` 找到。
- C11、C++17；固件关闭 C++ 异常和 RTTI。
- cpkg，用于同步 `wtrproject.toml` 指定的组件与生成其构建文件。
- STM32CubeMX，用于变更 `.ioc` 并重新生成静态硬件配置；仅编译现有代码不要求启动 CubeMX。

### 初始化依赖

在工程根目录执行：

```text
git submodule update --init --recursive
cpkg sync
```

BasicComponents 子模块地址使用 GitHub SSH，首次获取需要相应的 SSH 访问权限。依赖包含 PIDMotor、CRC、StaticArena、UartRxSync、Math::EKF 和 utils；Watchdog、DMABuffer、Math::LinearAlgebra 由组件依赖引入。

`cmake/wtr_modules.cmake` 和组件 `CMakeLists.txt` 由 cpkg 管理，不要手工维护另一套组件链接规则。

### Debug 构建

```text
cmake --preset Debug
cmake --build --preset Debug
```

输出为 `build/Debug/Motor_test.elf` 和 `Motor_test.map`。Release 使用同名 `Release` 配置预设与构建预设。

本工程没有统一烧录脚本；使用与实际硬件匹配的 ST-Link 调试器或 STM32CubeProgrammer 将 ELF 下载到目标芯片。

## 上位机联调

配套 HTML 上位机位于本机独立目录 `D:\omp\stm32dbg\motor test debug`，不属于本固件 Git 仓库。**本次没有修改或测试上位机**；旧电压帧仍可使用，新增按钮和参数面板需按通信文档接入。

1. USB-UART 使用 3.3 V 电平并共地，适配器 RX 接 PC10，TX 接 PC11；不可直接接 RS-232 电平。
2. 上电保持无载，等待校准和首个反馈。串口不能同时被浏览器、串口助手等多个程序占用。
3. 电压调试仍使用原指令。扭矩调试先查询有效反馈、设置目标，再显式使能；可查询/调整 `Kp/Ki/Kd/Q/R/TorqueLimit`。保存前发送关闭扭矩环或 0 V 命令，等待停机应答，再发送保存并检查结果。
4. 检查上位机显示的是实测电压与实测扭矩，不是目标值。扭矩单位由传感器标定决定，不能仅凭界面上的 Nm 标签确认。
5. 结束实验前主动发送 0 V，并按实际设备要求切断功率输出。

通信采用 14 字节二进制帧及 CRC-16/CCITT-FALSE，不是文本命令；完整字段和可直接发送的示例见[通信说明](UserCode/HostCommunication/README.md)。

## 修改参数与排查

| 现象或需求 | 优先检查 |
| --- | --- |
| 调整电压范围、分压或 PID | `control/MotorControl.hpp` 的 `MaxVoltage`；`control/MotorControl.cpp` 的电压 PID 增益、`PwmCountMax` 与扭矩前馈比例；`app.cpp` 中 `voltage_sensor` 的参考电压与分压电阻；同步核对上位机允许范围 |
| 扭矩比例或零点异常 | `torque/TorqueSensor.cpp` 的 `TorqueVoltageRange`、`TorqueRange`，`app.cpp` 中 `torque_sensor` 的 ADS1220 配置、增益与参考电压；启动时是否有载荷 |
| 上位机收不到数据 | USART3 引脚、电平、115200 8N1、校准是否结束、UART/DMA IRQ 和回调注册开关 |
| 控制命令无效 | CRC、帧类型、保留字段及 0～18 V 范围；坏帧会被丢弃，不修改目标 |
| 反馈值长时间不变 | 查看 `update()`/HAL 状态和真实采样链路；应答提供 `feedback_valid`，但不携带数据龄期，不能据此替代传感器健康诊断 |
| 添加业务源文件 | 放入 `UserCode` 后重新执行 CMake 配置；源码通过目录扫描加入目标 |

板级配置以 `.ioc` 为准，通过 CubeMX 修改；业务逻辑放在 `UserCode`。避免在 CubeMX 自动生成区直接添加不可再生的代码。

## 扭矩反馈滤波

`UserCode/torque/FeedbackFilter.hpp` 是 cpkg `Math::EKF` 的一维应用适配：对无载归零后的扭矩取绝对值，再执行随机游走模型的预测和测量修正，不自写卡尔曼算法。只在 ADS1220 成功提供新样本时更新；TIM3 不能反复把缓存当作新测量更新滤波器。

`Q` 表示每个新样本的过程方差，`R` 表示测量方差，均使用扭矩工程单位的平方；它们不是截止频率，也不按 `dt` 换算。提高 Q 倾向于跟随新测量，提高 R 倾向于更平滑。首次有效样本用于初始化估计；修改 Q/R 后用下一个新样本重新初始化。滤波失败不发布非有限数。

`tests/torque/filter.cpp` 使用真实 EKF 和矩阵库验证正负测量的幅值一致性、波动衰减、Q/R 响应差异及非法数据处理。滤波会引入响应滞后，不能用曲线变平代替机械稳定性验证。

## 参数存储

`STM32G431xx_FLASH.ld` 将程序 Flash 限制为 124 KB，末尾 `0x0801F000～0x0801FFFF` 的两个 2 KB 页预留给参数，不放入固件加载段。链接符号 `__torque_parameters_start` 和 `__torque_parameters_size` 分别表示区域起始地址和大小。

`Torque::ParameterStorage` 保存六个参数：`Kp/Ki/Kd/Q/R/torque_limit`，不保存运行目标和使能状态。布局版本为 2，旧截止频率布局不兼容。调用方传入上述链接区域；存储实现还会核对区域确为芯片 Flash 的末尾两页。两页交替写入，CRC-16/CCITT-FALSE 校验记录，最后写提交标记，读回比对后返回结果。加载选择最新有效记录，损坏或未完成的新记录不会覆盖上一份有效参数；没有有效记录时返回 `NotFound`，由应用选择明确的默认参数。

串口帧和 Flash 记录中的浮点字段仍按 IEEE 754 binary32 小端编码。`std::bit_cast` 只用于读取和写入位模式，不改变 CRC 覆盖范围、记录偏移或提交顺序。

保存是同步操作，必须由单个任务独占 Flash。调用方必须先实际停止输出，并禁止其他路径在保存期间重新启动，才能传入 `output_stopped=true`；零目标本身不是输出已停止的证明。传入 false 时不会擦写。保存用 `std::expected` 返回结果；`SaveError.status` 保留主要错误，`relock_failed` 单独指示重新加锁失败，两者同时失败也不会丢失。调试器可从 `parameter_diagnostics.last_storage_error` 查看，线上状态码仍只报告主要错误。存储层要求所有参数有限，PID 增益和 Q 非负，R 和目标上限大于零；这些数值检查不构成机械安全边界。

这些恢复保证针对可读的有效 Flash 记录，不代表电源异常期间的硬件可靠性认证。主机测试未模拟 Flash ECC/NMI、低电压写入或真实器件寿命；全片擦除、读保护变更或烧录器擦除参数页仍会丢失参数。应用只在收到显式保存命令且 PWM 已停止时写入，重启恢复参数但保留零目标和关闭状态。

参数存储主机回归需要支持 C++23 `<expected>` 的编译器，例如在 WSL 的工程目录运行：

```text
g++ -std=c++23 -Wall -Wextra -Werror -Itests/parameters -IUserCode/parameters -IModules/BasicComponents/libs/utils/crc UserCode/parameters/ParameterStorage.cpp tests/parameters/storage.cpp -o build/parameter-storage-test
./build/parameter-storage-test
```

## 验证范围

- `tests/ads1220`：校准、配置失败恢复、新旧数据区分、单次/连续转换、监测换算和数值边界。独立构建驱动至少需要支持 `std::span` 的 C++20 工具链。
- `tests/host_communication`：黄金帧、CRC 损坏、目标范围、IT/DMA 接收、错位同步和发送缓冲生命周期。主机编译运行命令见通信模块 README。
- `tests/parameters`：重启后恢复、逐位记录损坏回退、运行中拒绝保存、非法参数与分区、每个写入步骤中断、HAL 错误及保存代数回绕。
- `tests/torque`：真实 EKF 的幅值/滤波行为，以及启动分配器的普通和过对齐对象分配。
- `tests/torque_application`：真实 `Init`、ADS1220、PID、卡尔曼、UART 协议及 Flash 模块，配合模拟 HAL/调度，验证启停、TIM3 离散 PID、在线参数/上限、模式互斥、显式保存和独立进程启动恢复；不代表实板验证。

这些是主机模拟测试，不是实板或功率电路验证。工程没有统一 `ctest` 入口，构建成功也不代表传感器标定、硬件保护及闭环参数已经适用于实际设备。

### 应用集成回归（WSL）

以下运行真实应用代码，只有 HAL 和调度是模拟。两次独立进程用于验证上电读取已保存参数，而不是只检查同一对象的缓存；测试生成的 Flash 镜像在恢复校验后删除。

```text
g++ -std=c++23 -Wall -Wextra -Werror -fno-pie -no-pie -Wl,--defsym=__torque_parameters_start=0x0801F000,--defsym=__torque_parameters_size=4096 -Itests/torque_application -IUserCode -IUserCode/HostCommunication -Ilibs/result/include -IModules/BasicComponents/protocol/UartRxSync -IModules/BasicComponents/memory/DMABuffer -IModules/BasicComponents/services/watchdog -IModules/BasicComponents/libs/utils/crc -IModules/BasicComponents/libs/control/pid_motor -IModules/BasicComponents/libs/math/EKF -IModules/BasicComponents/libs/math/LinearAlgebra -IModules/BasicComponents/utils tests/torque_application/application.cpp UserCode/control/MotorControl.cpp UserCode/torque/TorqueSensor.cpp UserCode/voltage/VoltageSensor.cpp UserCode/boot/Startup.cpp UserCode/ADS1220/ADS1220.cpp UserCode/HostCommunication/HostCommunication.cpp UserCode/parameters/ParameterStorage.cpp UserCode/parameters/Tuning.cpp UserCode/HostCommunication/HostCommands.cpp Modules/BasicComponents/libs/control/pid_motor/pid_motor.cpp Modules/BasicComponents/services/watchdog/watchdog.cpp -o build/torque-application-test
./build/torque-application-test --runtime-errors
./build/torque-application-test --exercise build/torque-application.flash
./build/torque-application-test --restore build/torque-application.flash
```

CubeMX 若重新生成链接脚本，必须再次核对程序区 124 KB 和末尾 4 KB 参数预留；不能让程序重新链接进已使用的参数页。

