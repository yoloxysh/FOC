# FOC_TEST V0.1.0 三轴采集与控制验证

适配 AT32F403ARCT7、MP6540、KTH5701 和 2804 电机。打开 [Keil 工程](project/MDK_V5/FOC.uvprojx)，使用 ARMCC 5.06 update 6 和 C99 编译。输出位于 project/MDK_V5/objects/FOC.hex。

**本版用于采集验证。** FOC_OUTPUT_MASK 默认值为 0，九个 PWM 引脚保持模拟输入，应用没有电机启动命令。即使修改掩码，也不会自动标定或转动。板上 EN 和 nSLEEP 固定拉高，软件无法保证功率桥高阻。PWM 全低可能产生短接制动。首轮验证断开电机，不要依靠软件停机代替硬件断电。

## 修改入口

| 文件 | 用途 |
|---|---|
| [config/motors.h](config/motors.h) | 2804 参数、限幅和控制频率，角度 rad，速度 rad/s，电流 A，电压 V |
| [interfaces/foc_port.h](interfaces/foc_port.h) | 每轴注入独立上下文、反馈快照、占空比输出、停车回调、高阻能力 |
| [core/foc.c](core/foc.c) | C99 三环、角度展开、预测、矢量限幅和锁存保护，无 MCU 或 RTOS 依赖 |
| [components/feedback.c](components/feedback.c) | KTH5701 XY 解码、MP6540 零点统计 |
| [boards/foc_test_v1/board.c](boards/foc_test_v1/board.c) | profiles 和三套静态实例，负责装配和每轴采样换算 |
| [boards/foc_test_v1/board.h](boards/foc_test_v1/board.h) | 输出掩码、时钟、触发点、初始 ADC 增益 |
| [platform/at32f403a/drive.c](platform/at32f403a/drive.c) | 定时器、ADC、中断及故障输入 |
| [platform/at32f403a/sensors.c](platform/at32f403a/sensors.c) | SPI2 中断收发、USART3 发送 |
| [tests/bench.c](tests/bench.c) | PC 模拟平台注入及空载电机测试 |
| [tests/arm_smoke.py](tests/arm_smoke.py) | AXF 入口、采样、SPI、串口和输出锁定回归 |

新平台可保留 interfaces、core 和适用的 components，替换 boards 和 platform。MotorConfig 与 ctx 的生命周期须覆盖 Motor。端口函数不阻塞，反馈时间戳使用同一无符号微秒时基。控制器固定周期单写入，跨任务指令需通过队列在控制边界应用。

原工程在 main.c 调用 board_start，在 freertos_app.c 调用 board_service。重新用 WorkBench 生成时核对这两个用户区、任务栈 256 words、四个外设宏、Keil 新组、根目录包含路径及 C99。FOC.ATWP 尚未同步新增外设配置。

## 硬件与观测

| 轴 | PWM ABC | ADC1/2 同步 A、B | CS / INT | nFAULT |
|---|---|---|---|---|
| 1 | PA0/1/2，TMR2 123 | PA4/5 | PB12 / PB3 | PC12 |
| 2 | PA10/9/8，TMR1 321 | PC0/1 | PA7 / PB4 | PC11 |
| 3 | PC6/7/8，TMR8 123 | PC5/PB0 | PC4 / PB5 | PC10 |

三相和为零时用 C = −A−B。每轴第三路 ADC 未接入。PB2、PA3、PC3 作为重复故障网络保持模拟输入。TMR1 OC4 触发双 ADC 抢占序列。三个定时器在同一临界区顺序启动，未验证实际偏差。当前 120 MHz APB2 除 6，ADC 时钟 20 MHz。触发点距谷底约 5 μs，三次转换的实际窗口需示波器确认。DWT 记录 ADC 中断耗时，不包含全部后台工作。

KTH5701 假定 TXYZ 默认格式、XY 平面，SPI2 模式 3，约 3.75 MHz。INT 高时发 0x46 读取，时间戳为发起读取的时刻，尚未补偿内部转换延迟。角度由 atan2 计算，范围 ±π。每个片选只允许一个实际应答器。SPI 超时后不再启动新事务，需排查线路并复位。

J9 的 PB10 输出 USART3，115200 8N1，VOFA+ JustFloat，每 20 ms 一帧。每轴依次输出原始 A、原始 B、角度、状态、锁存故障，三轴共 15 个小端 float，末尾 00 00 80 7F。无效角度显示 0，务必同时检查状态。

| 状态位权 | 含义 |
|---|---|
| 1 | 编码器样本在 5 ms 内 |
| 2 | ADC 零点合格且未撞量程 |
| 4 | nFAULT 低 |
| 8 | 零点超范围或不稳定 |
| 16 | 支持硬件高阻，本板为 0 |
| 32 | 两帧之间未看到 ADC 中断进展 |

锁存故障按位相加，1 驱动异常或输出锁定，2 电流异常，4 角度异常，8 数值非法，16 控制时序超限。调试器查看 board_stats、axis_io、motors。ADC 启动 50 ms 后采 2048 组，零点期望 1950～2146，峰峰值不超过 32 计数。保持电机静止且无残余电流，零点失败查明原因后重启。

## 运行验证

在工程根目录执行以下命令，PC 测试可用兼容 C99 的编译器替代 Zig。

~~~powershell
zig cc -std=c99 -O2 -Wall -Wextra -Werror -I. core/foc.c components/feedback.c tests/bench.c -o bench.exe
.\bench.exe
python -m pip install unicorn pyelftools
python tests/arm_smoke.py
~~~

ARM 测试读取刚编译的 AXF，替代时钟、延时、硬件校准等函数，手工触发中断并填充外设寄存器。测试依赖当前 ARMCC 结构体布局。它无法验证实际触发路由、器件通信和物理时序。

## 进入带电闭环前

1. 核实独立断电措施、限流、母线和 nFAULT，先断开电机验证采样频率、零点、编码器方向及数据新鲜度。
2. 确认每轴两路电流极性和实际增益，检查 ADC2 同步及有效低侧窗口、三个定时器初相和比较寄存器更新期限。未验证前保持输出掩码为零。
3. 实现受控对齐和逐轴方向辨识。motor_calibrate 只接收已验证的方向和电角度偏移，没有自动施加对齐电压。方向必须为 ±1。机械位置基于当前会话展开，断电后无多圈记忆。
4. 实现独立的指令超时、机械限位、故障复位授权和输出停机验证，再进行单轴限流试验。motor_request 的 TORQUE 输入为 Iq 安培，VELOCITY 为 rad/s，POSITION 为 rad。使用额定母线估算，硬件未提供母线采样。板端尚未接入运动命令、在线整定或 Flash 保存。
5. 带载重新辨识惯量，验证速度环和位置环。最后确认全轴计算预算与供电能力。
