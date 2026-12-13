# 2804 无刷关节电机与 FOC 驱动板

[在立创开源广场查看硬件项目](https://oshwhub.com/jakzz/project_omrobywc)

这套关节用的是 2804 中空轴无刷电机，配了两级行星减速器。驱动板用 12 V 供电，主控是 STM32G474CBT6。上位机通过 CAN 下发电流、速度或位置目标，驱动板按控制模式运行相应的闭环。

## 电机和减速器

两级减速器的总减速比约为 28.44∶1。从下往上看，电机先带动第一级太阳轮，第一级行星架再带动第二级太阳轮，最后由第二级行星架带动顶部的输出法兰。

![关节电机与两级行星减速器](https://image.lceda.cn/oshwhub/pullImage/c50e791dc8044585b77758a1c195f8f7.png)

画外壳时要留意，2804 指的是定子直径 28 mm、高 4 mm，电机的实际外径是 **34.5 mm**。电机本体高 15 mm，装上轴端磁铁后总高 19.5 mm。

电机重 37 g，额定电流 0.5 A。12 槽 14 极，固件里极对数填 7。

## 驱动板

### 供电

12 V 输入分两路，一路直接给功率桥和栅极驱动供电，另一路经 U12（AP63205）降到 5 V。

![驱动板供电电路](https://image.lceda.cn/oshwhub/pullImage/6a1ab583087b48d883bf5c70050202b6.png)

两颗 LDO 都输出 3.3 V。U2 单独给采样运放和主控的模拟部分供电（AVCC），U14 给主控的数字部分、编码器和 CAN 收发器供电（VCC）。

### 三相功率桥

TIM1 输出三对互补 PWM，送到栅极驱动芯片 FD6288Q。图里的 Q2、Q4、Q5 都是 HL6802，每颗里有两只 MOS 管，刚好组成一相的上下桥臂。

![三相功率桥](https://image.lceda.cn/oshwhub/pullImage/20e39801e9a046689f92df34085ebbce.png)

Q2 的桥臂中点接电机 A 相，下桥臂串了一只 10 mΩ 采样电阻 U3。B、C 两相接法相同，对应的采样电阻是 U8 和 U9。

### 三相电流采样

0.5 A 流过 10 mΩ 电阻，压降只有 5 mV。我用 OPA4388 的三路运放做 30 倍差分放大，剩下一路给三相采样提供 1.65 V 基准。按这个增益算，电流为 0.5 A 时，ADC 输入电压会偏离基准约 150 mV，偏高还是偏低取决于电流方向。

采样时要留意 **A、C 两相的网名**。A 相的 U3 接 U48.4，输出叫 `M0_IC`。C 相的 U9 接 U48.2，输出叫 `M0_IA`。ADC 驱动里已经按实际桥臂顺序排好了，算法拿到的就是 A、B、C 三相电流。

### 编码器和 CAN

主控通过 I²C 读取 MT6701 磁编码器。磁铁装在电机轴端，所以固件回传的位置和转速都以电机轴为准，还没按减速比换算到输出法兰。

CAN 收发器选了 TCAN332G，当前固件用 500 kbit/s 经典 CAN。板上两个 CAN 插座并联，方便把线接到下一个关节。多块板共用一条总线时，只在总线两端各留一只 120 Ω 终端电阻（R158）。

## 分层架构

![固件分层架构与数据流](https://image.lceda.cn/oshwhub/pullImage/5bff132713a14a58a9556e64dab77442.png)

以电流环为例，TIM1 同步触发三路 ADC。采样完成后，设备层把读数换算成相电流，任务层把电流和最新的转子角度交给 FOC 算法。算出的三相占空比再经设备层的 `MotorPower` 交给 PWM 驱动，写入 TIM1。

电流环设为 20 kHz，每 50 μs 跑一次。速度环和位置环的频率分别是 1 kHz 和 200 Hz。读编码器、收发 CAN 报文、运行管理和状态监测分别放在四个 FreeRTOS 任务里。

图中两条虚线标出了算法层和协议层直接使用 BSP 接口的地方。

- **正余弦计算**　算法层通过初始化时传入的 `sincos_rad` 接口使用 STM32G474 的硬件 CORDIC。换到没有 CORDIC 的 MCU，保留接口，改用数学库的 `sinf()` 和 `cosf()` 就行。工程里已有软件实现，移植后记得重测电流环耗时。
- **CAN 报文收发**　协议层直接用板级驱动（BSP）定义的 CAN 帧做编解码，通信任务负责调用 FDCAN 驱动收发。设备层的 `RemoteHost` 负责握手和会话管理。

**工程默认关闭功率输出。** 电角度零点需要根据实际装配情况标定，电机参数和三环配置见 [motor_config.c](Public/Config/Src/motor_config.c)。

### 从采样中断到写完 PWM 要多久

优化后，PWM 快环在模拟输入回放测试中平均耗时 **12.52 μs**，最长 **14.45 μs**。

## 编译固件

工程使用 STM32CubeMX 和 CMake，仓库内已包含 HAL、CMSIS 和 FreeRTOS 源码。将 Arm GNU Toolchain、CMake 3.22 及以上版本、Ninja 和 Python 3.10 及以上版本加入 PATH，在仓库根目录执行以下命令。

```sh
cmake --preset Release
cmake --build --preset Release
```

链接后，[check_ccm.py](tools/check_ccm.py) 会检查快环调用链和内存布局。通过后在 `build/Release/` 下生成 `Joint_motor.elf`、`Joint_motor.hex` 和 `Joint_motor.bin`。

经典 CAN 的主机编解码示例见 [can_host.py](tools/can_host.py)。运行 `python tools/can_host.py selftest` 即可在电脑上检查报文编解码和握手逻辑。

## 许可证

本项目的原创代码采用 [MIT 许可证](LICENSE)。STM32CubeMX 生成代码及第三方组件保留各自的版权和许可声明，详见 [CMSIS](Drivers/CMSIS/LICENSE.txt)、[STM32G4 设备支持](Drivers/CMSIS/Device/ST/STM32G4xx/LICENSE.txt)、[STM32G4 HAL](Drivers/STM32G4xx_HAL_Driver/LICENSE.txt) 和 [FreeRTOS](Middlewares/Third_Party/FreeRTOS/Source/LICENSE)。
