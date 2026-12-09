JustFloat 是 VOFA+ 上位机最常用的二进制流传输协议之一，核心特点是直接按顺序发送 32 位单精度浮点数（float）的原始字节，再附加一个固定的 4 字节帧尾(0x00, 0x00, 0x80, 0x7F)。
优点：吞吐高、CPU 开销小：无需调用 printf 转成 ASCII 字符串，省去格式化与解析开销，高采样率下更不容易阻塞控制或采集任务。
      无需额外数据包头、校验和等开销，节省带宽。
缺点：无法保证传输的完整性，需要上层应用做数据校验；无法保证传输的顺序性，需要上层应用做数据排序。  


硬件：
    正点原子MiniPROstm32H750开发板
    肌电采集集片+肌电放大器
    RMD-X6-P20-60(肘)+RMD-X8-P20-120(肩)

单电机指令发送：0x140 + ID(1~32)
多电机指令发送：0x280
回复：0x240 + ID(1~32)
电机关闭0x80 00 00 00 00 00 00 00
电机停止0x81 00 00 00 00 00 00 00

Ethercat:
    使能步骤：1.设置运行模式0x6060;
             2.写入控制字0x6040=0x0006;
             3.等待状态字,读取 0x6041，确认进入伺服准备好状态
            （0x231）
             4.写入控制字0x6040=0x0007;
             5.等待状态字读取 0x6041，确认进入等待打开伺服使能
            状态（0x233）
             6.写入控制字0x6040 = 0x000F
             7.等待状态字读取 0x6041，确认进入伺服使能状态（0x237）

cubemx配置：
时钟树：
    系统时钟与晶振：
        HSE = 25 MHz（DIVM1=5, DIVN1=192, DIVP1=2），主频 SYSCLK = 480 MHz，HCLK = 240 MHz，APB1/APB2 = 120 MHz
    TIM2 触发频率：
        TIM2 时钟为 240 MHz，配置 Prescaler = 240-1、Period = 1000-1，MasterOutputTrigger = TIM_TRGO_UPDATE（tim.c），触发频率正好是 1 kHz。
        建议：表面肌电信号（sEMG）有效频带一般在 20~500 Hz，1 kHz 刚好在奈奎斯特采样下限。如果希望波形更细腻，后续可把 Period 改为 500-1（即 2 kHz）。
    ADC1 + DMA1：
        通道 PA4 (ADC1_INP18)，16-bit 分辨率，外部触发 TIM2_TRGO 上升沿，DMA1_Stream0 循环模式、半字对齐（adc.c）。
        ADC 时钟源 CLKP = 25 MHz，经 ADC_CLOCK_ASYNC_DIV2 后为 12.5 MHz，采样时间 64.5 周期，单次转换约 5.84 µs，远快于 1 ms 的采样间隔，且较高的采样时间对肌电放大器输出更友好。

引脚：
    肌电放大器 GND 需与开发板 GND 相连
    PA4 - ADC1_INP18
    PA9 - USART1_TX
    PA10 - USART1_RX
    PA13 - SWDIO
    PA14 - SWCLK
    PD1-FDCAN1_TX
    PD0-FDCAN1_RX

USB 转 CAN 的 CAN_H（或标 H）连 电机的 CAN_H（或标 H）【黄线】
USB 转 CAN 的 CAN_L（或标 L）连 电机的 CAN_L（或标 L）【白线】
USB 转 CAN 的 GND（若有且非隔离）连电机通信口的 GND

电机：
    顺时针为正
    转矩闭环控制值iqContro int16_t,单位为0.01A/LSB
    速度闭环控制值speedControl int32_t,单位0.01dps/LSB；maxTorque uint8_t,1%*额定电流/LSB
    位置闭环angleControl int32_t,单位0.01degree/LSB；maxSpeed uint16_t,1dps/LSB