# foc-single — 单路 FOC 电机驱动板固件

[English](README.md) | 中文

STM32G473RCT6 + DRV8323 单路无刷电机 FOC 驱动器固件。目标：**接近商用级、且通用**——不绑定任何电机，换电机后一键 `learn` 自学习（电流零点 / 霍尔映射 / R,L / 电流环增益）即可运行。

**作者**: DaliangAuto
仓库: [github.com/DaliangAuto/foc-single](https://github.com/DaliangAuto/foc-single)

| 项 | 值 |
|---|---|
| MCU / 栅驱 | STM32G473RCT6 @170MHz / DRV8323(SPI) |
| 换相 | 霍尔(TIM4 捕获 + 角度观测器外推)，20kHz 电流环(ADC1 注入 ISR) |
| 指令源 | 板上电位器 / 模拟油门 / PWM 油门 / CAN(运行模式切换) |
| 调试 | USART1 CLI over USB-CH340(115200，非阻塞)+ 板载 20kHz scope |
| 标定存储 | Flash 末页 0x0803F800(CRC，persist blob) |

## 购买

- 中国大陆（淘宝）：<https://item.taobao.com/item.htm?ft=t&id=1066132384249>
- 国际地区：<https://shop.daliangauto.com/>

## 快速上手

**构建**（用 STM32CubeIDE 打开本工程直接 Build；或命令行，工具链 STM32CubeIDE 1.19.0）：
```powershell
# make 与 arm-none-eabi-gcc 位于 C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\ 下
#   ...externaltools.make...\tools\bin  与  ...gnu-tools-for-stm32...\tools\bin (加入 PATH)
cd Debug ; make -j8 all        # 期望 0 error（Debug 目录由 CubeIDE 生成）
```

**烧录并运行**（ST-LINK SWD）：
```powershell
STM32_Programmer_CLI -c port=SWD mode=UR -w Debug\FOC_single.elf -v --start
# 必须带 --start(否则 CPU halt 串口无响应)；烧后 ~900ms 再开串口
```

**CLI**（COM 口；打开务必 DTR/RTS=false，防 CH340 一键下载拉进 DFU）：用 115200 打开 USART1(USB-CH340)，发送 `ver` / `help` 查看命令。

**换电机首次使用**：接好三相 + 霍尔 → `learn`（轴保持自由）→ 完成自动保存 → `cl 1000` 试转。

## 板卡规格书

单路 FOC 驱动板硬件规格（电气、接口、引脚、尺寸）：[中文](spec/FOC_Single_Spec_CN.md) · [English](spec/FOC_Single_Spec_EN.md)（PDF 见 `spec/`）。

**硬件 Rev. 2.0** 新增编码器接口（SPI 绝对 + ABZ 增量）、MOS 温度检测（NTC）、遥控输入支持 PWM/SBUS/CRSF/IBUS 四协议且 3.3V/5V 通用、外部串口升级为 5V 兼容；模拟油门由 PA6 迁至 PC3，状态 LED 迁至 PC9，用户按键迁至 PC13。

固件已按 Rev. 2.0 引脚适配，霍尔换相功能与此前一致。Rev. 2.0 **新增功能**（编码器反馈、NTC 过温保护、串行遥控协议）尚未实现。

## 仓库结构

```
App/            应用固件（分层：bsp_* 驱动层 / foc_*,protect,scope,persist,motor 核心控制层 / app_* 功能层）
Core/           CubeMX 生成（main/时钟/MX 外设 init；KeepUserCode=true）
Drivers/        STM32 HAL（生成）
spec/           板卡规格书（中英 Markdown + PDF + 尺寸图）
Debug/          make 构建目录（CubeIDE 生成，未纳入版本库）
```

## License

MIT License，见 [LICENSE](LICENSE)。使用本仓库代码请注明出处：[DaliangAuto/foc-single](https://github.com/DaliangAuto/foc-single)。
