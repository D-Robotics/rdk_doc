---
sidebar_position: 1
---

# 管脚定义与应用

```mdx-code-block
import Tabs from '@theme/Tabs';
import TabItem from '@theme/TabItem';
```

开发板上的 40PIN 功能管脚，接口定义请查看本章节。

## 硬件使用说明

- RDK 上的 40PIN，提供的 GPIO 均为 3.3V 逻辑信号，其最大耐压为 3.46V。
- RDK 上的 40PIN，其 3.3V 最大支持 800mA 输出，5V 最大支持 500mA 输出。在上述最大输出电流下，要求 RDK 的输入适配器最小支持 25W 带载能力。
- 当连接外设时，应当严格注意 40PIN 上的电源、地、信号电平的大小关系，任何过压、过流、ESD 等事件，都有可能导致 RDK 受到不可逆的损伤。
- 当使用杜邦线连接 RDK 和其他功能板卡时，应当确保 RDK 产品处于下电关机状态。

## 管脚复用关系配置

40PIN 的管脚会按照本章节所示，默认使能 UART、SPI、I2C、I2S 等专用功能，如需将特定管脚配置成 GPIO 功能，需要通过 `srpi-config` 配置工具进行配置。

注意，`srpi-config` 程序需要在**全屏命令行窗口**中运行，方法如下：

```bash
sudo srpi-config
```


![image-20220511173307239](https://rdk-doc.oss-cn-beijing.aliyuncs.com/doc/img/03_Basic_Application/01_40pin_user_sample/image/40pin_user_sample/image-20220511173307239.png)

选择 `3 Interface Options` -> `I3 Peripheral bus config` 进到如下总线配置界面

![image-20240817195940261](https://rdk-doc.oss-cn-beijing.aliyuncs.com/doc/img/03_Basic_Application/01_40pin_user_sample/image/40pin_user_sample/image-20240817195940261.png)



在 RDK X5 中，部分接口存在 复用关系。

同一组复用功能中，只有 开启其中一项功能时才会生效。

当所有复用功能都 关闭 时，接口才会表现为普通 GPIO 功能。

复用功能示例如下：

  | 接口功能 1 | 接口功能 2 | 
  | ---- | ---- |
  | uart3 | i2c5 |
  | i2c0 | pwm2 |
  | spi2 | pwm0 |
  | spi2 | pwm1 |
  | i2c1 | pwm3 |

`okay` 配置对应管脚为专用功能，`disabled` 关闭该管脚的专用功能，可以用作 GPIO ，配置 **重启** 后生效。

- 键盘上、下键选择功能项， 回车键开关功能
- 键盘左、右键选择  Select 和 Exit ，回车键确认



## 40PIN 管脚定义{#40pin_define}

开发板提供 40PIN 标准接口，方便用户进行外围扩展，其中数字 IO 采用 3.3V 电平设计。40PIN 接口定义如下：

<Tabs groupId="rdk-type">
<TabItem value="x3" label="RDK X3">

![image-20220828203147852](https://rdk-doc.oss-cn-beijing.aliyuncs.com/doc/img/03_Basic_Application/01_40pin_user_sample/image/40pin_user_sample/image-20220828203147852.png)

开发板 40PIN 接口位置提供了丝印网表，方便用户对照操作，PIN1、PIN40 位置如下：
![image-20220828203207798](https://rdk-doc.oss-cn-beijing.aliyuncs.com/doc/img/03_Basic_Application/01_40pin_user_sample/image/40pin_user_sample/image-20220828203207798.png)

</TabItem>

<TabItem value="x3md" label="RDK X3 Module">

![image-20230510155124570](https://rdk-doc.oss-cn-beijing.aliyuncs.com/doc/img/07_Advanced_development/01_hardware_development/rdk_x3_module/image/rdk_x3_module/image-20230510155124570.png)

</TabItem>

<TabItem value="ultra" label="RDK Ultra">

![image-20230510155124570](https://rdk-doc.oss-cn-beijing.aliyuncs.com/doc/img/03_Basic_Application/01_40pin_user_sample/image/40pin_user_sample/image-20230830194924570.png)

</TabItem>

<TabItem value="rdkx5&x5md" label="RDK X5 & RDK X5 Module">

![image-20241217-202319](https://rdk-doc.oss-cn-beijing.aliyuncs.com/doc/img/03_Basic_Application/01_40pin_user_sample/image/40pin_user_sample/image-20241217-202319.png)

</TabItem>

</Tabs>

## GPIO 读写操作示例

Video: https://www.bilibili.com/video/BV1rm4y1E73q/?p=16

开发板 `/app/40pin_samples/` 目录下，预置了多种 40PIN 管脚的功能测试代码，包括 gpio 的输入/输出测试、PWM、I2C、SPI、UART 等测试。所有测试程序均使用 python 语言编写，详细信息可以查阅本章节其他模块。

以 `/app/40pin_samples/button_led.py` 为例，该程序配置 `37` 号管脚为输入，配置 `31` 号管脚配置为输出，并根据 `37` 号管脚的输入状态来控制 `31` 号管脚的输出状态。

### 环境准备
使用杜邦线连接 `37` 号管脚到 3.3v or GND，以控制其高低电平。

### 运行方式


执行 `button_led.py` 程序，以启动 GPIO 读写程序

  ```bash
  sunrise@ubuntu:~$ cd /app/40pin_samples/
  sunrise@ubuntu:/app/40pin_samples$ sudo python3 ./button_led.py
  

## 预期效果
通过控制`37`号管脚的高低电平，可以改变 `31`号管脚的输出电平值。

  ```bash
  sunrise@ubuntu:/app/40pin_samples$ sudo python3 ./button_led.py
  Starting demo now! Press CTRL+C to exit
  Outputting 0 to Pin 31
  Outputting 1 to Pin 31
  Outputting 0 to Pin 31
  ```




