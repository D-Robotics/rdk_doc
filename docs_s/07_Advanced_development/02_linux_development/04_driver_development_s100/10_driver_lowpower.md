---
sidebar_position: 10
---

# 低功耗模式调试指南

## S100 芯片电源域 {#s100芯片电源域}
S100 内部有 AON、MCU 和 Main 域三个电源域。其中 AON 为非下电状态需要一直供电的电源域，MCU 电源域用于给 Hsm 和 MCU 及其内部 IP 供电，Main 域给其他部分供电。

## S100 电源状态列表 {#s100电源状态列表}
S100 目前实现了 Off，MCU only，Working，Deep sleep 和 Light sleep 五种电源状态，详细说明如下：

| 电源状态    |       描述                             |  AON  |  MCU  |  Main  |  DDR 颗粒  |
| --------   | ---------------------------------------| ----  | ----- | -----  | ---------- |
| Off        | 芯片完全下电                            | Off   |   Off |   Off  |   Off      |
| MCU only   | MCU Rcore 正常工作                       | On   |   On   |   Off  |   Off      |
| Deep sleep | 只有 AON 工作，可被唤醒                    | On   |   Off  |   Off  |   自刷新    |
| Working    | 正常工作模式                            | On    |   On  |   On   |   On    |
| Light sleep | MCU 正常工作，Main 仅 DDR 颗粒供电维持自刷新  | On   |   On   |   Off  |   自刷新    |


## 休眠唤醒

**注意：以下介绍的唤醒源的 API 及命令，Light sleep 模式下的唤醒 API 及命令，只能在 MCU0 内调用**

### 设置休眠模式
休眠模式默认为 Deep sleep 模式

#### 显示当前支持的休眠模式
```Shell
root@ubuntu:~# cat /sys/devices/platform/suspend-mode/suspend_mode/suspend_mode
light deep
```

当前支持的休眠模式有 deep 和 light，默认是 deep

#### 显示当前的休眠模式
```Shell
root@ubuntu:~# cat /sys/devices/platform/suspend-mode/suspend_mode/current_suspend_mode
deep
```

#### 切换休眠模式
```Shell
root@ubuntu:~# cat /sys/devices/platform/suspend-mode/suspend_mode/current_suspend_mode
deep
root@ubuntu:~# echo light > /sys/devices/platform/suspend-mode/suspend_mode/suspend_mode
root@ubuntu:~# cat /sys/devices/platform/suspend-mode/suspend_mode/current_suspend_mode
light
```

### 设置唤醒源

唤醒源默认是 RTC，时间为 15 秒

#### 通过 MCU 命令设置唤醒源 {#通过mcu命令设置唤醒源}

```Shell
D-Robotics:/$ wakeupsource
[01504.149120 0]WakeupSource Usage:
[01504.149349 0]    WakeupSource rtc <time(seconds)>
[01504.149935 0]    WakeupSource can
[01504.150347 0]    WakeupSource gpio <gpio_index> <type> <level>
[01504.151093 0]        type:  0:level other:edge
[01504.151628 0]        level: 0:low   other:high
```
目前仅支持设置 RTC 和 GPIO 作为唤醒源，以下是使用示例：

- 设置 RTC 作为唤醒源，时间是 60 秒
```Shell
D-Robotics:/$ wakeupsource rtc 60
[01620.452562 0]rtc init alarm time 60.
Return: 0, 0x00000000
```

- 设置 GPIO 为唤醒源，AON GPIO 11，低电平有效
```Shell
D-Robotics:/$ wakeupsource gpio 11 0 0
[01680.254419 0]set gpio wakeup source with index 11 type 0 level 0.
Return: 0, 0x00000000
```

#### 通过 MCU API 设置唤醒源 {#通过mcu-api设置唤醒源}

##### RTC 唤醒时间设置 {#rtc唤醒时间设置}

**SysPower_RtcWakeupSet**

| 属性 | 描述 |
| ----- | ----- |
| Name | SysPower_RtcWakeupSet |
| Syntax | Std_ReturnType SysPower_RtcWakeupSet (uint32 WakeupTime) |
| Sync/Async | Synchronous |
| Reentrancy | No Reentrant |
| Parameters (in) | WakeupTime: time of rtc alarm (s) |
| Parameters (inout) | None |
| Parameters (out) | None |
| Return value | Std_ReturnType |
| Description | Set rtc wakeup time |
| Available via | as extern function |

**RTC 唤醒时间设置后，从 MCU 实际开始做休眠动作才会计时；即 SysPower_Suspend 调用后，core0 进入休眠再开始计时**

##### GPIO 唤醒源设置 {#gpio唤醒源设置}

**SysPower_GpioWakeupSet**

| 属性 | 描述 |
| ----- | ----- |
| Name | SysPower_GpioWakeupSet |
| Syntax | Std_ReturnType SysPower_GpioWakeupSet (uint32 GpioIdx, uint32 Type, uint32 Polarity) |
| Sync/Async | Synchronous |
| Reentrancy | No Reentrant |
| Parameters (in) | GpioIdx: index of aon gpio; Type: 0:level other:edge; Polarity: 0:low other:high |
| Parameters (inout) | None |
| Parameters (out) | None |
| Return value | Std_ReturnType |
| Description | Set gpio wakeup source |
| Available via | as extern function |

##### GPIO Index 定义 {#gpio-index定义}
```Shell
0：CAN0_RX/(GPIO0)
1：CAN1_RX/(GPIO1)
2：CAN2_RX/(GPIO2)
3：CAN3_RX/(GPIO3)
4：CAN4_RX/(GPIO4)
5：CAN5_RX/(GPIO5)
6：CAN6_RX/(GPIO6)
7：CAN7_RX/(GPIO7)
8：CAN8_RX/(GPIO8)
9：CAN9_RX/(GPIO9)
10：LIN1_RXD/GPIO(10)
11：LIN2_RXD/GPIO(11)
```

**可以单独设置 RTC 为唤醒源，不能单独设置 GPIO 为唤醒源。设置 GPIO 为唤醒源时必须同时设置 RTC 作为唤醒源**

### 休眠命令

- 通过按键（Sleep 按键）休眠（短按）
- Acore 输入 `systemctl suspend`

### 唤醒命令

- Deep sleep 模式下，RTC 作为唤醒源时可以自动唤醒

- Deep sleep 模式下，设置 GPIO 作为唤醒源，休眠之后短按按键（Sleep 按键）可以唤醒

- Light sleep 模式下，只能通过在 MCU 执行命令或者调用 API 接口唤醒

#### Light sleep 模式唤醒命令 {#light-sleep模式唤醒命令}
```Shell
D-Robotics:/$ wakefromll
D-Robotics:/$ [0544.238961 0] main on start
...
```

#### Light sleep 模式唤醒接口 {#light-sleep模式唤醒接口}

**Pmu_PerformMainDomainOn**

| 属性 | 描述 |
| ----- | ----- |
| Name | Pmu_PerformMainDomainOn |
| Syntax | Std_ReturnType Pmu_PerformMainDomainOn (void) |
| Sync/Async | Synchronous |
| Reentrancy | No Reentrant |
| Parameters (in) | None |
| Parameters (inout) | None |
| Parameters (out) | None |
| Return value | Std_ReturnType |
| Description | main domain power on or resume, and main domain periperals |
| Available via | Pmu.h |

以上休眠唤醒 API 调用 sample 在 ```Service/Cmd_Utility/power_sample_cmd/src/PowerControl.c```
