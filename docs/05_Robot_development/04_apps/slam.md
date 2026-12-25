---
sidebar_position: 1
---

# 5.4.1 SLAM 建图 {#541-slam建图}

```mdx-code-block
import Tabs from '@theme/Tabs';
import TabItem from '@theme/TabItem';
```

## 功能介绍

SLAM 指即时定位与地图构建（Simultaneous Localization and Mapping，简称 SLAM）。
本章节使用 ROS2 的 SLAM-Toolbox 作为建图算法，在 Gazebo 中控制小车行驶建立地图，并通过 Rviz2 观察建图效果。
其中 SLAM-Toolbox 运行在 RDK 上，Gazebo 和 Rviz2 运行在与 RDK 同一网段的 PC 上。

## 支持平台

| 平台    | 运行方式     |
| ------- | ------------ |
| RDK X3, RDK X3 Module, | Ubuntu 20.04 (Foxy), Ubuntu 22.04 (Humble) |
| RDK X5, RDK X5 Module | Ubuntu 22.04 (Humble) |
| RDK S100, RDK S100P | Ubuntu 22.04 (Humble) |
| RDK Ultra | Ubuntu 20.04 (Foxy) |

## 准备工作

### RDK 平台 {#rdk平台}

1. RDK 已烧录好 Ubuntu 20.04/Ubuntu 22.04 系统镜像。

2. RDK 已成功安装TogetheROS.Bot。

3. tros.b成功安装后，安装 SLAM-Toolbox

 <Tabs groupId="tros-distro">
 <TabItem value="foxy" label="Foxy">

    ```bash
    sudo apt-get install ros-foxy-slam-toolbox
    ```

 </TabItem>
 <TabItem value="humble" label="Humble">

    ```bash
    sudo apt-get install ros-humble-slam-toolbox
    ```

 </TabItem>
 </Tabs>

:::info
 如果安装失败，并且报错如下：

 ```bash
   The following packages have unmet dependencies:
    ros-foxy-slam-toolbox : Depends: ros-foxy-nav2-map-server but it is not going to be installed
   E: Unable to correct problems, you have held broken packages.
 ```

 请执行以下命令后再安装：
 
   apt update

   sudo apt install libwebp6=0.6.1-2ubuntu0.20.04.3
:::

:::caution **注意**
**如果 `sudo apt update` 命令执行失败或报错，请查看 [常见问题](/docs/08_FAQ/01_hardware_and_system.md) 章节的 `Q10: apt update 命令执行失败或报错如何处理？` 解决。**
:::

4. 和 RDK 在同一网段的 PC，PC 已安装 Ubuntu 20.04/Ubuntu 22.04 系统、ROS2 桌面版和仿真环境 Gazebo，数据可视化工具 Rviz2。

 <Tabs groupId="tros-distro">
 <TabItem value="foxy" label="Foxy">

   - Ubuntu 20.04 系统和 [ROS2 Foxy 桌面版](https://docs.ros.org/en/foxy/Installation/Ubuntu-Install-Debians.html)
   - PC 的 ROS2 安装成功后安装 Gazebo 和 Turtlebot3 相关的功能包，安装方法为：

    ```bash
    sudo apt-get install ros-foxy-gazebo-*
    sudo apt install ros-foxy-turtlebot3
    sudo apt install ros-foxy-turtlebot3-bringup
    sudo apt install ros-foxy-turtlebot3-simulations
    sudo apt install ros-foxy-teleop-twist-keyboard
    ```

 </TabItem>
 <TabItem value="humble" label="Humble">

   - Ubuntu 22.04 系统和 [ROS2 Humble 桌面版](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)
   - PC 的 ROS2 安装成功后安装 Gazebo 和 Turtlebot3 相关的功能包，安装方法为：

    ```bash
    sudo apt-get install ros-humble-gazebo-*
    sudo apt install ros-humble-turtlebot3
    sudo apt install ros-humble-turtlebot3-bringup
    sudo apt install ros-humble-turtlebot3-simulations
    sudo apt install ros-humble-teleop-twist-keyboard
    ```

 </TabItem>
 </Tabs>

## 使用介绍

### RDK 平台 {#rdk平台-1}

本小节介绍如何使用 RDK 运行 SLAM 算法，并使用 PC 观察建图效果。

PC 端启动仿真环境：

<Tabs groupId="tros-distro">
<TabItem value="foxy" label="Foxy">

```shell
source /opt/ros/foxy/setup.bash
```

</TabItem>
<TabItem value="humble" label="Humble">

```shell
source /opt/ros/humble/setup.bash
```

</TabItem>
</Tabs>

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

:::info
 如果启动失败，并且报错 `[ERROR] [gzclient-2]: process has died`，请执行命令 `source /usr/share/gazebo/setup.sh` 后再启动。
:::

仿真环境如下图所示：
![](https://rdk-doc.oss-cn-beijing.aliyuncs.com/doc/img/05_Robot_development/04_apps/image/slam/gazebo.jpg)

PC 端开启另外一个控制台，启动 Rviz2 用于观察建图效果：

<Tabs groupId="tros-distro">
<TabItem value="foxy" label="Foxy">

```shell
source /opt/ros/foxy/setup.bash
```

</TabItem>
<TabItem value="humble" label="Humble">

```shell
source /opt/ros/humble/setup.bash
```

</TabItem>
</Tabs>

```bash
ros2 launch turtlebot3_bringup rviz2.launch.py
```

打开 Rviz2 后，需要添加“map”可视化选项，用于展示建立的地图，步骤如下所示：
![](https://rdk-doc.oss-cn-beijing.aliyuncs.com/doc/img/05_Robot_development/04_apps/image/slam/rvizsetting.jpg)

RDK 板端运行 SLAM-Toolbox：

<Tabs groupId="tros-distro">
<TabItem value="foxy" label="Foxy">

```bash
# 配置tros.b环境
source /opt/tros/setup.bash
```

</TabItem>

<TabItem value="humble" label="Humble">

```bash
# 配置tros.b环境
source /opt/tros/humble/setup.bash
```

</TabItem>

</Tabs>

```bash
#启动SLAM launch文件
ros2 launch slam_toolbox online_sync_launch.py
```

PC 端开启另外一个控制台，PC 端启动控制工具，通过键盘控制小车运动，控制方法见控制台打印的 log，在此不再赘述：

<Tabs groupId="tros-distro">
<TabItem value="foxy" label="Foxy">

```shell
source /opt/ros/foxy/setup.bash
```

</TabItem>
<TabItem value="humble" label="Humble">

```shell
source /opt/ros/humble/setup.bash
```

</TabItem>
</Tabs>

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

控制小车行驶，随着小车雷达探测到更多的环境信息，SLAM 算法也建立起环境地图，可以在 Rviz2 上观察到建图效果。
![](https://rdk-doc.oss-cn-beijing.aliyuncs.com/doc/img/06_Application_case/amr/map.jpg)

## 结果分析

在 RDK 板端运行终端输出如下信息：

```text
[INFO] [launch]: All log files can be found below /root/.ros/log/2022-06-10-06-40-34-204213-ubuntu-5390
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [sync_slam_toolbox_node-1]: process started with pid [5392]
[sync_slam_toolbox_node-1] [INFO] [1654843239.403931058] [slam_toolbox]: Node using stack size 40000000
[sync_slam_toolbox_node-1] [INFO] [1654843240.092340814] [slam_toolbox]: Using solver plugin solver_plugins::CeresSolver
[sync_slam_toolbox_node-1] [INFO] [1654843240.096554433] [slam_toolbox]: CeresSolver: Using SCHUR_JACOBI preconditioner.
[sync_slam_toolbox_node-1] Info: clipped range threshold to be within minimum and maximum range!
[sync_slam_toolbox_node-1] [WARN] [1654843589.431524393] [slam_toolbox]: maximum laser range setting (20.0 m) exceeds the capabilities of the used Lidar (3.5 m)
[sync_slam_toolbox_node-1] Registering sensor: [Custom Described Lidar]
```
