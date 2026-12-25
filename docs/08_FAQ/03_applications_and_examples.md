---
sidebar_position: 3
---

# 8.3 应用开发、编译与示例

本节主要解答与在 RDK 平台上安装/使用第三方库、编译应用程序、运行官方示例以及相关问题。

如需交叉编译部署，请参考 [交叉编译环境部署](https://developer.d-robotics.cc/forumDetail/112555549341653662)

## Q1: 第三方库在 RDK 上的安装/交叉编译和使用方法是怎样的？ {#q1-第三方库在rdk上的安装交叉编译和使用方法是怎样的}
**A:**
* **板端直接安装：** 如果第三方库提供了适用于 ARM 架构的预编译包（例如 `.deb` 文件），或者可以通过包管理器（如 `apt`）直接安装，那么可以在 RDK 板卡上直接进行安装。对于 Python 库，如果 Pypi 上有对应的 arm64 wheels 包，也可以直接 `pip install`。
* **交叉编译：** 如果第三方库需要从源码编译，推荐在 PC 开发主机上进行交叉编译，然后将编译产物部署到 RDK 板卡上。
    * **环境部署：** 详细的交叉编译环境搭建步骤，请参考 D-Robotics 开发者社区的教程：[交叉编译环境部署](https://developer.d-robotics.cc/forumDetail/112555549341653662)
    * **编译步骤：** 通常需要配置 CMake Toolchain 文件，指定交叉编译器、目标系统 Sysroot 等。

## Q2: 在编译大型程序（如 C++项目、ROS 功能包）的过程中，如果系统提示编译进程被“kill”或出现内存不足相关的错误日志，应该如何解决？ {#q2-在编译大型程序如c项目ros功能包的过程中如果系统提示编译进程被kill或出现内存不足相关的错误日志应该如何解决}
**A:** 编译大型项目时，如果物理内存不足，Linux 系统的 OOM (Out Of Memory) killer 机制可能会杀死消耗内存最多的进程（通常是编译器进程如 `cc1plus`、`ld` 等），导致编译失败。
**解决方法：** 增加系统的交换空间 (Swap)。Swap 是硬盘上的一块区域，当物理内存不足时，系统可以将部分不常用的内存数据暂时存放到 Swap 中，从而释放物理内存供当前任务使用。虽然 Swap 比物理内存慢，但可以有效防止因瞬时内存不足导致的编译失败。

**增加 Swap 空间的步骤示例 (创建一个 1GB 的 Swap 文件)：**
```bash
# 1. （可选）创建一个目录用于存放Swap文件，或者直接在根目录创建
sudo mkdir -p /swapfile_custom_dir 
cd /swapfile_custom_dir

# 2. 使用dd命令创建一个指定大小的空文件 (bs=1M表示块大小为1MB, count=1024表示1024个块，即1GB)
sudo dd if=/dev/zero of=swap bs=1M count=1024 

# 3. 设置正确的文件权限 (只有root用户可读写)
sudo chmod 0600 swap 

# 4. 将该文件格式化为Swap分区
sudo mkswap -f swap 

# 5. 启用Swap分区
sudo swapon swap 

# 6. 验证Swap空间是否已启用 (会显示Swap总量和已用量)
free -h
swapon --show
```

**使其开机自动挂载 (可选但推荐)：**
编辑 `/etc/fstab` 文件，在末尾添加一行（假设您的 swap 文件路径是 `/swapfile_custom_dir/swap`）：
```bash
/swapfile_custom_dir/swap none swap sw 0 0
```

**参考教程：** [Swap 使用教程](https://developer.d-robotics.cc/forumDetail/98129467158916281)

## Q3: 如何运行 GC4633 MIPI 摄像头的示例程序？ {#q3-如何运行gc4633-mipi摄像头的示例程序}
**A:** 地瓜机器人官方通常会提供基于常见 MIPI 摄像头（如 F37、GC4663）的 AI 算法示例（例如 FCOS 目标检测）。这些示例一般会自动检测连接的摄像头型号并进行算法推理。

**运行步骤示例 (以 `/app/ai_inference/03_mipi_camera_sample` 为例)：**
1.  确保 GC4663（或其他兼容的 MIPI 摄像头）已正确连接到 RDK 板卡的 MIPI CSI 接口，并且板卡已上电。
2.  通过 SSH 或串口登录到板卡系统。
3.  进入示例程序所在的目录：
    ```bash
    cd /app/ai_inference/03_mipi_camera_sample 
    # 注意：具体路径可能因RDK系统版本和镜像内容而略有不同。
    ```
4.  使用 `sudo` 权限运行 Python 示例脚本：
    ```bash
    sudo python3 mipi_camera.py
    ```
5.  如果示例设计为通过 HDMI 输出，请确保 RDK 板卡的 HDMI 接口已连接到显示器。运行后，您应该能在显示器上看到摄像头捕捉的实时画面以及 AI 算法处理后的结果（例如检测框、分类标签等）。

## Q4: 使用 `rqt_image_view` 查看 RDK 通过 ROS 发布的 RGB888 RAW 图像时，感觉非常卡顿，甚至无法接收图像，是什么原因？ {#q4-使用rqt_image_view查看rdk通过ros发布的rgb888-raw图像时感觉非常卡顿甚至无法接收图像是什么原因}
**A:** 这个问题通常与 ROS2 中间件 DDS 的配置以及网络传输效率有关，特别是当传输未压缩的大尺寸原始图像数据时。
* **原因分析：**
    * 默认的 FastDDS 在 UDP 协议层可能没有实现有效的 MTU（最大传输单元）分片。当发布的图像数据包大小超过网络路径上的 MTU 时，IP 层会进行分片。
    * 大量的 IP 分片对许多常见的路由器、交换机或网卡来说处理负担较重，可能导致无法有效缓冲所有分片。
    * 在 UDP 传输中，如果任何一个 IP 分片丢失，整个 UDP 包（即整个图像帧）通常就会被丢弃，或者需要等待重传（如果上层有相关机制，但 ROS 图像话题通常不保证可靠传输），这会导致严重的卡顿或图像丢失。这种情况有时被称为“IP fragmentation attack”的类似表现，即大量分片导致网络拥堵和丢包。
* **解决方法：**
    1.  **更换 DDS 实现：** 尝试将 ROS2 的 RMW (ROS Middleware) 实现从默认的 `rmw_fastrtps_cpp` 切换到 `rmw_cyclonedds_cpp`。CycloneDDS 在处理大数据包和网络分片方面有时表现更优。
        在终端执行以下命令来切换 DDS（仅对当前终端会话有效，或可加入到 `.bashrc`）：
        ```bash
        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
        ```
        然后重新启动您的 ROS 节点。
    2.  **降低传输数据量：**
        * **发送压缩格式图像：** 考虑在 RDK 板卡端将原始图像（如 RGB888）压缩为 JPEG 或 PNG 等格式后再通过 ROS 话题发布。这会显著减小每帧图像的数据量。您可以在 PC 端订阅压缩图像话题，并由 `rqt_image_view`（或自定义节点）进行解压显示。
        * **降低分辨率或帧率：** 如果应用允许，适当降低发布图像的分辨率或帧率也能有效减少网络负担。

## Q5: 地瓜机器人提供的 Linux 镜像（特指经过最小裁剪的系统，非完整 Ubuntu Desktop/Server）是否支持在板卡端直接进行编译操作？ {#q5-地瓜机器人提供的linux镜像特指经过最小裁剪的系统非完整ubuntu-desktopserver是否支持在板卡端直接进行编译操作}
**A:** 地瓜机器人为 RDK 提供的部分 Linux 镜像，特别是那些为嵌入式部署而经过最小化裁剪的 rootfs（根文件系统），可能**不包含**完整的编译工具链（如 GCC, G++, make, CMake 等）和开发所需的头文件、库文件。
* **结论：** 这类最小化 Linux 镜像通常**无法支持或不适合**在板卡端直接进行复杂的源码编译工作。
* **推荐做法：** 对于需要在 RDK 上运行的应用程序，推荐采用**交叉编译**的方式。即在 PC 开发主机（如 Ubuntu PC）上配置好针对 RDK 目标平台的交叉编译环境，在 PC 上完成编译后，再将生成的可执行文件和相关依赖部署到 RDK 板卡上运行。

## Q6: 在地瓜机器人提供的最小化 Linux 镜像上如何运行官方手册中提供的示例（这些示例通常以 Ubuntu 系统环境为例）？ {#q6-在地瓜机器人提供的最小化linux镜像上如何运行官方手册中提供的示例这些示例通常以ubuntu系统环境为例}
**A:** 官方手册中的示例（尤其是 TROS/ROS 相关的示例）通常是在功能更完整的 Ubuntu 系统环境下演示的。要在最小化的 Linux 镜像（可能没有预装 Python 解释器或完整的 ROS 环境）上运行这些示例（特别是 C++编写的 ROS 节点），需要做一些调整：

* **Ubuntu 系统与 Linux 镜像启动示例的差异：**
    * **环境配置：**
        * **Ubuntu 系统：** 通常使用 `source /opt/tros/setup.bash` (或对应 ROS 版本的setup.bash) 来配置 TROS/ROS 环境，这个脚本会设置大量的环境变量（如 `PATH`, `LD_LIBRARY_PATH`, `AMENT_PREFIX_PATH` 等）。
        * **Linux 镜像：** 可能需要手动设置关键的环境变量，特别是 `LD_LIBRARY_PATH` 以确保程序能找到所需的共享库。日志路径 `ROS_LOG_DIR` 也可能需要手动指定到一个可写的位置。
    * **配置文件拷贝：** 无论哪种系统，运行示例前通常都需要将示例依赖的配置文件（如模型配置、参数文件等）从 TROS/ROS 安装路径下拷贝到当前工作目录或指定路径。
    * **启动方式：**
        * **Ubuntu 系统：** 常使用 `ros2 run <package_name> <executable_name>` 或 `ros2 launch <package_name> <launch_file_name>` 来启动节点或启动文件。
        * **Linux 镜像：** 由于可能没有完整的 `ros2` 命令行工具或 launch 系统，通常需要直接运行编译好的 C++可执行程序，并通过命令行参数的方式传递原本在 launch 文件中设置的参数。

* **将 launch 脚本内容转换为 Linux 镜像上的直接执行命令（以一个 C++的 `dnn_node_example` 为例）：**

    1.  **分析 Ubuntu 上的启动命令：**
        ```bash
        # Ubuntu: 配置tros.b环境
        source /opt/tros/setup.bash

        # Ubuntu: 从tros.b的安装路径中拷贝出运行示例需要的配置文件。config中为example使用的模型，回灌使用的本地图片
        cp -r /opt/tros/${TROS_DISTRO}/lib/dnn_node_example/config/ .

        # Ubuntu: 使用本地jpg格式图片进行回灌预测，并存储渲染后的图片
        ros2 launch dnn_node_example dnn_node_example_feedback.launch.py
        ```

    2.  **找到 launch 脚本并分析其内容：**
        * **查找 launch 脚本路径：**
            ```bash
            # find /opt/tros/ -name dnn_node_example_feedback.launch.py
            /opt/tros/share/dnn_node_example/launch/dnn_node_example_feedback.launch.py
            ```
        * **查看 launch 脚本内容 (Python launch file)：**
            ```python
            # dnn_node_example_feedback.launch.py (主要内容节选)
            def generate_launch_description():
                config_file_launch_arg = DeclareLaunchArgument(
                    "dnn_example_config_file", default_value=TextSubstitution(text="config/fcosworkconfig.json")
                )

                img_file_launch_arg = DeclareLaunchArgument(
                    "dnn_example_image", default_value=TextSubstitution(text="config/test.jpg")
                )

                # 拷贝config中文件
                dnn_node_example_path = os.path.join(
                    get_package_prefix('dnn_node_example'),
                    "lib/dnn_node_example")
                # print("dnn_node_example_path is ", dnn_node_example_path) # 这行通常在launch中不直接打印
                # cp_cmd = "cp -r " + dnn_node_example_path + "/config ."
                # print("cp_cmd is ", cp_cmd) # 这行通常在launch中不直接打印
                # os.system(cp_cmd) # launch文件通常不直接执行shell命令拷贝，而是依赖ament_cmake的install规则

                return LaunchDescription([
                    config_file_launch_arg,
                    img_file_launch_arg,
                    Node(
                        package='dnn_node_example',
                        executable='example', # 可执行文件名
                        output='screen',
                        parameters=[         # 传递给可执行程序的参数
                            {"feed_type": 0},
                            {"config_file": LaunchConfiguration('dnn_example_config_file')}, 
                            {"image": LaunchConfiguration('dnn_example_image')},            
                            {"image_type": 0},
                            {"dump_render_img": 1}
                        ],
                        arguments=['--ros-args', '--log-level', 'info']
                    )
                ])
            ```
        从 launch 脚本中，我们可以知道它启动了 `dnn_node_example` 包中的名为 `example` 的可执行文件，并传递了一系列参数。

    3.  **找到可执行程序路径：**
        在 TROS 安装路径下查找该可执行文件：
        ```bash
        # find /opt/tros/ -name example -executable -type f 
        # (更精确的查找方式可能是基于package名)
        # 通常位于 /opt/tros/${TROS_DISTRO}/lib/<package_name>/<executable_name>
        # 示例路径: /opt/tros/humble/lib/dnn_node_example/example 
        ```
        (假设 `TROS_DISTRO` 环境变量在 Linux 镜像上未设置，您需要知道实际的发行版名称，如 `humble` 或 `foxy`)

    4.  **在 Linux 镜像上构造启动命令：**
        * **配置环境：**
            ```bash
            # 假设TROS库文件位于/opt/tros/humble/lib (具体路径需确认)
            export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:/opt/tros/humble/lib/ 
            # 指定一个可写的日志目录
            export ROS_LOG_DIR=/userdata/  # 或者 /tmp/roslogs/
            mkdir -p $ROS_LOG_DIR
            ```
        * **拷贝配置文件：** (与 Ubuntu 上类似)
            ```bash
            # 例如，对于humble版本:
            cp -r /opt/tros/humble/lib/dnn_node_example/config/ .
            ```
        * **直接运行可执行程序并传递参数：**
            ROS2 节点参数通常通过 `--ros-args -p <param_name>:=<param_value>` 的形式传递。
            ```bash
            /opt/tros/humble/lib/dnn_node_example/example \
                --ros-args \
                -p feed_type:=0 \
                -p config_file:="config/fcosworkconfig.json" \
                -p image:="config/test.jpg" \
                -p image_type:=0 \
                -p dump_render_img:=1 \
                --log-level info
            ```

    * **完整的 Linux 镜像上运行示例脚本可能如下：**
        ```bash
        #!/bin/bash

        # 1. 配置环境
        # 根据实际TROS版本和安装路径调整
        TROS_DISTRO_NAME="humble" # 或者 "foxy" 等
        TROS_INSTALL_LIB_DIR="/opt/tros/${TROS_DISTRO_NAME}/lib"
        export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:${TROS_INSTALL_LIB_DIR}
        # 如果有其他依赖的库路径，也需要加入
        # export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:${TROS_INSTALL_LIB_DIR}/aarch64-linux-gnu # 示例

        export ROS_LOG_DIR=/userdata/ros_logs_$(date +%s)
        mkdir -p $ROS_LOG_DIR
        echo "ROS logs will be stored in $ROS_LOG_DIR"

        # 2. 准备工作目录和配置文件
        WORK_DIR="/tmp/dnn_example_run_$(date +%s)" # 使用时间戳避免冲突
        mkdir -p $WORK_DIR
        cd $WORK_DIR
        echo "Working directory: $(pwd)"

        CONFIG_SOURCE_DIR="${TROS_INSTALL_LIB_DIR}/dnn_node_example/config"
        if [ -d "$CONFIG_SOURCE_DIR" ]; then
            echo "Copying config files from $CONFIG_SOURCE_DIR to $(pwd)/config"
            mkdir -p config
            cp -r $CONFIG_SOURCE_DIR/* ./config/
        else
            echo "Error: Config source directory $CONFIG_SOURCE_DIR not found."
            exit 1
        fi

        # 3. 运行可执行程序
        EXECUTABLE_PATH="${TROS_INSTALL_LIB_DIR}/dnn_node_example/example"
        if [ ! -f "$EXECUTABLE_PATH" ]; then
            echo "Error: Executable $EXECUTABLE_PATH not found."
            exit 1
        fi

        echo "Starting DNN example..."
        $EXECUTABLE_PATH \
            --ros-args \
            -p feed_type:=0 \
            -p config_file:="config/fcosworkconfig.json" \
            -p image:="config/test.jpg" \
            -p image_type:=0 \
            -p dump_render_img:=1 \
            --log-level info

        echo "DNN example finished. Check $WORK_DIR for output and $ROS_LOG_DIR for logs."
        ```

    :::tip
    * 除了使用环境变量 `ROS_LOG_DIR` 设置 log 路径外，还可以通过启动参数 `--ros-args --disable-external-lib-logs` 禁止 node 输出 log 到文件，使日志直接打印到控制台。
        例如：
        ```bash
        $EXECUTABLE_PATH --ros-args --disable-external-lib-logs \
            -p feed_type:=0 -p image_type:=0 -p dump_render_img:=1 
        ```
    * 详细的 ROS2 日志说明可以参考：[ROS2 官方文档 - About Logging](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Logging.html)
    :::

## Q7: 如何快速查找 ROS/TROS 中 launch 启动脚本文件的具体路径？ {#q7-如何快速查找rostros中launch启动脚本文件的具体路径}
**A:** 当您知道一个 launch 脚本的文件名（例如 `dnn_node_example.launch.py`），但需要修改它或查看其内容时，可以在 RDK 板卡的 TROS 安装路径（通常是 `/opt/tros/`）下使用 `find` 命令来查找。

**查找示例：**
```bash
# 查找名为 dnn_node_example.launch.py 的文件
find /opt/tros/ -name dnn_node_example.launch.py
```

## Q8: 交叉编译TogetheROS.Bot (tros.b) 完整源码时速度很慢，有什么方法可以加速吗？
**A:** 完整编译tros.b的所有 package 确实需要较长时间（例如，在 8 核 CPU、32GB 内存的 PC 上可能需要 20 分钟左右）。以下是两种加速编译的方法：

1.  **使用最小化编译脚本：**
    * 地瓜机器人提供的tros.b编译脚本中，通常除了 `all_build.sh`（完整编译）之外，还会提供一个 `minimal_build.sh`（最小化编译）的选项。
    * 最小化编译通常会跳过编译算法示例（examples）和测试用例（tests）等非核心功能包，从而显著减少编译时间。
    * **使用方法：** 在您进行交叉编译配置的步骤中，将原本调用 `./robot_dev_config/all_build.sh` 的命令替换为调用 `./robot_dev_config/minimal_build.sh`。

2.  **手动忽略不需要编译的 package：**
    * Colcon（ROS2 的构建工具）支持通过在特定 package 的源码目录下放置一个名为 `COLCON_IGNORE` 的空文件来忽略该 package 的编译。
    * **步骤：**
        1.  首先，确定您不需要哪些 package。这些 package 的源码通常是在编译前通过 `.repos` 文件（例如 `robot_dev_config/ros2_release.repos`）下载到 `src/` 目录下的。
        2.  查看 `.repos` 文件，找到您想忽略的 package 的源码路径。例如，如果 `.repos` 文件中有如下配置：
            ```yaml
            ament/google_benchmark_vendor:
              type: git
              url: [https://github.com/ament/google_benchmark_vendor.git](https://github.com/ament/google_benchmark_vendor.git)
              version: 0.0.7
            ```
            这说明 `google_benchmark_vendor` 这个 package 的源码会被下载到 `src/ament/google_benchmark_vendor/` 路径下。
        3.  在该 package 的源码根目录下创建一个空的 `COLCON_IGNORE` 文件：
            ```bash
            touch src/ament/google_benchmark_vendor/COLCON_IGNORE
            ```
        4.  这样，在下次执行 `colcon build` 时，这个 package 就会被跳过。您可以对多个不需要的 package 执行此操作。

## Q9: RDK 板卡上安装了官方的tros.b之后，是否还支持安装和使用其他版本的 ROS（如 ROS1 或不同发行版的 ROS2）？ {#q9-rdk板卡上安装了官方的trosb之后是否还支持安装和使用其他版本的ros如ros1或不同发行版的ros2}
**A:** **支持。**
* 在 RDK 板卡上安装了地瓜机器人的tros.b（例如基于 ROS2 Humble）之后，您仍然可以尝试安装其他版本的 ROS，包括 ROS1（如 Noetic, Melodic）或其他 ROS2 发行版（如 Foxy, Galactic 等，如果它们支持 ARM64 架构且您能找到或自行编译安装包）。
* 不同的 ROS 版本可以共存于系统中，它们通常安装在不同的路径下（例如 ROS1 在 `/opt/ros/noetic/`，ROS2 Humble 在 `/opt/ros/humble/`，tros.b可能在 `/opt/tros/humble/`）。

    :::caution **重要注意事项**
    **一个终端会话中只能 source 一个 ROS 版本的环境！**
    * 如果您在一个终端中执行了 `source /opt/tros/humble/setup.bash` 来激活tros.b (Humble) 的环境，那么在该终端中就**不能**再 source 其他 ROS 版本（如 `source /opt/ros/foxy/setup.bash` 或 `source /opt/ros/noetic/setup.bash`）的环境，反之亦然。
    * 同时 source 多个 ROS 版本的环境会导致环境变量冲突（如 `PATH`, `LD_LIBRARY_PATH`, `PYTHONPATH`, `AMENT_PREFIX_PATH`, `ROS_PACKAGE_PATH` 等），使得 ROS 命令和程序行为错乱。
    * 如果您需要在不同的 ROS 版本间切换，请为每个版本打开独立的终端会话，并在各自的会话中 source 对应的 `setup.bash` 文件。
    :::

* **tros.b与 ROS2 Foxy/Humble的兼容性：**
    * 地瓜机器人的tros.b通常是基于某个 ROS2 LTS 版本（如 Foxy 或 Humble）进行构建和优化的，并与之保持 API 接口兼容。这意味着，如果您的tros.b是基于 Humble 的，那么您通常可以直接使用为标准 ROS2 Humble 开发的工具和库，而无需再单独安装一遍 ROS2 Humble（除非您需要标准 ROS2 Desktop 完整版中的某些特定工具，而tros.b中未包含）。

## Q10: 使用 `colcon build` 命令编译 ROS2 package 时报错 `AttributeError: module 'pyparsing' has no attribute 'operatorPrecedence'`，如何解决？ {#q10-使用colcon-build命令编译ros2-package时报错-attributeerror-module-pyparsing-has-no-attribute-operatorprecedence如何解决}
**A:** 这个错误 `AttributeError: module 'pyparsing' has no attribute 'operatorPrecedence'` 通常是由于系统中安装的 `python3-catkin-pkg`（一个用于解析 ROS package.xml文件的 Python 库）版本过低，而它依赖的 `pyparsing` 库版本与其不兼容，或者 `python3-catkin-pkg` 自身的功能不完备导致的。

**解决方法：** 尝试升级 `python3-catkin-pkg` 到 ROS 官方源提供的较新版本。

**步骤如下：**
1.  **添加 ROS 官方的 APT 软件源**（如果尚未添加）：
    这一步是为了确保能从 ROS 官方获取到最新兼容的 `python3-catkin-pkg` 版本。
    ```bash
    sudo apt update && sudo apt install curl gnupg2 lsb-release
    sudo curl -sSL [https://raw.githubusercontent.com/ros/rosdistro/master/ros.key](https://raw.githubusercontent.com/ros/rosdistro/master/ros.key) -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] [http://packages.ros.org/ros2/ubuntu](http://packages.ros.org/ros2/ubuntu) $(source /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    ```
    注意：`$(source /etc/os-release && echo $UBUNTU_CODENAME)` 会自动获取您当前 Ubuntu 系统的代号（如 `focal` for 20.04, `jammy` for 22.04）。

2.  **移除旧版本的 `python3-catkin-pkg`**（可选，但有时有助于干净安装）：
    ```bash
    sudo apt remove python3-catkin-pkg
    ```

3.  **更新 APT 缓存并安装新版本的 `python3-catkin-pkg`：**
    ```bash
    sudo apt update
    sudo apt install python3-catkin-pkg
    ```
4.  安装/升级完成后，再次尝试执行 `colcon build` 命令。

如果问题依旧，可能还需要检查 `pyparsing` 库本身的版本，并确保它与新安装的 `python3-catkin-pkg` 版本兼容。有时可能需要通过 `pip` 来管理 `pyparsing` 的版本。

## Q11: 如何查看tros.b的版本信息？
**A:** tros.b安装完成后，登录到 RDK 系统，并使用以下命令查看tros.b元包（meta-package）的版本信息，这通常也代表了整个tros.b发行版的基础版本：
```bash
apt show tros
```

**示例输出 (RDK OS 2.x 版本系统，tros.b 2.0.0):**

```bash
Package: tros
Version: 2.0.0-20230523223852
Maintainer: kairui.wang <kairui.wang@horizon.ai>
Installed-Size: unknown
Depends: hobot-models-basic, tros-ros-base, tros-ai-msgs, ... (大量依赖包)
Download-Size: 980 B
APT-Manual-Installed: yes
APT-Sources: [http://archive.d-robotics.cc/ubuntu-rdk](http://archive.d-robotics.cc/ubuntu-rdk) focal/main arm64 Packages
Description: TogetheROS Bot
```

**示例输出 (RDK OS 1.x 版本系统，tros.b 1.1.6):**

```bash
Package: tros
Version: 1.1.6
Section: utils
Maintainer: kairui.wang <kairui.wang@horizon.ai>
Installed-Size: 1,536 MB
Pre-Depends: hhp-verify
Depends: symlinks, locales, hhp-verify, hobot-models-basic, hobot-arm64-libs (>= 1.1.6)
Apt-Sources: [http://archive.d-robotics.cc/ubuntu-ports](http://archive.d-robotics.cc/ubuntu-ports) focal/main arm64 Packages
Date: 2023
```

## Q12: 地瓜机器人tros.b的1.x版本和2.x版本（及更新版本）之间有什么主要说明和差异？
**A:**
* **和系统版本、RDK 平台硬件对应关系：**
    * **2.x版本tros.b (及后续如3.x等)：**
        * 通常仅支持对应大版本的 RDK OS 系统（例如，tros.b 2.x支持 RDK OS 2.x）。
        * 支持 RDK X3、RDK X3 Module 等较新的全系列硬件。
        * 未来tros.b的新增功能和主要维护会集中在这些较新的版本上。
        * 代码通常托管在 GitHub 上的 `D-Robotics` 组织下。
    * **1.x版本tros.b：**
        * 属于历史版本。
        * 仅支持较早的1.x版本 RDK OS 系统和特定的 RDK 硬件（如早期的 RDK X3）。
        * 未来1.x版本tros.b可能仅发布关键问题修复，不再有新功能迭代。
        * 代码曾托管在 gitlab 或其他内部平台。
        * 参考链接 (历史版本文档)：[1.x版本tros.b说明](https://developer.d-robotics.cc/api/v1/fileData/TogetherROS/index.html)

    :::caution **注意**
    1.x版本tros.b**无法**通过 `apt` 命令直接升级到2.x或更新版本的tros.b。如果需要使用新版tros.b，必须先将 RDK 板卡的整个操作系统通过烧录镜像的方式升级到支持新版tros.b的 RDK OS 版本，然后再安装对应版本的tros.b。
    参考：[安装对应板卡系统](../01_Quick_start/install_os/rdk_x3.md) (请将链接替换为实际有效的文档路径)
    :::

* **功能差异：**
    * 基础的 ROS2 核心功能在兼容版本间是相同的。
    * 地瓜机器人针对其硬件特性优化的功能、新增的特定 package 以及最新的 AI 算法支持等，通常会优先或仅在2.x及更新版本的tros.b中提供。
* **安装包管理方式不同：**
    * **1.x版本tros.b：** 可能采用一个较大的整体安装包文件。
    * **2.x版本tros.b (及更新版本)：** 通常会根据功能模块将tros.b拆分为多个更细粒度的 Debian 软件包（如 `tros-ros-base`, `tros-dnn-node`, `tros-mipi-cam` 等），用户可以按需安装。对于开发者而言，通过 `apt install tros`（元包）或 `apt install <specific_tros_package>` 来安装，使用体验上差异不大。
* **使用差异：**
    * **apt 安装和升级方法：** 基本的 `apt` 命令使用方式是类似的，但软件源和包名可能会有区别。
    * **源码编译方法：** 编译流程和工具（如 Colcon）基本一致，但依赖的 ROS2 基础版本和特定库版本会有所不同。
    * **示例的 launch 启动脚本：** 2.x及更新版本的tros.b，其示例的 launch 启动脚本文件名、参数、依赖关系等可能进行了优化和调整，与1.x版本不完全兼容。请务必参考对应tros.b版本的手册来运行示例。

## Q13: 使用 WEB 浏览器（如 Chrome, Edge, Firefox）通过 IP 地址加端口号（例如 `http://<RDK_IP>:8000`）访问 RDK 上运行的 WEB 服务（如 TROS 的 Websocket 可视化示例）时，页面打开失败，可能是什么原因？ {#q13-使用web浏览器如chrome-edge-firefox通过ip地址加端口号例如-httprdk_ip8000访问rdk上运行的web服务如tros的websocket可视化示例时页面打开失败可能是什么原因}
**A:** 如果浏览器无法打开 RDK 上托管的 WEB 页面，可能的原因如下：

* **Nginx 服务冲突或未正确启动 (针对某些依赖 Nginx 的 WEB 示例)：**
    * **问题原因：** 如果 RDK 板卡上已经因为其他应用（例如，之前运行过某个不带特定端口号的 WEB 展示示例，它可能已启动了一个全局的 Nginx 服务监听 80 端口）而启动了 Nginx 服务，那么当您尝试启动一个新的、也想使用 Nginx（或者特定端口）的 WEB 示例时，可能会因为 Nginx 已在运行或端口已被占用而导致新服务无法正常启动或监听在预期端口。
    * **解决方法：**
        1.  **检查并停止现有 Nginx 进程：** SSH 登录到 RDK 板卡，使用 `ps aux | grep nginx` 查看是否有 Nginx 进程在运行。如果有，尝试使用 `sudo systemctl stop nginx` (如果是 systemd 服务) 或 `sudo pkill nginx` 来停止它们。
        2.  **重启 RDK 板卡：** 一个简单粗暴但有效的方法是重启板卡，以确保所有旧的服务进程都已关闭。
        3.  然后再重新运行您的目标 WEB 示例。

* **网络连接问题：**
    * 确保您的 PC 和 RDK 板卡在同一局域网内，且网络通畅（PC 能 ping 通 RDK 的 IP 地址）。
    * 检查 RDK 板卡的 IP 地址是否正确。

* **防火墙问题：**
    * PC 端或网络中的防火墙可能阻止了对 RDK 板卡目标端口（如 8000）的访问。请检查并配置防火墙规则允许该端口的通信。
    * RDK 板卡自身的防火墙（如 `ufw`，虽然默认可能未开启）如果配置不当也可能阻止外部访问。

* **WEB 服务本身未成功启动或监听错误：**
    * SSH 登录到 RDK 板卡，检查您期望运行的 WEB 服务（例如 TROS 的 `hobot_websocket` 节点或其他 Python HTTP 服务器等）是否真的已经成功启动，并且正在监听您尝试访问的 IP 地址和端口号。
    * 查看该服务在板卡端的日志输出，看是否有报错信息。
    * 使用 `netstat -tulnp | grep <端口号>` (例如 `netstat -tulnp | grep 8000`) 命令在板卡上查看该端口是否真的处于 LISTEN 状态。

* **浏览器缓存或代理问题：**
    * 尝试清除浏览器缓存或使用浏览器的隐身/无痕模式访问。
    * 如果您 PC 的网络配置中使用了代理服务器，请检查代理设置是否影响了对局域网内 IP 的直接访问。

## Q14: 通过 WEB 浏览器访问 TROS 的 Websocket 可视化示例时，只显示摄像头图像，但没有 AI 感知结果（如检测框、骨骼点等）被渲染出来，是什么原因？ {#q14-通过web浏览器访问tros的websocket可视化示例时只显示摄像头图像但没有ai感知结果如检测框骨骼点等被渲染出来是什么原因}
**A:** 如果 Websocket 可视化页面能显示图像但没有 AI 结果，通常表示图像数据流是通畅的，但 AI 结果数据流可能存在问题，或者前端渲染逻辑未被正确触发。

1.  **检查 Web Node 启动命令参数：**
    * 许多 TROS 的 Websocket 节点（如 `hobot_websocket`）在启动时可以通过参数来控制是否渲染 AI 感知结果。请仔细检查您启动该节点的 `ros2 launch` 或 `ros2 run` 命令，确保相关的参数（例如，可能是类似 `display_ai_results:=true` 或 `render_perception:=true` 的参数）已正确设置以开启感知结果的渲染。
    * 具体参数名称和用法，请查阅对应 Websocket 包（如 `hobot_websocket`）的 README 文档或 launch 文件。例如：[hobot_websocket README 参数说明](https://github.com/D-Robotics/hobot_websocket#%E5%8F%82%E6%95%B0)

2.  **检查 Web Node 启动终端的日志：**
    * 在 RDK 板卡上启动 Websocket 节点的那个终端窗口中，仔细查看是否有任何错误（ERROR）或警告（WARN）日志输出。这些日志可能会提示 AI 结果处理或发送环节的问题。

3.  **确认是否有 AI 感知结果数据正在发布：**
    * AI 感知结果（如检测框、姿态点等）通常是通过另外的 ROS 话题发布的（例如，类型可能是自定义的 AI 消息 `*_msgs/AiMsg`）。
    * 在一个新的终端中（source 好 TROS 环境后），使用 `ros2 topic list` 查看当前所有活跃的话题列表，确认是否存在发布 AI 感知结果的话题。
    * 如果话题存在，使用 `ros2 topic echo /the_ai_result_topic_name` (请替换为实际的 AI 结果话题名) 来实时查看是否有数据正在该话题上发布。如果长时间没有数据输出，说明上游的 AI 推理节点可能没有正常工作或没有检测到目标。

4.  **检查是否意外启动了多个 Web Node 实例：**
    * 如果因为某些原因，您在板卡上意外地启动了多个 Websocket 节点实例，它们可能会相互干扰，或者浏览器连接到了一个没有正确接收或处理 AI 数据的实例。
    * 在板卡上使用 `ps aux | grep web` (或更具体的进程名) 命令检查是否有多个 Websocket 服务进程在运行。如果有，请使用 `kill <PID>` 命令停止所有多余的 Websocket 进程，然后只启动一个实例。

5.  **前端与后端数据同步或渲染逻辑问题：**
    * 确保 Websocket 服务器（后端，在 RDK 上运行）与浏览器客户端（前端）之间的消息格式和协议版本是匹配的。
    * 检查浏览器开发者工具的控制台（Console）和网络（Network）标签页，看是否有 JavaScript 错误或 Websocket 通信错误。

## Q15: 在 TROS Humble 版本中如何配置和使用零拷贝（Zero-Copy）数据传输？ {#q15-在tros-humble版本中如何配置和使用零拷贝zero-copy数据传输}
**A:** 零拷贝是一种高效的数据传输机制，它允许数据在 ROS 节点间传递时避免不必要的内存拷贝，从而降低延迟、减少 CPU 占用，特别适用于传输大的数据块如图像。TROS Humble 版本（基于 ROS2 Humble）支持利用 Fast DDS（默认的 DDS 实现之一）的共享内存 (Shared Memory, SHM) 传输特性来实现零拷贝。

**配置步骤 (适用于 Ubuntu 系统和 Linux 系统)：**

1.  **设置必要的环境变量：**
    在运行 ROS 节点的终端中，执行以下命令来配置 Fast DDS 使用共享内存进行传输：
    ```bash
    # 1. 确保RMW实现是Fast DDS (通常Humble默认就是，但显式设置更保险)
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

    # 2. 指定Fast DDS的配置文件路径，该文件启用了共享内存传输
    #    注意：此路径是示例，请根据您实际的TROS Humble安装路径进行调整
    #    通常在 /opt/tros/humble/lib/hobot_shm/config/shm_fastdds.xml 或类似位置
    export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/tros/humble/lib/hobot_shm/config/shm_fastdds.xml 

    # 3. 强制Fast DDS从XML配置文件中加载QoS设置
    export RMW_FASTRTPS_USE_QOS_FROM_XML=1

    # 4. 启用ROS2的借贷消息 (Loaned Messages) 机制，这是实现零拷贝的关键
    export ROS_DISABLE_LOANED_MESSAGES=0 
    ```
    *
    这些环境变量的详细说明可以参考 ROS2 官方文档或 Fast DDS 的文档，例如：
    * [ROS 2 using Fast DDS middleware](https://fast-dds.docs.eprosima.com/en/latest/fastdds/ros2/ros2.html)
    * 地瓜机器人官方 `hobot_shm` 包的 README：[hobot_shm README_cn.md](https://github.com/D-Robotics/hobot_shm/blob/develop/README_cn.md) (请访问最新的官方链接)

2.  **启动支持零拷贝的 ROS 节点：**
    * 发布数据的节点（Publisher）和订阅数据的节点（Subscriber）都需要在其代码中支持并使用借贷消息 API。地瓜机器人官方提供的部分 TROS 包（如 `mipi_cam`、`hobot_codec` 等）可能已经适配了零拷贝。
    * 例如，启动 `mipi_cam` 节点发布共享内存图像：
        ```bash
        # 先source TROS Humble环境
        source /opt/tros/humble/setup.bash
        # (然后设置上面的环境变量)
        ros2 launch mipi_cam mipi_cam.launch.py mipi_video_device:=F37 
        ```
        *
    * 启动 `hobot_codec` 节点通过共享内存订阅图像并进行处理：
        ```bash
        # (同样需要source环境和设置环境变量)
        ros2 launch hobot_codec hobot_codec.launch.py codec_in_mode:=shared_mem codec_in_format:=nv12 codec_out_mode:=ros codec_out_format:=jpeg codec_sub_topic:=/hbmem_img codec_pub_topic:=/image_jpeg
        ```
        *

**检查是否成功使用零拷贝：**
* 当支持零拷贝的发布者和订阅者成功通过共享内存进行通信时，系统会在 `/dev/shm/` 目录下创建一些内存映射文件。您可以通过以下命令查看：
    ```bash
    ls -lthr /dev/shm/fast_datasharing* /dev/shm/fastrtps_*
    ```
    *
    如果看到有类似 `fast_datasharing_...` 的文件被创建，并且文件大小与传输的数据（如图像帧大小）相关，则表明共享内存传输可能已启用。
* 还可以使用 `lsof` 命令查看哪些进程正在使用这些共享内存文件：
    ```bash
    sudo lsof /dev/shm/fast_datasharing*
    ```
    *
    输出中应该能看到您的发布者和订阅者进程。

**禁用零拷贝功能：**
* 如果因某些原因需要禁用零拷贝（例如调试或兼容性问题），可以通过设置以下环境变量来实现，它具有最高优先级：
    ```bash
    export ROS_DISABLE_LOANED_MESSAGES=1
    ```
    *
* 禁用零拷贝的详细说明参考 ROS2 官方文档：[How to disable loaned messages](https://docs.ros.org/en/humble/How-To-Guides/Configure-ZeroCopy-loaned-messages.html#how-to-disable-loaned-messages)

**注意：**
* 确保 `FASTRTPS_DEFAULT_PROFILES_FILE` 指向的 XML 配置文件 (`shm_fastdds.xml`) 内容是正确的，并且确实启用了共享内存传输的相关配置。
* 零拷贝的成功启用依赖于发布者和订阅者两端都正确支持和配置了借贷消息和共享内存传输。