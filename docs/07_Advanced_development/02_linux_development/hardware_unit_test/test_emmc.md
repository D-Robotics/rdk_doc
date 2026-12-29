---
sidebar_position: 2
---

# eMMC 相关测试 {#emmc相关测试}

对于 eMMC 来讲，主要关心它的稳定性和性能。

## eMMC 稳定性测试 {#emmc稳定性测试}

### 测试方法

1. 使用开源工具 `iozone` 对 eMMC 进行文件系统读写测试。
2. 进入到 `test_tools/02_emmc` 文件夹下，执行 `sh emmc_stability_test.sh &` 脚本对 eMMC 文件系统读写测试。

### 测试标准

1. 高温：45°、低温：-10°、常温下，程序正常执行，不会出现重启挂死的情况。
2. LOG 中没有 `fail`、`error`、`timeout` 等异常打印。
3. 能稳定运行 48 小时。

## eMMC 性能测试 {#emmc性能测试}

### 测试方法

1. 使用开源工具 `iozone` 对 eMMC 文件系统读写速度进行测试。
2. Read 上限：172.8MB/s、Write 上限：35MB/s。
3. 进入到 `test_tools/02_emmc` 文件夹下，执行 `sh emmc_performance_test.sh &` 脚本。

### 测试标准

1. 常温环境下，程序正常执行，不会出现重启挂死等异常。
2. LOG 中无 `fail`、`error`、`timeout` 等异常打印。
3. 统计实际测试读写速度是否符合性能指标。
4. 稳定运行 48 小时。