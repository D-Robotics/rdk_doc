# 7.2.4 硬件单元测试
本章介绍如何进行 X3 硬件单元测试，所用到的程序和脚本请从 [点击](https://archive.d-robotics.cc/downloads/unittest/sample_base_test.tar.gz) 下载。
## 测试程序使用方法
1. 将 `sample_base_test.tar.gz` 上传到 X3 板端，建议将其放到 `/userdate` 或者 `/app` 目录下。
2. 进入存放 `sample_base_test.tar.gz` 的目录，解压测试程序 `tar -xvf sample_base_test.tar.gz`
## 声明
**本测试方案中提供的程序和脚本，未必是最佳选择，不同硬件设计、不同的外设配置，都可能会导致本测试方法失效，或者导致测试出来的数据与指标值存在较大差异，需要有耐心进行调试验证。**