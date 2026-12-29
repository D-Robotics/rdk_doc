---
sidebar_position: 1
---

# 5.1.1 环境准备

```mdx-code-block
import Tabs from '@theme/Tabs';
import TabItem from '@theme/TabItem';
```

TogetheROS.Bot支持在 RDK 和 X86 平台的 Ubuntu 20.04/Ubuntu 22.04 系统上安装。使用 Ubuntu 系统通过 DEB 包安装的方式简单快捷，建议初期体验的用户尽量采用该方式进行安装。

接下来分别介绍 RDK 和 X86 平台环境准备详情。

## RDK 平台 {#rdk平台}

### 系统安装

安装tros.b之前，建议用户将 RDK 系统镜像升级到最新版本，Ubuntu 20.04/Ubuntu 22.04 镜像烧录方法：

<Tabs groupId="tros-distro">
<TabItem value="RDK X3/X5/Ultra" label="RDK X3/X5/Ultra">

[Ubuntu 镜像烧录方法](/install_os/)

:::caution **注意**
- **如果您使用的是 RDK X3，并且安装的是1.x版本系统，需要将系统升级到2.x版本。**
- **系统版本号查看方法以及详细说明，请查看 [FAQs](/docs/08_FAQ/03_applications_and_examples.md)。**
:::

</TabItem>
<TabItem value="RDK S100" label="RDK S100">

[Ubuntu 镜像烧录方法](/rdk_s/02_install_os)

</TabItem>
</Tabs>

如果已经安装镜像，可以通过命令 `sudo apt update` 和 `sudo apt upgrade` 完成升级。

:::caution **注意**
**如果 `sudo apt update` 命令执行失败或报错，请查看 [常见问题](/docs/08_FAQ/01_hardware_and_system.md) 章节的 `Q10: apt update 命令执行失败或报错如何处理？` 解决。**
:::

### 系统配置

镜像成功烧录后，需要配置 RDK IP 地址，方便日常使用。登录用户名：root 密码：root。

:::caution **注意**
为方便后续顺利安装和使用tros.b，请使用**root**账户进行登录。
:::

体验和开发过程中经常需要使用scp/ssh等命令通过 IP 地址访问 RDK，因此这里推荐使用动态配置，参考：

<Tabs groupId="tros-distro">
<TabItem value="RDK X3/X5/Ultra" label="RDK X3/X5/Ultra">

[网络配置](/docs/02_System_configuration/01_network_blueteeth.md)

</TabItem>
<TabItem value="RDK S100" label="RDK S100">

[网络配置](/rdk_s/System_configuration/network_bluetooth)

</TabItem>
</Tabs>

尝试 ping 百度服务器

```shell
root@ubuntu:~# ping www.baidu.com
PING www.a.shifen.com (180.101.49.11) 56(84) bytes of data.
64 bytes from 180.101.49.11 (180.101.49.11): icmp_seq=1 ttl=52 time=4.10 ms
64 bytes from 180.101.49.11 (180.101.49.11): icmp_seq=2 ttl=52 time=4.34 ms
64 bytes from 180.101.49.11 (180.101.49.11): icmp_seq=3 ttl=52 time=4.28 ms
64 bytes from 180.101.49.11 (180.101.49.11): icmp_seq=4 ttl=52 time=4.21 ms
64 bytes from 180.101.49.11 (180.101.49.11): icmp_seq=5 ttl=52 time=4.19 ms
64 bytes from 180.101.49.11 (180.101.49.11): icmp_seq=6 ttl=52 time=4.98 ms
^C
--- www.a.shifen.com ping statistics ---
6 packets transmitted, 6 received, 0% packet loss, time 5008ms
rtt min/avg/max/mdev = 4.100/4.348/4.978/0.291 ms

```

ping 命令正常返回说明互联网访问以及 DNS 配置均正确

升级系统镜像以及源信息 `sudo apt update` `sudo apt upgrade`

测试 ssh，`ssh root@RDK IP地址` 这里 RDK IP 地址为 10.64.61.228，因此输入 `ssh root@10.64.61.228`，第一次 ssh 登录会有如下提示

```shell
 ssh root@10.64.61.241
The authenticity of host '10.64.61.241 (10.64.61.241)' can't be established.
ECDSA key fingerprint is SHA256:5NQuzIkfNYZftPkxrzCugbQs5Gy5CEC5U3Nhtu+sJs8.
Are you sure you want to continue connecting (yes/no/[fingerprint])? yes
```

输入 `yes` 回车，输入密码：root，即可正常访问 RDK

```dotnetcli
ssh root@10.64.61.241
The authenticity of host '10.64.61.241 (10.64.61.241)' can't be established.
ECDSA key fingerprint is SHA256:5NQuzIkfNYZftPkxrzCugbQs5Gy5CEC5U3Nhtu+sJs8.
Are you sure you want to continue connecting (yes/no/[fingerprint])? yes
Warning: Permanently added '10.64.61.241' (ECDSA) to the list of known hosts.
root@10.64.61.241's password:
Permission denied, please try again.
root@10.64.61.241's password:
Welcome to Ubuntu 20.04.4 LTS (GNU/Linux 4.14.87 aarch64)

 * Documentation:  https://help.ubuntu.com
 * Management:     https://landscape.canonical.com
 * Support:        https://ubuntu.com/advantage
Last login: Sat Apr  2 05:57:05 2022 from 10.64.37.219
root@ubuntu:~#
```

## X86 平台 {#x86平台}

使用 X86 平台物理机安装 Ubuntu 20.04 64 位系统，并配置好网络环境。也可使用虚拟机安装或 docker，但是运行效率可能会较低。
