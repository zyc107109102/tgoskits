# FML13V03 StarryOS 启动测试

在 DeepComputing FML13V03（双 EIC7702、8 HART、双 PLIC）上，从 initramfs
内存根启动 StarryOS，检查内核能进入用户态并得到可交互 shell。

## 为什么使用 initramfs 根

其他 StarryOS 板端 boot 测试使用的根文件系统已经安装在板载块设备
（SD/eMMC/NVMe/SATA）上。FML13V03 的这两类控制器目前都没有 StarryOS 驱动：

- PCIe/NVMe：`eswin,win2030-pcie`
- eMMC：`eswin,emmc-sdhci-5.1`

因此本测试复用共享 `host-initramfs` 的 BusyBox 基础镜像与临时符号机制：BusyBox 和
musl loader 取自受管的 Alpine riscv64 rootfs，用户态不依赖板载存储，每次启动只写临时文件。

## 文件

本目录包含板端判据、主机 initramfs 清单、initramfs 初始化脚本和手工导出脚本；内核构建配置位于父目录 `../build-riscv64gc-unknown-none-elf.toml`。启动测试只依赖这些静态配置、受管 rootfs 和完整设备树。

| 文件 | 用途 |
| --- | --- |
| `../build-riscv64gc-unknown-none-elf.toml` | 内核构建配置（仅串口控制台，`max_cpu_num = 8`） |
| `board-fml13v03.toml` | 板端测试：完整仓库 DTB 引用、装载地址、cmdline、成功判据 |
| `host-initramfs.toml` | 自描述共享 BusyBox 基础 initramfs 的 init 与 applet 参数 |
| `init` | initramfs 的 `/init`；打印 `STARRY_FML13V03_BOOT_OK` 后启动 shell |
| `make-boot-assets.sh` | 手工导出完整 DTB 与 BusyBox initramfs 到指定或新建目录 |

`os/StarryOS/configs/board/fml13v03.dtb` 是交接归档中的完整实板设备树
（310749 字节，CRC32 `d95fb708`，SHA-256
`353e0c408ceec63306e103638cc7e4f87b79e8fdf435829a3a395bed1f5192a7`）。
它包含四条 `/memory`（两段主 DDR 加两段 SPRAM）和完整
`/reserved-memory`；`board-fml13v03.toml` 通过 `${workspace}` 展开直接引用该仓库文件，启动测试使用完整树，
两段 DDR 都交给 StarryOS。板测每次从共享 managed riscv64 Alpine rootfs 生成临时
BusyBox 基础 initramfs 并附加临时内核符号副本，不写固定产物，也不覆盖原 rootfs。

完整 DTB 声明两段各 16 GiB 的 DDR：NUMA0 为 `[0x80000000,0x480000000)`，
NUMA1 为 `[0x2000000000,0x2400000000)`；另有两段各 4 MiB 的 SPRAM
（`0x59000000`、`0x79000000`）。`/reserved-memory` 包含共计 12 GiB 加
77 MiB 加 8 KiB 的静态 `no-map` 区域：两个各 6 GiB 的 MMZ、两段 SPRAM、
两处 32 MiB 与两处 4 KiB 的 G2D 边界、1 MiB ramoops 和 4 MiB zero-device 模拟区。
`linux,cma` 是 512 MiB、`reusable`、`shared-dma-pool`、`linux,cma-default` 的动态
节点，没有静态 `reg`，其 `alloc-ranges` 指向 NUMA1 窗口。

原始 FDT memory reservation table 为空，但 `/reserved-memory` 中的约束仍然有效，
两者必须分别解析。`someboot` 把全部 `/memory` 作为 `Free`，按页向外取整并合并
`/reserved-memory` 和原始 reservation table 中的静态 `reg`；`no-map` 区间同时被
排除出分配器和启动/运行期映射，普通保留区保留映射但不进入 Buddy，动态
`size` 节点不按静态保留处理。不要把两段 DDR 的总和直接当作可分配内存。

## CPU-local 存储与直映

早期的 `PERCPU_BASE` 是编译期常量 `0xffffffe000000000`，第二段 DDR 的物理
地址 `0x2000000000` 正好直映到该常量附近，独立 PerCpu 别名与 NUMA1 直映
重叠，启动页表拒绝重叠映射，板子在打印 `PerCpu` 后关机（ArceOS
`cpu-01-normal-riscv-nofault` 是同一失败）。

当前 RISC-V 不再保留独立 PerCpu 别名：CPU area 是物理 RAM 中的保留区，
启动页表的 RAM 直映（`PAGE_OFFSET + PA`，`uspace/hv` 下
`PAGE_OFFSET = 0xffff_ffc0_0000_0000`）已经覆盖它，最终 VA 由同一份
`BootLayout` 构造。`MemoryType::PerCpuData` 仍作为物理保留区存在，不能进入
Buddy 分配器；它只不再要求第二个虚拟窗口。8 个 HART 的 metadata、boot
stack 和 linker data 按连续 stride 预留并一次性构造。启动规划从当前 RAM
图推导逐核区，不按板名或内存大小猜地址；规划前将 RAM 外边界向页内取整、
把禁区向页外取整，不把映射延伸到真实 RAM 之外，也不覆盖 `NoMap` 页。

2026-12-07 曾在旧 `PERCPU_BASE` 机制下用完整 DTB 实板验证：两个 PLIC 注册、
`STARRY_FML13V03_BOOT_OK`、shell 可输入，`/proc/meminfo` 的 `MemTotal`
约 19.7 GiB。2026-12-11、12-14、12-16 的归档实验使用完整 DTB 记录到 8 个
CPU 上线和 shell 可输入；这些记录指出历史工作区能把两段 DDR 纳入内存图，
但 `MemTotal` 只证明分配器接收到的总量，不能证明第二颗 die 的高地址物理内存
曾被实际分配或读写。

## 8 个 HART

`build-riscv64gc-unknown-none-elf.toml` 设置 `max_cpu_num = 8`，替换了此前
只允许 1 个逻辑 CPU 的 smoke 配置，显式选择 SMP 构建。FML13V03 的固件设备树
报告 8 个 HART，SBI 启动路径会尝试上线全部 HART。归档的 2026-12-11/14/16
实验日志记录过 `/sys/devices/system/cpu/online` 为 `0-7`、`/proc/cpuinfo`
列出 hart 0–7、shell 输出 `STARRY_FML13V03_SHELL_OK`，但这些日志来自历史
工作区（未记录对应 commit hash），不是当前工作树的实板复验结论。当前配置
的 8 核运行需要重新执行板测后才能宣称为已验证；若只想复现旧的单核基线，使用：

```bash
cargo xtask starry build \
  --config test-suit/starryos/board/fml13v03/build-riscv64gc-unknown-none-elf.toml \
  --smp 1
```

## 构建

使用仓库任务入口构建内核；板测会按 `host-initramfs.toml` 自动准备临时 BusyBox
initramfs 和临时符号副本，不依赖固定资产路径：

```bash
cargo xtask starry build \
  --config test-suit/starryos/board/fml13v03/build-riscv64gc-unknown-none-elf.toml
cargo xtask starry test board --board fml13v03 -c boot --server <host> --port <port>
```

内核 Image 位于 `target/riscv64gc-unknown-none-elf/release/starryos.bin`。
板测和 `cargo xtask starry board` 共用同一套准备逻辑：通过宿主 `debugfs`
从受管 Alpine riscv64 rootfs 读取 BusyBox 和 musl 加载器，生成独立临时归档，
再追加临时内核符号副本。默认使用受管的 `rootfs-riscv64-alpine.img`，不修改原镜像；
若共享 rootfs 缺失，先手工执行 `cargo xtask starry rootfs --arch riscv64`。自动板测
不读取 `STARRY_ROOTFS`。

需要 U 盘手工导出时，用脚本显式导出到一个本地临时目录（未给目录时创建新的临时目录；
已有同名资产、断链或目录会被拒绝覆盖；同一目录并发导出只有一个成功）。脚本使用硬链接
原子发布无覆盖资产，因此 `OUT_DIR` 必须位于支持硬链接的本地文件系统；不要把 FAT32 U
盘直接作为 `OUT_DIR`，导出后再复制到 U 盘：

```bash
test-suit/starryos/board/fml13v03/boot/make-boot-assets.sh /tmp/fml13v03-assets
```

脚本从 `host-initramfs.toml` 读取 init 与 applets，调用
`cargo xtask image busybox-initramfs` 生成不含符号副本的基础压缩归档，并用
`sha256sum` 输出校验和。脚本支持用 `STARRY_ROOTFS=/path/to/rootfs.img` 指定已有的
RISC-V Alpine 根盘；该变量只用于手工导出脚本。自动板测使用 `board-fml13v03.toml`
中的失败规则和 `STARRY_FML13V03_BOOT_OK`、`STARRY_FML13V03_SHELL_OK` 两个 shell
检查步骤作为判据。

## DTB 导出与启动方式

完整 DTB 的手工导出和自动启动是两条独立流程。2026-12-03 的只读导出通过
`device-tree/capture.py` 在 U-Boot 下执行 `ext4load` 和 `md.b`，取得原始盘上
DTB 并校验长度 `0x4bddd`（310749）与 CRC32 `d95fb708` 后保存；导出脚本只停在
U-Boot 提示符，不执行 `booti`，因此得到的是板载磁盘 DTB，不是自动启动后或
`booti` fixup 后的运行时快照。

自动启动流程使用归档确认的最终监听脚本 `tools/monitor_now.py`：等待新的 U-Boot
banner，用空格打断自动启动，校验 U 盘中 Image/initramfs/DTB 的长度与 CRC32，
执行 `booti`，再等待 `STARRY_FML13V03_BOOT_OK` 和 `root@starry:` 后发送
`echo STARRY_FML13V03_SHELL_OK`。它使用同一个完整 DTB 副本，不会重新导出
DTB，也不会把运行时修改写回源 DTB。`board-fml13v03.toml` 通过 ostool-server
运行时是另一条自动化入口：它直接引用同一完整仓库 DTB 和相同的成功标记判据，
但 initramfs 由板测运行时生成临时 BusyBox 与临时符号副本，不使用手工脚本预先
导出的资产。

## 手动 U-Boot 启动

先用 `make-boot-assets.sh <OUT_DIR>` 导出 `initramfs.cpio.gz` 与 `fml13v03.dtb`，
再把以下三个文件复制到 FAT32 U 盘：

```text
/starry/Image                target/riscv64gc-unknown-none-elf/release/starryos.bin
/starry/initramfs.cpio.gz    <OUT_DIR>/initramfs.cpio.gz
/starry/fml13v03.dtb         <OUT_DIR>/fml13v03.dtb
```

在 U-Boot 提示符（`115200 8N1`、无流控）执行：

```text
usb reset
usb storage
fatls usb 0:1 /starry
fatload usb 0:1 0x84000000 /starry/Image
fatload usb 0:1 0x90000000 /starry/initramfs.cpio.gz
fatload usb 0:1 0x88000000 /starry/fml13v03.dtb
fdt addr 0x88000000
fdt print / model
booti 0x84000000 0x90000000:<initrd-size-hex> 0x88000000
```

`<initrd-size-hex>` 是 `initramfs.cpio.gz` 的字节长度（十六进制），每次重新
生成 initramfs 后必须重算。地址沿用交接记录中已验证的布局：U-Boot 把 Image
搬到 `0x80200000`，DTB 保持在 `0x88000000`，initramfs 放在 `0x90000000`，
三者不重叠。Image 或 initramfs 变大时需要重新核对范围。

预期输出：

```text
STARRY_FML13V03_BOOT_OK
root@starry:~#
```

再执行 `echo STARRY_FML13V03_SHELL_OK`，确认串口输入可用。`board-fml13v03.toml`
也允许通过 ostool-server 板型运行（`board_type = "FML13V03"`，可用 `-b` 覆盖）：

```bash
cargo xtask starry test board --board fml13v03 -c boot --server <host> --port <port>
```

## 验证边界

归档证据需要按工作区和日期区分：2026-12-07 的旧机制单核 shell、2026-12-11/14/16 的 8 核历史启动
分别证明当时的镜像和板卡现场；当前工作树仍需重新构建、写盘并通过新的串口
会话验证。当前尚未由这些历史记录证明的项目包括：NUMA1 高地址 DDR 的实际
分配读写、PLIC1 外设中断投递、实体板连续串口接收、完整页表切换路径以及
PCIe/NVMe/eMMC 端点或 I/O 支持。历史 U-Boot 日志中的 FDT 保留区登记失败、
EEPROM/环境 CRC 告警和上电阶段 D2D BER 首轮失败仍未在本轮重新定位，不能直接
标记为无害。`earlycon=sbi`、Hello 输出、`MemTotal` 或双 PLIC 注册本身都不能
扩展成上述验收结论。QEMU 的双 PLIC 三轮串口和 VirtIO 路由用例另按对应测试
配置执行，不能替代实体板结果。
