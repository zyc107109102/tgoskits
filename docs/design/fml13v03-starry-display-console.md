# FML13V03 StarryOS 屏幕串口输出接入指南

本文给接手实现的 agent 使用，目标是在 FML13V03 上让 StarryOS 把启动日志和 shell 输出绘制到 HDMI 屏幕，同时保留现有串口输出作为调试通道。当前仓库已经验证串口启动，显示控制器仍未接入 StarryOS，因此 U-Boot 画面停留在原处属于预期现象。

## 1. 现状与目标

FML13V03 的启动配置位于 `test-suit/starryos/board/fml13v03`。`build-riscv64gc-unknown-none-elf.toml` 目前只启用 `ax-driver/serial`，`board-fml13v03.toml` 使用 `console=ttyS0,115200 earlycon=sbi rdinit=/init`。StarryOS 的 `/dev/fb0` 适配在 `os/StarryOS/kernel/src/pseudofs/dev/fb.rs`，底层接口在 `os/arceos/modules/axdisplay`，但 FML13V03 的 EIC7702 显示硬件尚没有对应 backend。

目标分为两个阶段。第一阶段沿用 U-Boot 已经建立的显示模式，通过 `simple-framebuffer` 共享 framebuffer。第二阶段再移植 EIC7702 原生显示控制器、HDMI、时钟和复位驱动。

### 1.1 预期数据流

显示日志需要经过 framebuffer 注册和字符绘制两个环节。`ax-display` 负责提供 framebuffer，StarryOS console writer 负责把日志字符写入像素内存。

```mermaid
flowchart LR
    U[U-Boot 初始化 HDMI] --> F[FDT /chosen simple-framebuffer]
    F --> A[ax-display framebuffer backend]
    A --> D[/dev/fb0 与 framebuffer_mapping]
    D --> C[StarryOS console renderer]
    C --> S[HDMI 屏幕]
    K[串口 console ttyS0] --> C
```

`simple-framebuffer` 路径只接管已经可用的像素内存，不重新配置 HDMI 模式。这样可以先验证屏幕输出，避免同时调试显示控制器、PHY、EDID 和电源域。

### 1.2 当前设备树事实

`os/StarryOS/configs/board/fml13v03.dtb` 中包含 `eswin,display-subsystem`、`eswin,dc`、`eswin,eswin-dw-hdmi`、`eswin,virtual_display` 和 `img,gpu` 节点。这些节点说明硬件资源存在，不表示 StarryOS 已经拥有可调用的驱动。设备树中没有可直接假定存在的 `simple-framebuffer`，必须通过 U-Boot 检查实际传入的 FDT。

## 2. 启动前检查

先确认 U-Boot 是否已经初始化 HDMI，并且是否把 framebuffer 描述交给内核。检查结果决定能否直接走第一阶段。

### 2.1 检查 U-Boot FDT

在 U-Boot 提示符执行以下命令。`0x88000000` 是现有 FML13V03 启动流程使用的 DTB 地址。

```text
fdt addr 0x88000000
fdt print /chosen
fdt print /reserved-memory
printenv stdout
printenv video-mode
```

需要寻找 `simple-framebuffer` 节点及其 `reg`、`width`、`height`、`stride`、`format` 属性。若节点存在，记录 framebuffer 物理地址、大小、分辨率、stride 和像素格式。若节点不存在，先检查 U-Boot 是否启用了 `vidconsole`，并确认 HDMI 在 U-Boot 阶段确实有图像输出。

### 2.2 检查 StarryOS 侧设备

启动现有内核后，在 shell 中执行：

```sh
ls -l /dev/fb0
cat /sys/class/graphics/fb0/name
cat /sys/class/graphics/fb0/modes
```

没有 `/dev/fb0` 表示问题发生在显示设备注册之前。即使 `/dev/fb0` 存在，也要确认读出的分辨率和 stride 与 U-Boot 的 FDT 属性一致。

## 3. 第一阶段实现

第一阶段新增 FDT `simple-framebuffer` backend，复用 `os/arceos/modules/axdisplay` 的公共接口。backend 应从 `/chosen` 找到节点，解析 `reg` 和显示属性，保留 framebuffer 所在物理区，并建立 CPU 可访问映射。

### 3.1 必须实现的行为

实现时围绕以下代码对象组织，不要直接把显示逻辑写进板卡启动脚本。

| 代码对象 | 责任 |
| --- | --- |
| `ax-display::framebuffer_info()` | 返回宽、高、stride、像素格式和 framebuffer 大小 |
| `ax-display::framebuffer_mapping()` | 保留并返回 framebuffer backing |
| `ax-display::with_framebuffer()` | 在锁保护下访问像素内存 |
| `ax-display::framebuffer_flush()` | 执行必要的 cache flush 或内存屏障 |
| `os/StarryOS/kernel/src/pseudofs/dev/fb.rs` | 暴露 `/dev/fb0` 和 mmap 行为 |

需要保证 framebuffer 物理区不会进入 Buddy allocator。映射属性必须符合当前 MMU 和设备内存约束，不能把 framebuffer 当作普通可回收 RAM。每行地址必须使用 `stride` 计算，不能固定使用 `width * bytes_per_pixel`。

### 3.2 最小验证顺序

先完成确定性的小测试，再连接内核日志。这样能把地址映射、像素格式和 console writer 的问题分开。

1. 清屏并提交 framebuffer。
2. 绘制一个固定颜色矩形。
3. 绘制 ASCII 字符和换行。
4. 输出一行固定启动标记。
5. 将 StarryOS kernel log 和 shell console writer 接到同一渲染器。

第一阶段至少支持 U-Boot 实际报告的像素格式，例如 `a8r8g8b8` 或 `x8r8g8b8`。未知格式应返回明确错误并继续保留串口日志。

## 4. 第二阶段原生显示驱动

如果 U-Boot 没有提供 framebuffer，或者需要由 StarryOS 自己切换分辨率，就移植 EIC7702 原生显示栈。该阶段不能只修改 feature，需要对照 ESWIN Linux 驱动逐层实现。

### 4.1 需要覆盖的硬件层

原生路径至少包含以下步骤：

```mermaid
flowchart TD
    R[解析设备树资源] --> P[电源域、时钟、复位]
    P --> DC[display controller eswin,dc]
    DC --> PHY[HDMI PHY 与 DDC]
    PHY --> EDID[读取 EDID 与选择 mode]
    EDID --> FB[配置 scanout framebuffer]
    FB --> IRQ[中断或轮询提交]
```

必须核对 DMA 一致性、cache 维护、pixel clock、PHY reset、HDMI DDC、EDID、framebuffer 地址、stride 和提交同步。FML13V03 设备树标记了 `dma-noncoherent`，不能假设 CPU 写入 framebuffer 后硬件会自动看到最新数据。

### 4.2 驱动来源与边界

优先参考 ESWIN Linux 的 EIC7702 显示控制器实现，并把可复用的寄存器和模式设置逻辑放入 `drivers/`。StarryOS 适配层放在平台或显示模块附近，避免把 Linux 设备模型直接带入内核。原生驱动完成前，继续使用串口作为唯一可靠调试通道。

## 5. 构建与板端验证

代码修改后使用项目入口构建，不直接调用原生 Cargo 构建 StarryOS。现有 FML13V03 资源生成流程如下：

```bash
cargo xtask starry build \
  --config test-suit/starryos/board/fml13v03/build-riscv64gc-unknown-none-elf.toml
test-suit/starryos/board/fml13v03/boot/make-boot-assets.sh
```

将以下文件复制到 FAT32 U 盘的 `/starry` 目录：

```text
target/riscv64gc-unknown-none-elf/release/starryos.bin
target/axbuild/fml13v03-starry/initramfs.cpio.gz
target/axbuild/fml13v03-starry/fml13v03.dtb
```

U-Boot 启动命令继续使用现有地址布局。显示功能验证必须同时记录串口和屏幕结果，至少确认 `STARRY_FML13V03_BOOT_OK`、`STARRY_FML13V03_SHELL_OK` 仍在串口出现，并确认相同文本在屏幕上可见。

## 6. 验收标准与已知限制

第一阶段完成的判定是 U-Boot 保留的画面被 StarryOS 接管，屏幕显示启动标记、shell 提示符和至少一条后续命令输出，串口输出不受影响。只有在这个结果稳定后，才开始原生 HDMI modeset。

当前没有 FML13V03 实板上的显示验证记录，仓库材料也没有证明 EIC7702 display driver 已经存在。本文把 `simple-framebuffer` 作为首选实现路径是基于较小改动和较低调试风险的工程判断。若 U-Boot 不提供 framebuffer，需要先补充 U-Boot 或设备树交接，不能仅依靠 StarryOS 的 `console=` 参数让串口自动出现在屏幕上。
