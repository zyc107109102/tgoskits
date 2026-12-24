# 从零为 StarryOS 编写 FML13V03 PCIe 主控驱动

假设你刚拿到一块 FML13V03，串口能启动 StarryOS，手里还有一块插好的 NVMe SSD。先给自己定一个能独立验证的小目标：**让 CPU 读出 SSD 配置空间中的两个 32 位数，解释它们为什么能证明找到了 NVMe 控制器。** 做完这一步，再跟踪读取磁盘第一个逻辑块的全过程。两次读取经过的硬件不同，分开做可以大幅缩小排错范围。

本文对照 TGOSKits `dev` 的 `09d9b22e3`、本地 `eswin-win2030-pcie` 分支的 `a041a0bfe`、[板级 DTB](../../os/StarryOS/configs/board/fml13v03.dtb) 和 [ESWIN Linux 主控驱动](https://github.com/eswincomputing/linux-stable/blob/linux-6.6.18-EIC7X/drivers/pci/controller/dwc/pcie-eswin.c)。开发提交提供了可阅读的实现，尚未在本文中验证实板运行。文中的十六进制计算示例使用假设的端点，不能据此判断 SSD 接在哪个 Die 上。

## 1. 从两次读取理解硬件

PCIe 是连接处理器与外设的总线，NVMe 是主机与存储控制器交换命令的协议。把 SSD 换成网卡，建立链路、读取身份、分配寄存器地址的步骤依然成立。只有识别出设备类型之后，系统才知道应该交给哪个功能驱动。

### 1.1 控制器内部结构

EIC7702 上每个 Die 都有一个 Win2030 主控。主控在处理器侧接片上互连，在外设侧通过物理通道连接端点。它工作在根复合体（Root Complex，RC）模式时，系统可以从根端口向下发现设备。图中实线表示访问路径，虚线表示控制关系。

```mermaid
flowchart LR
    CPU[CPU] --> MGMT[ESWIN MGMT]
    CPU --> DBI[DesignWare DBI]
    CPU --> CFG[配置访问窗口]
    CPU --> MEM[PCI 内存窗口]
    DBI -.配置.-> ATU[出站 iATU]
    MGMT -.控制.-> LINK[LTSSM 与 PHY]
    CFG --> ATU
    MEM --> ATU
    ATU --> LINK
    LINK <--> SSD[NVMe 端点]
    SSD -->|设备发起 DMA| TBU[TBU 与 SMMU]
    TBU --> RAM[主存]
    SSD -.INTx 经主控.-> PLIC[对应 Die 的 PLIC]
```

PHY 负责在物理通道上传输信号。LTSSM 是硬件链路训练状态机，负责检测对端、协商速率和宽度。软件提供电源、时钟和复位条件，启动状态机并观察结果。软件无需逐个实现训练状态。图中 DMA 和中断省略了共同经过的 PCIe 链路。

### 1.2 三种访问的区别

先用“谁发起、目标是谁、地址由谁解释”判断应该写哪个驱动。这里的 MMIO 指 CPU 通过映射后的内存地址访问设备寄存器，DMA 指设备主动读写主存。

| 想做的事 | 发起方与目标 | 地址来源 | 成功能证明什么 |
| --- | --- | --- | --- |
| 读取主控状态 | CPU → 本地 MGMT | DTB 中的 mgmt 基址加偏移 | 能访问本地控制逻辑 |
| 读取 SSD 厂商号 | CPU → 下游配置空间 | 总线、设备、功能号与偏移，经 CFG 窗口 | 下游能回应配置请求 |
| 读取 NVMe 能力寄存器 CAP | CPU → SSD 寄存器 | BAR0 中的 PCI 地址，经 MEM 窗口 | PCI 内存事务能到达 SSD |
| 读取磁盘 LBA 0 | SSD → 主存，传回数据 | NVMe 命令中的设备可见 DMA 地址 | 命令、数据和完成路径共同工作 |

最容易混淆的是偏移 `0x00`。读 DBI 的零偏移会得到根端口身份，读选中 SSD 的 CFG 零偏移会得到 SSD 身份，读 SSD BAR0 的零偏移会得到 CAP 的低位。三个数都可能看起来合理。调试时把访问区域、主控、目标和偏移一起打印。

### 1.3 最小功能边界

把每个目标需要的条件分开，可以避免在链路还没建立时同时调试文件系统、SMMU 和中断。表格按本板冷启动路径列出增量条件，固件已准备的资源仍需确认状态。

| 目标 | 需要新增的能力 | 暂时可以不做 |
| --- | --- | --- |
| 链路建立 | 供电、时钟、复位、RC 模式、PHY、训练与超时 | NVMe、BAR 分配、磁盘 DMA |
| 手动读直连设备身份 | 根桥总线号、CFG0、配置读、有效目标检查 | CFG1、NVMe 命令、中断 |
| 交给通用枚举器 | 配置读写、桥遍历、资源分配、主控身份，跨桥时支持 CFG1 | 挂载文件系统 |
| 访问 SSD 寄存器 | MEM iATU、桥转发范围、BAR、Memory Space、CPU 映射 | 磁盘数据传输 |
| Starry 注册并读取块设备 | 正确 DMA 域、缓存同步、Bus Master、可用中断、NVMe 队列和命名空间 | 从 SSD 启动系统 |

这里的“手动读”指在主控注册前做一次受控的只读配置探测。当前框架在常规设备绑定前还会处理 IOMMU，完整探测可能比手动读取更早遇到软件限制。

## 2. 从调用者反推接口

写驱动时可以先看调用者想获得什么。打开 [PCI 枚举器](../../drivers/pci/pcie/src/root.rs) 的 `PciIterator::get_current_valid()`。它用 `PciHeaderBase::new()` 读取配置头，再决定继续遍历桥还是创建 `Endpoint`。它没有理由知道 EIC7702 的时钟编号。

### 2.1 每层交付什么

硬件初始化通常从底层往上进行。真正使用设备时，请求从上层向下发出，结果再返回。用这两个方向检查每一层，就能明确哪些参数应该放在接口中。

| 层 | 消费的输入 | 交给调用者的结果 | 失败时应停在哪里 |
| --- | --- | --- | --- |
| SoC 资源驱动 | PMU、SYSCRG、SID 寄存器与资源编号 | 可操作的电源域、时钟和复位线路 | 资源缺失或无应答时停止初始化 |
| ax-driver 平台适配 | FDT 节点、资源提供者、映射和延时能力 | 已映射的寄存器、配置参数，最终发布 PcieController | 名称、长度或所属 Die 不匹配时拒绝探测 |
| Win2030 核心 | MGMT、DBI、CFG、物理窗口地址、延时 | 可按 PCI 地址读写配置空间的 Interface | 链路或 iATU 超时时不能继续访问 CFG |
| PCI 通用层 | Interface、总线范围、BAR 可分配区间 | Endpoint、BAR 信息、INTx 路由 | 资源不足时不能交付无效 MMIO |
| rdrive | Endpoint、主控来源、IOMMU 映射 | 带 DMA 与 IRQ 路由信息的 ProbePci | 映射有要求却无法绑定时禁止设备启动 DMA |
| NVMe 适配与核心 | BAR0、DeviceDma、完成中断 | 通过 rdif-block 提供的块控制器与队列 | Identify 或队列初始化失败时不发布磁盘 |

以延时为例，主控知道 PERST 需要保持多久，平台知道如何计时。核心接收一个 `Delay`，适配层用 `axklib::time::busy_wait` 实现它。这样同一套寄存器逻辑可在另一内核复用，测试时也能用记录时长的假实现检查顺序。

### 2.2 为什么只需要两个配置方法

打开 [rdif-pcie](../../drivers/interface/rdif-pcie/src/lib.rs) 可以看到主控向通用层提供的最小配置接口。`DriverGeneric` 还承担设备名称等驱动框架职责。

```rust
pub trait Interface: DriverGeneric {
    fn read(&mut self, address: PciAddress, offset: u16) -> u32;
    fn write(&mut self, address: PciAddress, offset: u16, value: u32);
}
```

为什么读也要 `&mut self`？因为访问下游配置空间时，读操作可能先改写 iATU 的目标。如果 CPU A 选择 SSD 后，CPU B 把同一个窗口切到网卡，A 就会读到网卡。**选择目标、确认窗口生效、读写 CFG 必须在一次独占访问内完成。** 适配层还要保证没有别名绕过这份所有权。

接口返回一个 `u32`，不能直接区分空插槽与 iATU 故障。建议内部用带错误原因的结果，在初始化阶段保留超时、目标及状态寄存器值。仅在枚举接口边界按现有约定对不存在的目标返回全一。写操作同样要做范围检查，设置窗口失败时禁止继续写入旧目标。

### 2.3 为什么要单独注册主控

[RK3588 探测入口](../../drivers/ax-driver/src/pci/fdt/rk3588/resources.rs) 中的 `plat_dev.register_pcie(drv)` 是所有权移交点。此前平台适配层可以独占主控做一次诊断，之后枚举器和端点通过框架访问主控。不能在注册后另存一套裸指针继续重编程同一窗口。

```mermaid
sequenceDiagram
    participant F as rdrive FDT
    participant A as ax-driver 适配层
    participant H as Win2030 核心
    participant P as PCI 枚举器
    participant N as NVMe 驱动
    F->>A: 匹配 eswin,win2030-pcie
    A->>H: 交付映射、参数和延时
    H-->>A: 链路与窗口初始化结果
    A->>F: register_pcie(controller)
    F->>P: 枚举已注册主控
    P->>H: 按 BDF 读写配置空间
    H-->>P: 配置头内容
    P-->>F: Endpoint 与路由信息
    F->>F: 解析并绑定所需 IOMMU 域
    F->>N: probe_pci
```

图中省略了框架的分阶段调度。要点是 `register_pcie` 发布主控，`register_block` 才发布块设备。两条日志之间还有枚举、路由和 NVMe 初始化。

## 3. 第一课，从设备树建立资源表

从一张纸开始，画出一行主控对应哪些寄存器、时钟、复位、电源和中断。这个练习可以先在开发机完成，不需要接板。

### 3.1 解码两个主控

在仓库根目录执行下面的命令。`dtc` 将二进制 DTB 转成文本，`-q` 只减少警告输出。检查板上实际加载的 DTB 是否与仓库一致。

```bash
dtc -q -I dtb -O dts os/StarryOS/configs/board/fml13v03.dtb -o /tmp/fml13v03.dts
grep -B 1 -A 30 'eswin,win2030-pcie' /tmp/fml13v03.dts
```

两个节点均为 `okay`，都使用 x4 和 `bus-range = <0 0xff>`。每个 `reg` 项包含地址高低两格和长度高低两格。例如 `<0 0x54000000 0 0x04000000>` 表示物理基址 `0x54000000`，长度 64 MiB。实际解析由 `node.regs()` 完成，再按 `reg-names` 找对应项。

| 资源 | Die 0 | Die 1 | 长度或用途 |
| --- | --- | --- | --- |
| dbi | `0x54000000` | `0x74000000` | 64 MiB，本地根桥 |
| config | `0x40000000` | `0x60000000` | 8 MiB，下游配置 |
| mgmt | `0x50000000` | `0x70000000` | 1 MiB，厂商控制 |
| I/O | `0x40800000` | `0x60800000` | 8 MiB，NVMe 初期不用 |
| 非预取 MEM32 | `0x41000000` | `0x61000000` | 240 MiB |
| 可预取 MEM64 | `0x8000000000` | `0xa000000000` | 8 GiB |
| PLIC phandle | `0x22` | `0x2e` | MSI 220，INTA～INTD 179～182 |
| SMMU | `0x50c00000` | `0x70c00000` | 各自独立，均声明非一致性 |

`ranges` 描述 PCI 总线地址到 CPU 物理地址的对应关系。以 Die 0 的 MEM64 为例，高格 `0x80` 左移 32 位得到 `0x8000000000`，长度高格 `2` 左移 32 位得到 8 GiB。此板两个地址相等，代码仍应分别保存 `cpu_address` 和 `bus_address`。phandle 只在当前树内有意义，不能把表中的数字写进驱动。

### 3.2 创建资源解析器

在 `drivers/ax-driver/src/pci/fdt/win2030/resources.rs` 先实现 `HostResources::parse`。输入为 `FdtInfo`，输出包含三个具名 `RegFixed`、总线起止值、通道数和 `Vec<PciRange>`。先检查资源完整性，再改变硬件状态。RK 的寄存器顺序是 APB、DBI、Config，直接沿用其数组下标会把本板的 DBI 当成 APB。

映射由适配层调用 `crate::mmio::iomap`，在映射边界构造 `MmioRaw`。要保留映射的有效期、长度和原物理地址。CPU 使用映射后的虚拟地址读写寄存器，iATU 基址寄存器使用硬件看到的地址。把内核虚拟地址填进 iATU，即使窗口显示已启用，事务也可能永远匹配不到它。

**自测**：如果交换 `reg` 中前两组值并同步交换 `reg-names`，解析结果应保持不变。如果缺少 `mgmt` 或长度不足，应在第一次 MMIO 前报告节点名和资源名。Die 1 还声明了默认 pinctrl，冷启动时需确认引脚复用和插槽供电由谁准备，不能仅凭节点启用推断硬盘已供电。

## 4. 第二课，让链路建立

本节目标是读到可解释的链路状态。先区分主控自己的复位、下游设备的 PERST 和 PHY 的复位。它们影响不同硬件，释放其中一个不会自动释放另外两个。

### 4.1 准备电源与复位

用 [Linux 时钟和复位代码](https://github.com/eswincomputing/linux-stable/blob/linux-6.6.18-EIC7X/drivers/pci/controller/dwc/pcie-eswin.c#L123-L190) 对照设备树。`pcie_cr_clk`、`pcie_aclk`、`pcie_cfg_clk`、`pcie_aux_clk` 依次开启，对应时钟 ID 依次为 `0x234`、`0x232`、`0x233`、`0x235`。设备树列出资源的顺序不保证是硬件要求的开启顺序。

Die 0 的 `<0x24 0x08 0x04>` 中，第一格引用复位控制器，后两格是 bank 与掩码。`pcie_cfg`、`pcie_powerup`、`pcie_pwren` 使用同一 bank `8`，掩码分别为 `1`、`2`、`4`。若只保存第一格参数，三个操作将无法区分。开发提交修改了 [rdif-reset](../../drivers/interface/rdif-reset/src/lib.rs) 和 [rdrive 的 FDT 解析](../../drivers/rdrive/src/probe/fdt/mod.rs)，让参数按提供者的 `#reset-cells` 传递。保留原有单参数设备的行为。

PMU 控制电源域，SYSCRG 管理时钟和复位，TBU 是地址转换通路中的硬件单元。适配层按 phandle 和所属 Die 找到它们。TBU 上电只能说明这部分硬件获得运行条件，设备要访问哪些内存仍由 DMA 映射决定。

### 4.2 按阶段开放寄存器访问

以 [Linux 的 eswin_pcie_host_init](https://github.com/eswincomputing/linux-stable/blob/linux-6.6.18-EIC7X/drivers/pci/controller/dwc/pcie-eswin.c#L235-L321) 为冷启动参考。表中把厂商操作和 Starry 适配建议放在一起，前一行的成功条件决定下一步能否执行。

| 阶段 | 动作 | 可以继续的条件 |
| --- | --- | --- |
| 电源 | 由平台准备 PCIe 电源域并开启四路时钟 | 对应 Die 的资源提供者均成功 |
| 内部复位 | 断言 pcie_cfg 并保持 500 ms，再依次脉冲复位 pcie_cfg、pcie_powerup | 复位操作成功，按 Linux 顺序确认 TBU 3 上电 |
| RC 模式 | 读改写 MGMT CTRL0 的低四位为 4 | 无关位保留 |
| 外部复位 | 通过 pcie_pwren 断言 PERST，等待 100 ms 后释放 | 复位提供者报告成功 |
| PHY | 清 CTRL0 的 bit 6，轮询 STATUS0 的 bit 16 | bit 16 清零，否则超时报错 |
| 根桥 | 读取 DBI 版本和 iATU 布局，配置根桥和所需转发窗口 | 寄存器可读，桥与窗口参数合法 |
| 训练 | 设置 CTRL0 的 bit 5，等待 LTSSM | 进入可用状态，再进行下游访问 |

CTRL0 在 `mgmt + 0x000`，STATUS0 在 `mgmt + 0x100`。例如 Die 0 的 STATUS0 物理地址是 `0x50000100`。软件通过映射对象读取偏移 `0x100`。读改写只适用于相应可读写控制位，涉及写一清零的 PCI Status 时不能原样回写状态位。

### 4.3 写出可验证的链路判定

厂商 [eswin_pcie_link_up](https://github.com/eswincomputing/linux-stable/blob/linux-6.6.18-EIC7X/drivers/pci/controller/dwc/pcie-eswin.c#L104-L121) 提取 STATUS0 的位 7 到 2。先写不依赖 MMIO 的纯函数，再把它用于有界等待和后续配置访问。

```rust
fn link_up(status: u32) -> bool {
    let ltssm = (status >> 2) & 0x3f;
    matches!(ltssm, 0x11 | 0x12 | 0x14)
}
```

手算 `0x47`、`0x4b`、`0x53` 和 `0x00`，提取结果分别是 L0、L0s、L1 和 0。前面三个按该厂商实现均可用。开发提交只比较低字节是否为 `0x47`，因此可能在链路进入省电状态后误报掉线。等待 AUX 和链路时分别设置真实时间上限，失败记录 Die、阶段和原始状态，停止访问该端口的下游。

### 4.4 审视已有实现

打开 `a041a0bfe` 中的 `Win2030PcieHostBootstrap`，沿 `prepare_root_complex`、`initialize_after_perst` 和 `Win2030PcieHost::new` 阅读。构造函数会访问 DBI，这个副作用很容易被函数名隐藏。初版建议让早期对象只能操作 MGMT，等 PHY 释放且 AUX 就绪后才构建会读 DBI 的对象。

| 开发提交中的做法 | 与厂商实现的差异 | 建议实验 |
| --- | --- | --- |
| 两次约 12 μs 的短复位脉冲 | 缺少前置 500 ms 的 cfg 复位保持 | 先对齐厂商冷启动顺序，记录复位阶段 |
| PMU 上电时处理 TBU | Linux 主控在时钟、复位后调用 TBU 上电 | 核对 PMU 所有者和应答，避免重复管理 |
| PERST 释放后立即在构造函数探测 DBI | 厂商主控初始化函数在 AUX 就绪后配置 DBI | 把首次 DBI 读取后移并记录前后阶段 |
| 根桥主要设置 ID、类别、总线号与命令位 | Linux 还处理通道、最大载荷及根端口 MSI 能力 | 对照实际能力读回值，逐项确认差异的影响 |

这些差异提供调试假设，尚不能证明板上的具体故障。冷启动和固件已训练链路的接管要分开记录，接管前应确认设备已停止旧 DMA、链路状态和窗口所有权。不能一边假定固件状态有效，一边重新复位端点。

## 5. 第三课，读出第一块 SSD 的身份

当链路可用时，CPU 仍需告诉主控“我要问哪一个设备”。PCI 使用 BDF 标识 Bus、Device、Function，写成 `01:00.0` 即总线 1、设备 0、功能 0。更前面的 `0000` 是 Segment，用于区分独立 PCI 地址空间。

### 5.1 先让根桥可以被枚举

根端口自身也有一份标准 PCI 配置头。通用枚举器从总线 0 开始读它，识别出桥之后才会访问下游。参考 [RK3588 的 program_root_bridge_defaults](../../drivers/pci/rk3588-pci/src/lib.rs) 和开发提交的 `config::configure_root_bridge`，检查下列字段。

| DBI 偏移 | 含义 | 本例应如何解释 |
| --- | --- | --- |
| `0x00` | 设备和厂商 ID | 厂商代码写入 `0x20301fe1`，表示根端口 `1fe1:2030` |
| `0x04` | Command 与 Status | 只更新所需命令位，避免写回高半部状态 |
| `0x08` | 类别与修订号 | 根桥类别为 `0x0604`，保留修订号 |
| `0x18` | 主、次、下属总线号 | 初始可用 0、1、255，枚举器之后会重新编号 |

需要改写 DBI 只读字段时，按硬件要求临时开启 `DBI_RO_WR_EN`，完成后恢复原控制值。根端口的 Bus Master 与 SSD 自己的 Bus Master 是两个独立的命令位。后者必须等设备 DMA 路径就绪后再允许开启。

### 5.2 用小窗口访问大量设备

标准 ECAM 每个功能占 4 KiB，每总线最多 32 个设备、每设备最多 8 个功能。覆盖 256 条总线需要 `256 × 32 × 8 × 4096 = 256 MiB`。本板 Config 只有 8 MiB。DesignWare 的出站地址转换单元 iATU 可以反复把同一个 CPU 窗口指向不同目标。

| 请求 | 访问方式 | 边界 |
| --- | --- | --- |
| 根总线 `00:00.0` | 直接读写 DBI | 其他根槽位无效 |
| 直连总线 `01:00.x` | Region 0 使用 CFG0，类型 `4` | 直连链路只有 Device 0 |
| 更深层总线 | Region 0 使用 CFG1，类型 `5` | 需要有效桥路由和总线范围 |
| 已分配的设备 BAR | 独立 Region 使用 MEM，类型 `0` | 不能被下一次配置读覆盖 |

参考 `atu.rs`，先区分 Viewport 和 Unroll 寄存器布局。前者通过 DBI `0x900` 选择区域，后者常用 DBI `0x300000 + region × 0x200`。根据实际布局和版本验证可访问长度、区域数量和对齐约束。重设区域时遵守控制器的禁用与更新顺序，写入基址、末地址、目标和类型后使能，限时读回确认。

### 5.3 手算一次配置读

假设 Die 0 的直连端点是 `01:00.0`，先选中该功能，再读偏移 `0x00` 和 `0x08`。下面的目标编码适用于本板的 DesignWare 配置事务，总线号使用硬件侧编号。

```rust
fn cfg_target(bus: u8, device: u8, function: u8) -> u32 {
    (u32::from(bus) << 24)
        | (u32::from(device) << 19)
        | (u32::from(function) << 16)
}
```

代入 `1, 0, 0` 得到 `0x01000000`。如果将整个 8 MiB Config 窗口分配给 Region 0，则 CPU 基址是 `0x40000000`，包含末字节的上界是 `0x407fffff`。写入 CFG0 类型与目标，确认生效后，CPU 读映射对象的偏移 `8`，对应物理地址 `0x40000008`。**目标编码放在 iATU 寄存器中，不能再加到 CPU 地址上。**

建议先在纸上实现这个分派算法。实际驱动将选择与访问放在同一个独占方法内，读写共用所有校验。

```text
read_config32(address, offset)
    检查所属主控、总线范围、设备号和功能号
    检查 offset 四字节对齐且不超过 0xffc
    如果是根端口，返回 DBI[offset]
    排除其他根槽位和直连总线的非零设备号
    如果链路不可用，停止访问
    选择 CFG0 或 CFG1，配置 Region 0 并确认已启用
    返回 CFG[offset]
```

`write_config32` 做同样的地址选择，最后一步改成写。只实现读可以完成诊断，但通用枚举器还需要写总线号和 BAR。调试初始化失败时保留“链路断开”和“窗口未使能”的不同错误，避免两者都只显示 `ffffffff`。

### 5.4 解码设备返回值

下面是可以独立练习的纯函数片段。假定配置读已经成功，且调用者已确认当前配置头属于端点。PCI 配置偏移 `0x08` 的最低字节保存修订号，因此类别码要右移八位。

```rust
fn decode_endpoint(id: u32, class_rev: u32) -> Option<(u16, u16, u32)> {
    let vendor = id as u16;
    if vendor == 0xffff {
        return None;
    }
    Some((vendor, (id >> 16) as u16, class_rev >> 8))
}
```

给函数输入虚构数据 `0xabcd1234`、`0x01080203`，应得到厂商 `1234`、设备 `abcd`、类别 `010802`。类别的三个字节依次表示大容量存储、非易失性内存控制器和 NVMe 接口，修订号是 `03`。若读到桥类别 `0604`，检查是否读了根桥或存在下游交换机。若厂商号为全一，还要排查无响应、错误目标或窗口失败。

**通过标准**：日志里同时有 Die、BDF、有效厂商号、设备号和 `010802`。这证明找到了 NVMe 控制器。控制器可能没有可用命名空间，容量和可读性仍需用 NVMe 命令确认。

## 6. 第四课，把主控交给 Starry

前面的手动读取知道端点在哪里，操作系统则需要自动发现设备。现在把相同的配置读写封装成 `rdif_pcie::Interface`，让通用框架遍历桥和端点。以下路径均相对仓库根目录，标注“新增”的文件可在开发提交中查看。

### 6.1 按职责放置代码

参照 [RK3588 核心](../../drivers/pci/rk3588-pci/src/lib.rs) 与 [FDT 适配目录](../../drivers/ax-driver/src/pci/fdt/rk3588)，先让核心只依赖已映射资源，再在适配层组装它。文件拆分以硬件职责为准，RK3588 的独立 PHY、GPIO 和五个注册槽位都不必照抄。

| 修改位置 | 动作与关键对象 |
| --- | --- |
| 新增 `drivers/pci/win2030-pcie/src/lib.rs` | `#![no_std]`，定义 HostConfig、Delay、Bootstrap、Host、LinkReport，接入 DriverGeneric 与 Interface |
| 新增同目录 `atu.rs`、`config.rs` | 分开处理窗口编程和 BDF 分派，避免配置读写各实现一套 iATU |
| 新增 `drivers/soc/eswin/eic770x-soc`、`eic770x-pm` | SYSCRG、PMU 和 TBU 寄存器逻辑，分别提供 Cargo.toml 与 src/lib.rs |
| 新增 `drivers/ax-driver/src/soc/eswin/{mod,pm,syscrg}.rs` | 注册 rdif-power、rdif-clk、rdif-reset 提供者，按 Die 关联资源 |
| 新增 `drivers/ax-driver/src/pci/fdt/win2030/{mod,resources}.rs` | 注册 PostKernel 探测，匹配 `eswin,win2030-pcie`，解析并映射资源 |
| [根 Cargo.toml](../../Cargo.toml) 与 [ax-driver/Cargo.toml](../../drivers/ax-driver/Cargo.toml) | 通过工作区成员规则和 workspace.dependencies 引入新包，声明可选依赖和定向 Clippy 配置 |
| [ax-driver 入口](../../drivers/ax-driver/src/lib.rs)、[soc/mod.rs](../../drivers/ax-driver/src/soc/mod.rs)、[pci/fdt/mod.rs](../../drivers/ax-driver/src/pci/fdt/mod.rs) | 用 `win2030-pcie` 功能开关编入 SoC 和 FDT 模块 |
| [rdif-pcie](../../drivers/interface/rdif-pcie/src/lib.rs)、[rdif-reset](../../drivers/interface/rdif-reset/src/lib.rs)、[rdrive FDT](../../drivers/rdrive/src/probe/fdt/mod.rs) | 处理宽覆盖范围与双 cell reset，保留现有控制器行为 |

先看开发提交的改动范围，再逐个打开模块。`git show 提交:路径` 只读取历史文件，不需要切换分支。若另一份仓库没有该本地提交，需要先获得对应提交对象。

```bash
git show --stat a041a0bfe
git show a041a0bfe:drivers/pci/win2030-pcie/src/lib.rs
git show a041a0bfe:drivers/pci/win2030-pcie/src/config.rs
git show a041a0bfe:drivers/pci/win2030-pcie/src/atu.rs
git show a041a0bfe:drivers/ax-driver/src/pci/fdt/win2030/mod.rs
git diff a041a0bfe^ a041a0bfe -- drivers/soc/eswin drivers/ax-driver/src/soc/eswin
```

开发提交里的 `ax-driver` 功能把 PCI 与板级资源依赖放在一起。主控可以独立于具体端点启用，便于排查链路。下面是 `[features]` 下的一项，`dep:` 指向同名可选依赖。

```toml
win2030-pcie = [
    "pci",
    "dep:eic770x-pm",
    "dep:eic770x-soc",
    "dep:rdif-power",
    "dep:rdif-clk",
    "dep:rdif-reset",
    "dep:win2030-pcie",
]
```

在 `pci/fdt/mod.rs` 加入带 `#[cfg(feature = "win2030-pcie")]` 的 `mod win2030;`。在子模块使用 `crate::model_register!`、`ProbeLevel::PostKernel`、`ProbeKind::Fdt` 绑定探测回调。参照 [RK 注册入口](../../drivers/ax-driver/src/pci/fdt/rk3588/slots.rs) 阅读宏参数，上板时分别确认两个节点的回调次数和所属资源。

### 6.2 同时配置硬件窗口与软件分配器

BAR 是设备配置头里的基址寄存器。端点通过 BAR 描述所需的空间类型和大小，主机给它分配 PCI 地址。硬件 iATU 负责把出站访问送到正确的地址，软件分配器负责避免多个 BAR 占用同一段地址。只完成其中一个，设备仍可能无法访问。

以假设的 16 KiB 非预取 BAR0 为例，如果分配器选中 `0x41000000`，它占用 `0x41000000..=0x41003fff`。桥必须转发这一范围，端点启用 Memory Space，CPU 映射对应物理区间后，才能通过偏移 `0x00`、`0x08` 读取 NVMe 的 CAP、VS。若窗口两侧地址不等，应使用 `CPU基址 + (BAR总线地址 - PCI窗口基址)` 换算并检查整个范围。

[SimpleBarAllocator::alloc_memory64](../../drivers/interface/rdif-pcie/src/bar_alloc.rs) 已经允许 64 位 BAR 在适当条件下退回同一个 32 位地址池。不要把同一段 MEM32 再登记成独立的 MEM64 池，否则两个分配器可能返回重叠的地址。8 GiB 的高窗口还需要核实 DWC 版本、上限高位和跨 4 GiB 能力。无法完整编程时，拆分为支持的窗口或只发布已验证的区间。

### 6.3 发布主控并保留来源

在 `probe_firmware_host` 中，先用 `pci_iommu_map` 解析路由，初始化主控并为每个可用 MEM 范围编程 iATU，再构造 `PcieController::new(host)`。使用 `dma_coherency_from_fdt` 设置一致性，传入 IOMMU 映射，对已生效的窗口调用 `set_pcie_mem_range`，最后 `platform.register_pcie(controller)`。任何失败都不能把尚未可用的范围交给分配器。

双 Die 带来了一个单主控实验中看不到的问题。[枚举器](../../drivers/pci/pcie/src/root.rs) 的 `segment` 当前初始化为 0，[pci_host_for_endpoint](../../drivers/ax-driver/src/pci/fdt/mod.rs) 按总线范围匹配主控。两个节点都覆盖 0 到 255，即使只有一边插了盘，也可能出现多个候选。

建议从主控注册开始保存稳定的主控身份和原始 FDT 节点，枚举时让 `PciAddress` 携带独立 segment，IRQ 查找按来源节点解析，DMA 域缓存按完整设备身份区分。两边可分别表示为 `0000:01:00.0` 和 `0001:01:00.0`。这是建议的软件编号，设备树未指定该编号。各主控内部仍使用本地 BDF，不能把 segment 填进 CFG 目标或 RID。

## 7. 第五课，从寄存器读取走到磁盘读取

读 CAP 时 CPU 主动访问设备。读磁盘时，CPU 在主存准备命令，通过 BAR 中的门铃通知控制器，控制器主动访问主存。这个方向变化解释了为什么仅靠出站 iATU 无法完成磁盘读取。

### 7.1 追踪一条读命令

[ax-driver 的 NVMe 入口](../../drivers/ax-driver/src/block/nvme.rs) 使用 `DeviceType::NvmeController` 匹配设备，取得 BAR0、DMA 能力和中断资源。[nvme-driver](../../drivers/blk/nvme-driver) 处理控制器协议。先完成管理队列和 Identify，得到活动命名空间及逻辑块大小，才能构造有效的磁盘读命令。

```mermaid
sequenceDiagram
    participant Q as 队列所有者
    participant M as 主存中的队列与缓冲区
    participant S as NVMe 控制器
    participant I as 中断处理端点
    Q->>M: 映射数据缓冲区并写提交队列
    Q->>Q: 同步给设备并保证写入顺序
    Q->>S: 写 BAR0 中的提交队列门铃
    S->>M: DMA 读取命令
    S->>M: DMA 写入数据与完成队列项
    S->>I: 发出完成中断
    I-->>Q: 确认事件并通知对应队列
    Q->>M: 同步给 CPU，读取完成项和数据
    Q->>S: 更新完成队列头门铃
```

提交队列保存待执行命令，完成队列保存命令状态，数据缓冲区保存磁盘内容。CPU 需要在控制器完成前保持三者的有效期。中断处理端点只同步硬件事件，任务侧队列消费者检查完成项及状态并回收 DMA 资源。超时后若设备仍可能访问缓冲区，应保持其映射和所有权，不能直接释放重用。

### 7.2 算出设备使用的地址域

本板 DTB 给 PCI 子设备声明 `iommu-map = <0 0x29 0xff0000 0xffffff>`，此处取 Die 0。四格依次是起始请求者 ID、SMMU 引用、起始 Stream ID 和覆盖长度。用 [PciIommuMap::route](../../drivers/interface/rdif-pcie/src/lib.rs) 的规则，直连 `01:00.0` 的例子可以手算。

```text
RID = (bus << 8) | (device << 3) | function = 0x0100
SID = 0xff0000 + (RID - 0)                 = 0xff0100
```

RID 标识 PCI 请求者，SID 让 SMMU 选择对应的转换上下文。它们都不是数据缓冲区地址。NVMe 命令中填写 `DeviceDma` 返回的设备可见地址。主控节点自身的 `iommus` 使用 `0xfe0000`，不能拿它替代端点的 SID。

[PCI 探测代码](../../drivers/rdrive/src/probe/pci/mod.rs) 会在调用端点驱动之前查找 provider 并绑定域。[device_dma](../../drivers/ax-driver/src/pci/mod.rs) 也会拒绝有 IOMMU 要求却没有后端的设备。按调用顺序检查以下限制，能解释为何可能已经打印 PCI 端点却没有进入 NVMe 回调。

| 当前限制 | 对本板的影响 | 应补齐的行为 |
| --- | --- | --- |
| dev 的 PciIommuMap 拒绝超过 16 位 RID 的区间末端 | 固件声明长度为 `0xffffff`，可在主控注册前失败 | 参考开发提交，允许宽覆盖范围，仍检查起点、溢出、掩码和歧义 |
| [SMMU 适配层](../../drivers/ax-driver/src/pci/smmu.rs) 要求 dma-coherent 且只接受单实例 | 两个节点均声明 dma-noncoherent | 按 provider 分实例管理控制器、故障与域 |
| [SMMU 核心](../../drivers/iommu/arm-smmu-v3/src/hardware.rs) 要求一致性表遍历和最多 16 位 SID | `0xff0100` 无法由 16 位表达 | 读硬件能力，核对 ESWIN SID 路由、流表布局、索引和内存占用 |
| [SMMU 内存接口](../../drivers/iommu/arm-smmu-v3/src/memory.rs) 依赖一致性内存 | CPU 修改的页表或命令可能对硬件不可见 | 为流表、页表、命令队列和事件队列落实可见性与顺序保证 |

还要单独验证 NVMe 队列和数据缓冲区的缓存维护。CPU 向设备提交内容前要让设备看到写入，设备返回数据后要让 CPU 看到新内容。内存屏障负责顺序，无法单独替代非一致性平台需要的缓存维护。对照 [ESWIN 的 SMMUv3 实现](https://github.com/eswincomputing/linux-stable/blob/linux-6.6.18-EIC7X/drivers/iommu/arm/arm-smmu-v3/arm-smmu-v3.c) 核实平台处理。只改 SID 上限、删除映射或给 DTB 添加虚假的一致性声明都无法建立这些保证。

### 7.3 让完成中断回到正确的队列

现有 `probe_pci` 优先尝试 MSI-X，无法使用时尝试传统 INTx。`PciIrqRequirement::Required` 要求有效的完成中断。可以先查看端点的 Interrupt Pin 和实际路由，若端点支持 INTx，优先用它验证一次完整的读取。

[PCI FDT 解析](../../drivers/ax-driver/src/pci/fdt/mod.rs) 中的 `register_fdt_legacy_irq` 查找名为 `legacy` 的中断。本板提供 `inta` 到 `intd`，应沿 `fdt_irq_for_endpoint` 和 `interrupt-map` 解析经桥旋转后的引脚。两个 Die 的 INTA 都是 179，却属于不同 PLIC。日志至少要保留主控、父中断域、源号和目标 CPU。

若使用 MSI-X，需要核对 [MSI 适配](../../drivers/ax-driver/src/pci/msi.rs) 所需的 provider、向量分配、消息地址和数据、主控侧状态确认与分发。DTB 中的 220 是主控侧 MSI 汇总入口，不能直接填成每个 NVMe 队列的向量。Linux 对根端口能力链的修改也不能直接套到 SSD 自己的能力链。

## 8. 上板实验与故障定位

保留现有 [initramfs 启动方式](../../test-suit/starryos/board/fml13v03/boot/README.md)，让串口和 shell 独立于待调试的 SSD。`STARRY_FML13V03_BOOT_OK` 只能证明启动用例到达脚本，不能代替磁盘验证。

### 8.1 分阶段构建

先在含有主控实现的代码上使用独立配置 `test-suit/starryos/board/fml13v03/build-riscv64gc-unknown-none-elf-pcie.toml`。该文件存在于 `a041a0bfe`，原始 dev 只有[串口构建配置](../../test-suit/starryos/board/fml13v03/build-riscv64gc-unknown-none-elf.toml)。仅复制 TOML 无法提供驱动。

```toml
target = "riscv64gc-unknown-none-elf"
features = ["ax-driver/serial", "ax-driver/win2030-pcie"]
log = "Debug"
max_cpu_num = 1
```

下面的命令供实际修改 Rust 后使用。检查 Clippy 输出是否选中 RISC-V 主控组合。若要验证标准库测试，按仓库规则在提交后用 `cargo xtask test --since <基准提交>` 确认相应软件包被选中。

```bash
cargo fmt
cargo xtask clippy --package win2030-pcie
cargo xtask clippy --package eic770x-soc
cargo xtask clippy --package eic770x-pm
cargo xtask clippy --package ax-driver
cargo xtask starry build \
  --config test-suit/starryos/board/fml13v03/build-riscv64gc-unknown-none-elf-pcie.toml
```

首轮只启用主控，必要时在主控交付前增加一次诊断读取。开发提交在初始化前会解析 IOMMU map，解析失败要先修正合法性检查。等 DMA 后端与 IRQ 路由可用后，加入 `ax-driver/nvme` 和适配完成的 `ax-driver/arm-smmu-v3`，复查实际构建和加载的是同一镜像。单核实验还要确认目标 PLIC 存在可达的在线 CPU，再扩展到板级八核配置。

### 8.2 用最后一个成功结果定位

每一行只增加一种证明。排错时从第一条缺失的证据开始，保留失败之前的寄存器值。下面是预期检查项，未作为本板的真实成功日志。

| 阶段 | 通过证据 | 失败时先检查 |
| --- | --- | --- |
| P0 资源 | 两个节点各有自己的 DBI、CFG、MGMT 与资源提供者 | 功能开关、compatible、reg-names、双 cell reset |
| P1 本地访问 | MGMT 状态可解释，AUX 就绪后 DBI 可读 | 电源、复位顺序、首次 DBI 读取位置 |
| P2 链路 | 对应端口 LTSSM 进入可用状态 | 插槽供电、引脚、PERST、参考时钟、实际插盘位置 |
| P3 身份 | 有效端点 ID 与 `010802` | CFG0 目标、iATU 使能、是否需要继续遍历桥 |
| P4 寄存器 | 框架枚举得到 BAR0，CAP 和 VS 合理 | 地址池、桥转发窗口、Memory Space、主控来源与 IOMMU 绑定 |
| P5 数据 | Identify 返回命名空间与容量，已知逻辑块内容正确 | SID、DMA 地址、缓存同步、完成队列、IRQ 归属 |

最后的只读实验可以先在 Linux 上选一块内容稳定的测试盘，记录型号、容量、逻辑块大小及某个已知 LBA 的内容摘要。Starry 按相同命名空间、LBA 和字节长度读取后比对，同时核对完成状态和中断计数。不要假定每个逻辑块都是 512 字节，也无需写入分区表或切换根文件系统。

### 8.3 三道迁移练习

尝试先遮住答案。能用地址路径和所有权解释现象，就可以把这套思路迁移到下一款 DesignWare 主控。

| 问题 | 推导 |
| --- | --- |
| 换到 Die 1 直连同一型号的 SSD，读类别的地址和目标如何改变？ | CPU 物理地址变为 `0x60000008`，本地 `01:00.0` 的目标仍是 `0x01000000`。主控身份、SMMU 和 PLIC 要一起切换。 |
| 读到了 `0x20301fe1`，能否宣布发现 SSD？ | 该值是厂商代码配置的根端口 ID。检查是否读了 DBI，切到 CFG 并检查端点配置头与类别。 |
| CAP 可读，但 Identify 超时，怎样区分 DMA 和 IRQ？ | 先看 SMMU 故障与命令提交记录。若受控诊断已确认同步后的完成项有效而中断计数不变，优先查路由。若没有完成项，继续查门铃、队列地址、可见性及控制器状态。生产路径保持中断驱动。 |

完成这些练习后，可以用一句话概括主控驱动的交付物。它把一组厂商寄存器和板级资源变成可独占访问的 PCI 配置接口、可分配的地址窗口，以及可追溯到正确主控的设备身份。NVMe 驱动再借助这些资源、DMA 和中断，将一个 PCI 端点变成能够读取逻辑块的磁盘。
