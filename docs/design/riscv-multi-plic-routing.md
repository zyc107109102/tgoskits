# RISC-V 多 PLIC 中断路由

普通操作系统可以使用多个 PLIC。每个控制器实例都有自己的 `IrqDomainId`，`IrqId` 则由域和控制器本地来源号组成；两台 PLIC 上的同号 source 是两个不同的 IRQ。CPU 的 `scause`、客户机的虚拟 source ID 以及设备树中的 `interrupt-parent` 分别属于不同层次，不能用一个裸整数替代。

本设计以本机 Linux `v6.18.67` 的 `drivers/irqchip/irq-sifive-plic.c`、RISC-V PLIC Specification 1.0.0 和 FML13V03 完整实板设备树为外部参照，并记录当前工作区的实现契约。外部参照只用于核对硬件语义，不代表本仓库已经复现 Linux 的完整 IRQ 行为。

## 1. 硬件与完整设备树

已核对的完整设备树是 `os/StarryOS/configs/board/fml13v03.dtb`（与交接归档的 `eic7702-deepcomputing-fml13v03.dtb` 字节一致）：310749 字节，CRC32 `d95fb708`，SHA-256 `353e0c408ceec63306e103638cc7e4f87b79e8fdf435829a3a395bed1f5192a7`。它来自板载 Linux 的 `/boot/dtbs/6.6.92-eic7x-2025.07/eswin/eic7702-deepcomputing-fml13v03.dtb`，是通过 U-Boot 只读命令 `ext4load` 加 `md.b` 手工导出并校验的磁盘原始树；导出脚本停在 U-Boot 提示符，不执行 `booti`，因此不是自动启动后的运行时修正树。

### 1.1 双 PLIC 与 context ordinal

两个 PLIC 都使用 `sifive,plic-1.0.0`，`riscv,ndev = 520`，`riscv,max-priority = 7`，寄存器窗口均为 64 MiB。下表列出节点身份及 `interrupts-extended` 中实际有效的 S-mode external context；其他 pair 是 `0xffffffff`（即 `-1`，Linux DT binding 定义为 context 不存在），但仍占用原始 ordinal，不能过滤后重新编号。

| 控制器 | MMIO / phandle | DTS 行 | 有效 context ordinal 与 hart | 占位 ordinal |
| --- | --- | --- | --- | --- |
| PLIC0 | `0x0c000000`，`0x4000000` / `0x22` | 911–922 | 1→hart0（`0x1e`）、3→hart1（`0x1f`）、5→hart2（`0x20`）、7→hart3（`0x21`） | 0、2、4、6 = `0xffffffff` |
| PLIC1 | `0x2c000000`，`0x4000000` / `0x2e` | 7509–7520 | 1→hart4（`0x70`）、3→hart5（`0x71`）、5→hart6（`0x72`）、7→hart7（`0x73`） | 0、2、4、6 = `0xffffffff` |

Linux `v6.18.67` 的 `irq-sifive-plic.c` 也以 `of_irq_count(node)` 遍历每个 pair，保持 `context_id = i`，仅接受 `RV_IRQ_EXT`（S-mode 为 9，M-mode 为 11）并跳过非 external pair；每个 PLIC 的 `priv->lmask` 只包含该控制器覆盖的 CPU。PLIC Specification 1.0.0 定义的 context 是“某 hart 的某特权级”，PLIC 支持多播：所有 enabled target 都会收到通知，最快 claim 者获得中断；软件通过 IE 位选择 affinity。`0xffffffff` 因此只表示该 context 不存在，不表示可以删除该位置。

本项目由 `platforms/somehal/src/irq_routing.rs` 的 `parse_interrupt_pairs()` 和 `plan_plic_contexts()` 完成解析：每个 pair 占据一个 `PlicContextId` ordinal，只有 `9` 才绑定逻辑 CPU，`CpuEndpointsBuilder::bind()` 拒绝重复 CPU；`drivers/intc/riscv_plic/src/{registers,context,source}.rs` 校验 1024 source、15872 context 和实际 MMIO 窗口容量。`platforms/somehal/src/arch/riscv64/plic.rs` 每实例只解析一次，并把每实例的 CPU→context 计划冻结为逻辑 CPU→`PlicEndpoint{domain, port, context}`。`hart4` 对应 PLIC1 的 context 1，不是 context 9。两个域可以复用同一 source 编号而仍是不同 IRQ，例如两组 PCIe 传统 INTx 分别指向各自 PLIC 的 source 179–182，必须由 `IrqId` 的域身份区分。

### 1.2 内存、保留区与控制台

完整 DTB 的 `/memory` 有四个节点：两段主 DDR 各 16 GiB（`[0x80000000,0x480000000)` 与 `[0x2000000000,0x2400000000)`），以及两段各 4 MiB 的 SPRAM（`0x59000000`、`0x79000000`）。`/reserved-memory` 的静态 `no-map` 区合计 12 GiB 加 77 MiB 加 8 KiB，主要包括两个各 6 GiB 的 MMZ、两个各 4 MiB 的 SPRAM、各 32 MiB 与各 4 KiB 的 G2D 边界、1 MiB ramoops 和 4 MiB zero-device 模拟区；原始 FDT memory reservation table 为空。`linux,cma` 是 512 MiB、`reusable`、`shared-dma-pool`、`linux,cma-default` 的动态节点，没有静态 `reg`，其 `alloc-ranges` 指向 NUMA1 窗口。`someboot/src/fdt/memory.rs` 把所有 `/memory` 作为 `Free`，合并原始 reservation table 与 `/reserved-memory` 静态 `reg`，拒绝 `no-map` 与 `reusable` 同时出现，并把动态 `size` 节点留给平台；`NoMapRegions` 排除区按页向外取整并最多保存 128 个合并区间。`visit_boot_ram()` 跳过 `NoMap` 和 Device 映射，`axplat-dyn` 把 `NoMap` 发布为 `RESERVED | NO_MAP`，`axmm` 运行期页表跳过该标志。

控制台链路是 `chosen.stdout-path = "serial0:115200n8"` → `aliases.serial0` → `soc/serial@0x50900000` → PLIC0/source 100；其他 `serial@0x50910000..0x50940000` 均 disabled。`earlycon=sbi` 或串口早期输出成功不能证明 UART 接收中断已经工作。

## 2. 域、路由与单目标

IRQ 身份、CPU 端点和物理到逻辑路由是三个不同问题。`somehal/src/irq/domain.rs` 记录 domain 的设备 owner、parent 与 kind；`endpoint.rs` 记录逻辑 CPU 到硬件环境的访问入口；`route.rs` 只保存物理入口到最终逻辑叶的一对一路由。`mod.rs` 只负责初始化和公共入口，`control.rs` 在控制器锁内核对域归属与 `validate_irq`，`active.rs` 负责 claim/解析/完成。

### 2.1 域关系与一对一入口

`finalize_irq_topology()` 的顺序是：校验域层次、让架构构建并发布 CPU endpoints、冻结启动路由，然后才允许本核外中断分发。`with_intc_by_domain()` 在同一控制器锁内先验证 `Intc::domain()`，再由具体 `Intc` 原语验证 controller-local IRQ 并执行控制操作；硬中断路径不进入 rdrive，也不扫描控制面注册表。`route::bind_irq_route()` 只接受严格祖先域之间的一对一映射，要求物理端和逻辑叶都唯一；相同 pair 幂等，冲突返回 `Busy`，自身映射或无效域/编号返回 `InvalidIrq`。`freeze_boot_routes()` 发布按 domain 排序、按 hwirq 二分的只读固定切片；运行期一对一表只对具有 runtime route provider 的 GIC LPI 与 x86 MSI 域启用，读侧通过 `RouteReadGuard` 持有 Arc 条目，条目关闭时返回 `Updating` 并等待在途读者退出后再移除，`resolve_irq_route()` 对没有映射的物理入口直接返回原 ID；`parent_irq_for_leaf()` 只用于控制面反查。PLIC 不经过运行期一对一表，而是按 `IrqId{domain, source}` 直接分发。

`active::begin_irq()` 先取得架构原始 claim，再解析逻辑 ID 并按需持有 `RouteReadGuard`；`ActiveIrq::id()` 只暴露逻辑身份，原始硬件完成信息留在 `inner`/`PlicClaim`。物理 claim 始终保存原控制器和原 context/source，逻辑路由不改变硬件归属。普通宿主路径按多个 `RiscvPlic` 域分别路由；RISC-V HV 直通只支持单个宿主 PLIC 域：`platforms/axplat-dyn/src/irq/riscv64_hv.rs` 的 `unique_host_domain()` 要求按 `IrqDomainKind::RiscvPlic` 唯一解析，缺失或多实例返回 `Unsupported`，宿主 claim 槽也按 source 索引。`virtualization/axvm/src/arch/riscv64/irq/physical.rs` 的 `resolve_host_mappings()` 在申请 lease、安装路由前拒绝一个 bridge 映射到多个宿主域；普通操作系统的多 PLIC 支持不扩展成 Guest 多虚拟 PLIC 或多宿主 PLIC 直通。

### 2.2 owner、可达集合与单目标

Linux `v6.18.67` 的 `plic_set_affinity()` 从 `lmask` 与请求 mask 的交集中选一个 CPU，`plic_irq_enable()` 只在该 effective affinity 上设置 enable 位；通用 IRQ 的 managed affinity 则把目标交给内核维护，并与 housekeeping 规则相交。本项目把请求策略和硬件结果分开：`IrqRequest` 保存 `IrqPlacement::{Default, Fixed(CpuId), Prefer(CpuId)}`，平台 `IrqAffinity::{Any, Fixed(CpuId)}` 只表示最终硬件配置，`Registry` 解析结果写入 `Descriptor.global_affinity`。

| 请求策略 | 含义 | 共享线路行为 |
| --- | --- | --- |
| `Default` | 遵守平台默认路由和 housekeeping 约束；无 housekeeping 时允许保留平台默认 `Any` | 可加入已有线路，不改变实际目标 |
| `Fixed(cpu)` | 必须使用指定 CPU；不可达或离线失败 | 仅当已有目标的固定约束兼容时接受 |
| `Prefer(cpu)` | 优先首选 CPU，必要时回退到同域另一个合法单目标 | 不改变已有共享线路目标 |

已有 `Any` 线路只接受 `Default`；需要单目标的 `Fixed` 或 `Prefer` 返回 `Busy`，不能靠共享观察者把 `Any` 改成单目标。`Registry::reachable_cpus(irq)` 是只读能力查询：PLIC 从冻结的 context 集合返回可达 CPU 掩码，无法证明能力时返回 `Unsupported`。`resolve_placement()` 在框架侧取“可达 ∩ 在线 ∩ housekeeping 允许集合 − unavailable_global_targets”：`Fixed` 指定不可达 CPU 报 `InvalidCpu`，目标离线报 `CpuOffline`；`Prefer` 或存在 housekeeping 约束的 `Default` 按首选 CPU、合法默认目标、最小逻辑 CPU 的顺序选出一个 `Fixed` 目标，无候选则失败；无 housekeeping 的 `Default` 先得到平台默认 `Any` 目标，若平台提供可读的 `line_state`，以快照中的实际目标为准，只有在平台没有可编码或可读的固定目标且本请求不写亲和性时才保留 `Any`。PLIC 的 `Any` 在硬件层意味着给全部已绑定 context 置 enable 位，不能把它当作单目标；只有单目标策略或 housekeeping 约束解析出的 `Fixed` 才按单目标执行。

平台编码并不相同。APLIC 没有硬件 `Any` 编码，`Any` 按逻辑 CPU 0 编码，默认源在 `platforms/somehal/src/riscv_aia.rs` 的 `line_state()` 中报告 `Fixed(0)`；启用后屏蔽的 `Masked` 状态不能撤回已排队的 MSI，改变目标或触发模式返回 `Busy`（相同值幂等），`complete()` 只重采样电平而不重新使能，重新 `enable()` 才恢复启用。GICv2 的 `irq_set_affinity()` 只编码 `Fixed`，对 `Any` 返回 `Unsupported`。

`platforms/somehal/src/arch/riscv64/plic.rs` 的 `reachable_cpus()` 从每个实例的冻结 context 返回逻辑 CPU 集合，因此 FML13V03 上 PLIC0 的可达集合来自其 context 对应的 hart0–3，PLIC1 来自 hart4–7；逻辑 CPU 编号由启动时的 CPU 映射决定，不能直接把 hart 编号写成逻辑 CPU 编号。`target_context()` 对 `Fixed` 只接受本实例有 context 的逻辑 CPU。串口通过 `serial_irq_request()` 只声明 `Prefer(owner_cpu)`，worker 始终固定在 `owner_cpu`；目标 CPU 不在 UART 所在 PLIC 的可达集合时，框架选择同控制器另一个可达单目标，跨 CPU 继续通过寄存器 gate、SPSC、mailbox、latch 和 doorbell 唤醒 worker，不增加轮询或第二 worker。网络队列仍使用 `Fixed(owner_cpu)`，Timer/IPI 保持 PerCpu。

### 2.3 注册、迁移与失败恢复

同一全局线路的 request、迁移、启用/禁用和释放共用 `DescriptorState::{Idle, Changing, Faulted}`。`request()`/`set_affinity()` 在元数据锁内验证共享关系、目标预留和句柄有效性，在锁外执行控制器 IO 和同步；迁移先 mask，等待 `in_flight` 读者退出，更新目标后再按原 desired 状态恢复。共享追加不重编程目标，已有 `Fixed` 线路拒绝冲突的固定目标；只有整条线路的 desired 从无到有或彻底消失时才切换硬件使能。失败时按已完成的阶段回滚；恢复失败进入 `Faulted`，拒绝后续使能并报告原始错误与恢复错误。`close_global_target()` 同时检查实际目标和预留目标；`AutoEnable::No` 的注册允许建立线路快照但不提前 unmask，设备 worker 就绪后再启用。PLIC 平台保存的 `affinity_by_source`/`enabled_by_source` 只在硬件提交成功后更新，不把失败请求写入软件缓存。

首次注册和迁移在改写硬件前由 `snapshot_global()` 读取权威 `IrqLineState`；需要写固定目标或迁移而 `line_state()` 不可读时直接失败，不执行 mask 或 affinity 写。仅当 `Default` 请求保持平台默认 `Any` 且不写亲和性时，才允许用 `Any` 加直接读取的 `is_enabled()` 组成初始快照；`is_enabled()` 也不可用时仍拒绝。控制器以 `Unsupported` 拒绝屏蔽时，只有重新读取 `line_state()` 确认线路未改变才按零写拒绝处理，否则以 `StateUnknown` 隔离。迁移的 `Changing.reserved` 同时保留旧目标、请求的新目标和快照读到的实际旧目标（`Any` 覆盖全部逻辑 CPU 位），`Faulted` 沿用该集合；`close_global_target()` 对其中任一 CPU 返回 `Busy`。

## 3. Claim、完成与抢占

PLIC Specification 1.0.0 规定 priority 0 表示 never interrupt，1 是最低有效优先级；threshold 屏蔽小于等于自身的中断，0 允许所有非零优先级；相同优先级按较小 source ID 优先。PLIC 不提供跨 context 的中断抢占或嵌套，所谓先到先抢占发生在 claim 环节；项目和 Linux 都只使用 priority 1、threshold 0，没有启用多级 priority 抢占。

### 3.1 原控制器、原 context 完成

`drivers/intc/riscv_plic` 现在提供两层能力：无堆的 `PlicRegisters` 供早期初始化和 MMIO 访问，受控的 `Plic<R, S>` 端口供运行期控制和 claim 共用；`S: IrqSave` 由平台提供（RISC-V 为 `SupervisorIrqSave`），确保短事务防本核 IRQ 重入。每实例只有一个受控端口，source gate 先于 enable-word gate，word gate 只覆盖对应 enable word 的读改写，避免 completion 的临时位破坏同字相邻 source。`claim()` 验证并读取原 context 的 claim 寄存器；`complete_claim()` 取得该 source 的 source gate 后完成，若需要临时开关 enable 位还会取得对应 enable-word gate。`PlicClaim` 借用产生它的端口、原 context 和 source，不能转移到另一实例或另一 context；`try_complete()` 失败把 claim 原样返回，`Drop` 做一次 best-effort completion。`RiscvPlicClaim`/`ActiveIrq` 把这层唯一所有权沿用到宿主 trap 和 HV 延迟完成路径。

completion 在 claim 的原始 context 执行：source 在该 context 仍 enabled 时直接写 claim/complete；若已被 mask，则按 `priority=0 → fence → 临时 enable → fence → complete → fence → disable → fence → restore priority → fence` 的顺序完成。PLIC Specification 明确“completion ID 与当前 target 上 enabled 的 source 不匹配时被静默忽略”，因此这个临时 enable 是必要的；priority 置零防止临时窗口内被其他 context 抢到新请求。Linux `v6.18.67` 的 `plic_irq_eoi()` 只临时 toggle enable 位，不修改 priority；本项目的顺序是在共享端口 gate 保护下对同一问题的更严格实现。`ActiveIrq` 在 drop 时完成原后端；`AxVM` 的物理 PLIC 绑定把宿主 claim 按 `Idle → Pending → Injecting → Delivered → Completing → Idle` 管理，完成失败进入 `Retry`，`Injecting`/`Completing` 期间的 EOI 与 stop 排空都只有一个本地 owner。

物理 PLIC 直通与普通虚拟设备采用不同的电平语义。对直通物理 PLIC，无论源是 Level 还是 Edge，桥都只按每个 host claim 向 vPLIC 调用一次 `VPlicGlobal::set_pending()`，不写入持久的虚拟 `line_asserted`；Guest 完成 vPLIC claim/complete 后，桥才在原 host context 完成硬件 claim，由真实 PLIC gateway 在 completion 后重采样，若源仍有效则以新的 host claim/token 再次进入桥并再次 `set_pending()`。普通虚拟设备的真实持续电平仍经 `IrqLine` 调用 `VPlicGlobal::set_irq_line_level()` 维护 asserted 状态，并在虚拟 EOI 后由 vPLIC 根据仍为真的 `line_asserted` 重新 pending，设备拉低线路时才清除。若把物理 claim 同时模拟成持续虚拟电平，Guest EOI 的 vPLIC completion 会因 `line_asserted` 仍为真而立即重挂 pending，而桥此时尚未完成原 context 的硬件 claim 和虚拟输入清理，Guest 可能在二者之间重复认领同一 source；因此不能以虚拟电平重挂替代真实 gateway 的 completion 后重采样。

宿主侧由 `platforms/ax-plat/src/irq/riscv64_hv.rs` 的 `HostClaimSlot` 保存唯一真实 claim；AxVM 只取得不可复制的 `RiscvPlicClaimToken`（完整 host `IrqId`、slot identity、claim generation）和成功后不可复制的 `HostClaimCompletion` 凭证，不会持有 claim 本身。`HostClaimSlot::complete_claim()` 在槽位锁内进入 completing 窗口，在锁外执行硬件完成；成功后保持窗口，直到 AxVM 把对应 source 的 `ClaimPhase` 发布为 `Idle` 再调用 `acknowledge_complete()`。窗口内最多保留一个原始后继 claim，`issue_claim()` 将其存为 `successor` 并返回 `Deferred`，只有 acknowledge 才为它分配下一代 token 并重新发布；槽位未注册或已占用时到达的 claim 原样退回平台本地完成。`PhysicalIrqBridge` 的发布入口仅在 source accepting、binding 匹配且 phase 为 `Idle` 时接管 token，其他状态原样拒绝；宿主 claim 完成失败把 token 留在 `Retry`，平台完成失败恢复原 claim 并返回 token，由同一 owner 重试。

`PhysicalIrqBridge` 成功 `stop()` 后回到 `Stopped`，同一对象可以再次 `start()`；启动失败且回滚失败，或 `stop()` 失败，进入 `NeedsStop`，后续 `start()` 被拒绝，只能重试 `stop()`。`stop()` 关闭 ingress 后按逆序屏蔽本桥启用过的 source、等待 route 读者退出、停止 worker、排空并重试桥仍持有的 claim、清除其拥有的 vPLIC 输入，最后移除路由并释放 host lease；失败保留尚未清理的 route、token 或 lease 供重试。该清理依赖同一个 `Arc<VPlicGlobal>` 实例：bridge 在构造时固定持有该引用且没有换绑接口，`VPlicGlobal::reset_source()` 只清除目标 source 的 pending、active、line_asserted，保留 guest enable/priority/threshold 和其他 source；因此同一 bridge 与同一 vPLIC 的 stop→start 重启后，旧 EOI 不会完成新一代 claim。这不表示完整 VM manager 的每次重启必然复用同一 bridge 或 vPLIC 实例。

### 3.2 抢占与并发边界

在 RISC-V 平台，`claim_external_irq()` 根据当前逻辑 CPU 查已冻结的 endpoint，claim 后不再查询 rdrive 或域注册表；`axplat-dyn::IrqIf::handle()` 每次处理一个 claim，`ActiveIrq` 返回前完成，随后才允许 IRQ-return preemption；这与 Linux 在单个 chained handler 内循环 claim 到 0 的组织方式不同，但都保证同一 source 在 completion 前不会再被 gateway 转发。claim 路径直接读取冻结端口的 claim 寄存器；completion 会取得该 source 的 source gate，涉及 enable word 修改时再取得 word gate，控制面的 enable/disable/affinity 使用同一组 `PlicGates` 和 `IrqSave`。这些 gate 只覆盖单次寄存器事务，不等待在途 handler、上层回调或其他 CPU；硬中断入口不查 rdrive、不分配，也不扫描全局路由。宿主与 Guest 之间转交的是不可复制 token 和唯一 claim 所有权，不允许用 guest 虚拟 source 反查宿主 `IrqId`。

## 4. QEMU 回归与验收边界

QEMU 回归用于固定双 PLIC 的路由、迁移和完成契约，实体板验证另行记录。下面的用例描述可检验的行为契约和边界；其结论只适用于实际执行的提交与环境。

### 4.1 plic0-uart-rx 三轮

`test-suit/arceos/rust/src/plic0_uart_rx.rs` 使用双 socket、双 PLIC 的 QEMU 拓扑，要求运行时控制台是带硬件 IRQ 的 `NS16550 UART`，并校验 `domain.owner` 等于设备树 `interrupt-parent` 对应的控制器设备。观察者以 `IrqPlacement::Default` 注册为 shared action，只记录 CPU 掩码与中断计数，不改变共享线路目标。

宿主不再由测试名或人工逐轮输入控制；最终配置化输入脚本由 `test-suit/arceos/rust/cases/plic0-uart-rx/qemu-riscv64.toml` 中的三个 `serial_input_steps` 与 `serial_checks`/`serial_rx` 实现组成。配置通过完整行匹配 `PLIC0_SERIAL_RX_READY`、`PLIC0_SERIAL_RX_READY_2`、`PLIC0_SERIAL_RX_READY_3` 后分别以 `raw = true` 发送 `Z`、`Y`、`X`（不附加换行）。`scripts/axbuild/src/execution/serial_checks/mod.rs` 按行消费并保留同块剩余输出，超时或 QEMU 提前退出会取消并等待对端释放 socket；`scripts/axbuild/src/test/normal/arceos/serial_rx.rs` 负责连接生命周期和失败清理。三轮分别验证：首轮不手工改目标，注册阶段已选出一个 PLIC0 可达的 socket0 CPU；第二轮通过注册句柄 `set_affinity(handle, Fixed(second_target))` 迁到另一个 socket0 CPU；第三轮请求 socket1 的不可达 CPU 返回 `InvalidCpu` 且原目标、可达集合不变，随后 `X` 仍由第二轮目标接收。每轮都检查 effective affinity、单一 CPU 掩码、恰好一个 `RxFlag::Normal` 字节和中断计数增量；claim completion 失败会让后续轮次无法到达并失败。

### 4.2 virtio-plic-routing

`test-suit/arceos/rust/src/virtio_plic_routing.rs` 在 PLIC1 上验证另一域：注册共享 VirtIO block IRQ 前，`reachable_cpus()` 必须恰好覆盖 socket1 的逻辑 CPU，且不包含 socket0；`unique_domain(IrqDomainKind::RiscvPlic)` 返回 `Ambiguous`，防止 HV 或裸 source 静默选错控制器；注册后再次查询可达集合不变。`effective_affinity()` 返回 `Fixed` 时才检查其目标属于 socket1；返回 `Any` 时不把它当作单目标。实际投递 CPU 掩码单独断言为非零且不超出 socket1 掩码，每个读请求另行断言产生新的 IRQ 计数并在超时前完成；请求缓冲由 `read_request(queue)` 通过 `queue.dma()` 返回的该队列 DMA 设备身份分配，而不是从全局限制推断设备。该用例与 `plic0-uart-rx` 分别覆盖双控制器路由、连续 claim/complete 和观察者不迁移线路。

### 4.3 验证范围与未验证项

验证结论按 QEMU 与实体板分层记录。FML13V03 历史归档中，2026-12-07 曾在旧 `PERCPU_BASE` 机制下以单 CPU 进入 shell；2026-12-11、12-14、12-16 的归档工作区使用完整 DTB 启动过 8 个 CPU（`/proc/cpuinfo` 和 online 集合为 0–7，shell 输出 `STARRY_FML13V03_BOOT_OK`/`STARRY_FML13V03_SHELL_OK`，`MemTotal` 约 20,689,712–20,740,688 kB）。这些记录只证明当时归档工作区；高地址/NUMA1 物理内存的实际分配读写、PLIC1 外设中断投递、实体板连续串口收发、完整页表切换和 HV 真实设备直通需要独立验证，不能由 `MemTotal`、双 PLIC 注册或 QEMU 结果替代。
