# PLIC0 中断接收回归

## 1. 真实接收链路

`plic0-uart-rx` 在双 PLIC QEMU 机器上启动 ArceOS，要求运行时控制台为带硬件 IRQ 的 `NS16550 UART`。
用例从运行时解析结果取得串口 IRQ，确认其 domain 的 owner 就是该串口固件 `interrupt-parent`
（QEMU DTB 中 `interrupt-controller@c000000`）对应的控制器设备，而不是第二段 PLIC。串口运行时
通过 `serial_irq_request()` 以 `AutoEnable::No`、共享和 `IrqPlacement::Prefer(owner_cpu)` 注册
IRQ，worker 固定在 owner CPU，IRQ 只解析到一个可达 CPU。

宿主按 `qemu-riscv64.toml` 的 `serial_input_steps`，在识别完整行标记后分别发送原始字节：看到
`PLIC0_SERIAL_RX_READY` 发送 `Z`，看到 `PLIC0_SERIAL_RX_READY_2` 发送 `Y`，看到
`PLIC0_SERIAL_RX_READY_3` 发送 `X`；`raw = true` 表示不附加换行。首轮不手工修改目标，后两轮
通过观察者自己的注册句柄执行受控迁移和拒绝检查，最后把线路目标还原并在关闭、释放观察者后
打印成功标记。用例同时：

1. 通过 `console::take_input()` 返回的 `TaskConsoleInput::read()` 阻塞接收三轮输入，每轮要求恰好
   一个 `RxItem::Byte`，其 `RxFlag` 为 `Normal` 且字节分别等于 `Z`、`Y`、`X`。
2. 注册一个 `IrqPlacement::Default` 的 shared IRQ 观察器；它只记录 PLIC 实际投递该 UART IRQ 的
   逻辑 CPU 与累计次数，不改变共享线路目标。每轮开始和读取后都调用 `irq::synchronize_irq()`，
   再清空统计或采样，确认读取期间 observer 已完成。
3. 第一轮不调用迁移接口，断言 `irq::effective_affinity()` 返回单一的 `Fixed` 目标、该 CPU 属于
   `irq::reachable_cpus()` 与 socket0，收到的字节、CPU 掩码和中断计数增量都对应这个目标。
4. 第二轮用观察者自己的注册句柄调用 `irq::set_affinity(handle, IrqPlacement::Fixed(second_target))`
   迁到 socket0 的另一个合法 CPU；断言有效目标、实际投递 CPU 掩码只包含新目标且字节 `Y` 对应的
   中断计数继续增加，证明旧生产者已排空且控制器完成迁移。
5. 第三轮通过同一句柄请求 `IrqPlacement::Fixed(foreign_cpu)`，目标取自 socket1、不在本控制器
   `reachable_cpus()` 中；断言返回 `InvalidCpu`，有效目标与可达集合保持不变，随后注入的 `X`
   仍由第二轮目标接收且计数继续增加。
6. 结束前通过同一句柄把线路目标还原为初始目标，再 `disable_irq()`、`free_irq()` 观察者；成功后
   打印 `ARCEOS_RISCV_PLIC0_UART_PASSED`。

上述断言按每次中断的实际投递使轮询回退、错误 PLIC、错误 CPU 集合、未实际迁移、越界假成功、
丢失 completion 和字节或错误标志异常都会让用例失败：运行时串口初始化失败时没有活动控制台；
UART 落到 PLIC1 时 domain owner 或 socket0 断言不符；轮询接收时观察者 CPU 掩码为 0 且计数不增；
迁移未生效时该轮掩码与目标 CPU 不符；非本控制器 CPU 被接受时 `InvalidCpu` 断言不成立；第一次
claim 未完成时后续轮次无法通过 IRQ 路径到达并增加计数；无效迁移若改变目标，会在有效目标与
可达集合断言处失败。

有效目标在注册观察者之后才读取，本用例也不比较观察者注册前后的硬件计数，因此它验证的是注册后
中断实际投递到哪个 CPU、观察者是否收到以及计数是否增加，不证明观察者注册阶段没有写控制器。
共享追加、冲突注册拒绝和同目标注册的零硬件写入由 `irq-framework` 的 fake ops
`write_calls()` 断言覆盖，避免把注册后的结果误当作注册前未编程的证据。

### 1.1 主 CPU 不在 PLIC0 的拓扑

`-smp 4,sockets=2,cores=2` 与两个 NUMA node 使 PLIC0 只覆盖 socket0 的两个 hart。OpenSBI 的冷启动
hart 由固件竞争决定，可能属于 socket1。串口运行时只声明 `IrqPlacement::Prefer(owner_cpu)`，不再
在注册前写控制器亲和性，也没有 RISC-V 专用回退分支；worker 始终固定于 boot CPU。框架在目标
CPU 首次上线前保留候选，真正上线后再检查实际目标，最终为共享线路选定一个 PLIC0 可达 CPU。
跨 CPU 投递继续通过寄存器门、SPSC、mailbox、latch 和 doorbell 唤醒固定 worker。

用例自身不依赖冷启动 hart 落在哪个 socket：socket0 CPU 集合由 `cpu_id_to_idx(0/1)` 从本次启动的
映射推导，首轮有效目标必须是 socket0 的单个可达 CPU，两种排列下字节、掩码、计数和迁移断言都
成立；boot CPU 属于 socket1 时覆盖首选不可达后的回退路由，因此不要用启动日志内容判定用例通过。

## 2. 执行条件

用例按 Rust suite 的 batch/case 声明和 Cargo feature 接入，仅列入 riscv64 矩阵，并复用本目录的
`qemu-riscv64.toml`。宿主需要 Linux，以便 QEMU socket chardev 的日志沿既有 success/failure 匹配
链路传播，并按 `serial_input_steps` 注入原始字节；不使用 GDB 或客户机测试钩子。

该用例保留独立启动批次：它必须把 `-serial` 后端替换为宿主注入的 chardev，而 `virtio-plic-routing`
使用 `mon:stdio` 且成功标记为 `ARCEOS_RISCV_PLIC_ROUTE_PASSED`。独立批次避免把 VirtIO 路由
证据与串口注入 fixture 绑在同一次运行的恢复规则上。

```bash
cargo xtask arceos test qemu --arch riscv64 --test-group rust --test-case plic0-uart-rx --list
cargo xtask arceos test qemu --arch riscv64 --test-group rust --test-case plic0-uart-rx
```

QEMU 配置以 `ARCEOS_RISCV_PLIC0_UART_PASSED` 作为成功标记，外层还要求 `ArceOS test suite run OK!`；
`panic` 或 `ARCEOS_TEST_FAIL` 按失败匹配处理。

## 3. 缺陷敏感度

- 把 UART 的 `interrupt-parent` 改指第二段 PLIC，domain owner、可达集合或 socket0 目标断言失败。
- 在 boot CPU 属于 socket1 的启动排列中让串口注册绕开 `Prefer` 解析并固定到不可达 boot CPU，
  运行时控制台无法建立，用例在活动控制台或初始目标断言处失败。
- 共享观察者注册若被实现为重新编程目标，QEMU 的有效目标读取发生在注册之后，且用例未比较
  注册前后的硬件计数，不能保证仅凭实际投递断言发现同目标重写或改写为另一个合法 socket0 CPU。
  `irq-framework` 的 fake ops 测试以 `write_calls()` 为空断言共享追加、冲突注册拒绝和同目标
  注册不写硬件；QEMU 侧按实际投递的 CPU 掩码、计数增量和字节确认最终生效的目标。
- 只轮询而不注册 IRQ，观察者 CPU 掩码为 0 且中断计数不增，用例失败。
- 把注入字节、错误标志或帧数改错，`RxItem::Byte`、`RxFlag::Normal` 或数量断言失败；把迁移目标
  或计数增量改错，CPU 掩码、有效目标或计数断言失败。
- 接受 socket1 的越界目标或让失败迁移改变原目标，第三轮 `InvalidCpu`、有效目标与后续 `X`
  接收断言失败。
