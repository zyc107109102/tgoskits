# FML13V03 内置键盘接入 StarryOS 的适配计划

目标是让 FML13V03 启动 StarryOS 后，用户能直接用笔记本自带的键盘输入命令，在内置屏幕上看到回显和执行结果。保留串口用于调试，沿用[现有屏幕输出路径](fml13v03-starry-display-console.md)。首版只要求识别开机时已连接的内置键盘，后续再扩展热插拔和 Weston 输入。

## 1. 确认内置键盘接在哪条总线上

先找出按下字母键时真正产生事件的设备。USB HID 是优先排查的方向。只有确认键盘挂在板载 USB 控制器上，才需要做第 2 节的 ESWIN 适配。

### 1.1 现有硬件线索

U-Boot 的 `In: serial,usbkbd` 表明输入列表包含 USB 键盘驱动，无法据此判断内置键盘对应哪个设备。可以拔掉外接键盘和无线接收器，保留启动 U 盘，在 U-Boot 提示符下用内置键盘输入 `usb tree` 和 `usb info`，记录能否输入及枚举出的 HID 接口。

[板卡设备树](../../os/StarryOS/configs/board/fml13v03.dtb)还在 `spi@50814000/ec@0` 下声明了 `keyboard-controller`。它的兼容串是 `google,cros-ec-keyb-switches`。Linux 的 [`cros_ec_keyb_probe()`](https://github.com/torvalds/linux/blob/master/drivers/input/keyboard/cros_ec_keyb.c) 对这个匹配只注册按钮和开关，跳过键盘矩阵。电源键或合盖事件不能证明普通字母键也经由这条 SPI 链路上报。

### 1.2 用实际按键定位设备

在这台笔记本的 Linux 系统中查看输入设备列表，根据 `Name`、`Phys` 和 `Handlers` 选出候选节点。用实际编号替换命令中的 `eventN`，逐个运行 `evtest`，按下并松开内置键盘的 A、左 Shift 和 Enter，结束后查看对应的设备路径。

```sh
cat /proc/bus/input/devices
evtest /dev/input/eventN
readlink -f /sys/class/input/eventN/device
lsusb -t
```

以能稳定产生 `KEY_A`、`KEY_LEFTSHIFT` 和 `KEY_ENTER` 按下与释放事件的节点为准。沿 sysfs 父设备路径找到总线和驱动，记录结果，避免把触控板、快捷键接口或同一复合设备的其他接口当成主键盘。

- 若路径经过 USB，记录控制器地址、Hub 端口链、设备 VID/PID 和接口号。再用 `lsusb -v -d VID:PID` 核对接口是否支持 HID Boot Keyboard，以及中断 IN 端点地址和报文长度。
- 若路径指向 EC、I²C 或其他总线，按 Linux 实际绑定的驱动确认传输协议、中断来源和键码表。用对应设备驱动接入第 3 节的输入事件层，跳过 DWC3 和 USB HID 工作。

## 2. 接管键盘所在的 USB 控制器

如果确认是板载 USB HID，优先复用 `crab-usb` 的 xHCI 后端、Hub 枚举和传输机制。需要补的是 ESWIN Win2030 的平台初始化，以及 DWC3 进入主机模式后与通用 xHCI 后端的衔接。

### 2.1 划分平台适配范围

设备树描述了四个 `eswin,win2030-dwc3` 父节点，子节点为 `snps,dwc3`，地址分别为 `0x50480000`、`0x50490000`、`0x70480000`、`0x70490000`。首版只调通第 1 节定位到的实例。控制器由设备树描述，可独立于 PCIe 主桥适配推进。

| 现有实现 | 复用方式与待补工作 |
| --- | --- |
| [通用 xHCI MMIO 探测](../../drivers/ax-driver/src/usb/xhci_mmio.rs) | 参考资源映射和主机注册。其匹配项只有 `generic-xhci` 和 `xhci-platform`，直接启用 `xhci-mmio` 无法匹配本板节点。 |
| [Rockchip DWC3 探测](../../drivers/ax-driver/src/usb/dwc.rs)与 [DWC3 初始化](../../drivers/usb/usb-host/src/backend/kmod/dwc/mod.rs) | 现有 `DwcNewParams` 依赖 Rockchip PHY 参数。分离通用 DWC3 主机初始化和厂商 PHY 操作，ESWIN 路径按本板资源初始化。 |
| [USB 主机后端](../../drivers/usb/usb-host/src/backend/kmod/mod.rs)与 [USBHost](../../drivers/usb/usb-host/src/host.rs) | 复用 `new_xhci`、`probe_devices()` 和端点传输，避免重复实现 xHCI 环和 USB 枚举。 |
| [Starry usbfs](../../os/StarryOS/kernel/src/pseudofs/usbfs/mod.rs) | 通过 `PlatformUsbHost` 注册主机，沿用现有中断处理、设备发现和接口占用机制。 |

### 2.2 分步验证主机

先对照板厂 Linux 或 U-Boot 的初始化顺序，确认哪些资源已由固件配置、哪些需要 Starry 重新设置。每一步都应有独立的观测结果，便于区分控制器、传输和键盘协议故障。

1. 在 `ax-driver` 增加 ESWIN 平台探测，并在[板卡构建配置](../../test-suit/starryos/board/fml13v03/build-riscv64gc-unknown-none-elf.toml)启用。解析父节点时钟、复位、引脚、供电和 HSP CSR，核对子节点的寄存器范围、UTMI 配置和主机模式。先读回有效的 DWC3 标识和 xHCI 能力寄存器。
2. 根据子节点的 `interrupt-parent` 和中断说明符解析对应 PLIC 域。核对 `dma-noncoherent`、`dma-ranges` 和 `iommus`，确认设备可访问的 DMA 地址、缓存同步和 SMMU 映射，再启动控制器。用一次 xHCI 命令完成及其实际中断验证收发路径。
3. 让 usbfs 枚举根端口和中间 Hub，在 `/dev/bus/usb` 核对键盘身份和接口。连续冷启动验证，检查是否依赖 U-Boot 手动执行 `usb reset` 才能工作。

## 3. 将键盘事件送入本地终端

当前 shell 从活动串口对应的 `/dev/console` 读取字节。屏幕镜像负责输出，`/dev/input/eventN` 提供按键事件。计划在输入事件层分发按键，让本地终端和图形程序各自使用合适的输入格式。

```mermaid
flowchart LR
    K[内置键盘驱动] --> I[标准按键事件]
    I --> E[evdev]
    E --> W[Weston / libinput]
    I --> M[本地控制台键位映射]
    M --> T[活动 TTY 行规程]
    U[串口输入] --> T
    T --> S[Shell]
    S --> D[现有屏幕输出]
```

### 3.1 从 HID 报告生成按键事件

确认 USB 路径后，先让[usbfs 设备句柄](../../os/StarryOS/kernel/src/pseudofs/usbfs/mod.rs)转发[设备租约](../../os/StarryOS/kernel/src/pseudofs/usbfs/manager.rs)已有的 `interrupt_in`。由 usbfs 统一管理接口占用和断开，复用或提取 [usb-keyboard](../../drivers/usb/usb-device/hid/keyboard/src/lib.rs) 的报告解析逻辑，避免 `KeyBoard::new()` 再次占用同一接口。

若接口支持 Boot Keyboard，显式选择 Boot 协议，提交中断 IN 请求，收到报告后继续提交下一次请求。比较前后报告中的物理键位和修饰位，生成 Linux `EV_KEY` 按下与释放事件，每批以 `SYN_REPORT` 结束。若设备只支持 Report 协议，依据报告描述符处理 Report ID 和字段布局，不能固定按 8 字节解释。

### 3.2 处理设备发现时序与唤醒

[`ax_input::take_inputs()`](../../os/arceos/modules/axinput/src/lib.rs) 在启动时一次性取走设备列表，USB 枚举可能晚于这一步。首版可在板卡启用内置键盘时预先注册一个输入端点，等目标接口枚举完成再绑定事件来源。键盘缺失时串口仍应正常进入 shell，完整的动态增删设备留到热插拔阶段。

USB 控制器的中断由主机处理。键盘报告完成后，需要通知 [EventDev](../../os/StarryOS/kernel/src/pseudofs/dev/event.rs) 唤醒阻塞的 `read` 和 `poll`，避免重复注册控制器中断。验证时先让读者阻塞，再按一次键，确认无须第二次按键就能读到首个事件。

### 3.3 复用终端行规程

在 Starry 控制台侧按键位布局把按下事件转换为字节，和[串口输入](../../os/StarryOS/kernel/src/pseudofs/dev/tty/serial.rs)一起送入[现有行规程](../../os/StarryOS/kernel/src/pseudofs/dev/tty/terminal/ldisc.rs)。首版采用美式键位，支持字母、数字、符号、Shift、Ctrl、Tab、回车、退格和方向键。回车发送 `\r`，上方向键发送 `\x1b[A`，Ctrl+C 发送 `0x03`，由行规程按终端设置处理回显和信号。

控制台与 evdev 应从同一批事件分别接收输入，避免两个消费者争抢队列。切换到图形会话时停用本地键盘到 shell 的转发，防止桌面输入同时执行后台命令。调试串口继续可用。

## 4. 分阶段验收

先用实板确定总线，再并行验证平台驱动和通用输入逻辑。若确认是 USB，可用 QEMU 的 xHCI 加 `usb-kbd` 验证 HID 到终端的链路，关闭虚拟键盘等其他输入源，避免把串口或 VirtIO 的输入误判为 USB 成功。

| 阶段 | 通过条件 |
| --- | --- |
| 硬件定位 | 内置键盘实按产生对应事件，能从事件节点追溯到控制器及接口。 |
| 驱动收包 | Starry 实板冷启动后能收到与按下、松开对应的原始报告或扫描码，空闲时无需忙轮询。 |
| 标准输入事件 | 阻塞读取 `eventN` 能及时返回，Shift+A 组合键释放后再按 A 不残留 Shift 状态。 |
| 本地交互 | 不从串口发送字符，用内置键盘输入 `echo FML13` 并回车，内屏独立显示结果行 `FML13`。验证退格、方向键和 Ctrl+C 中断 `sleep 30`，再从串口执行命令确认调试通道仍可用。 |

首版以实板本地交互通过为完成条件。QEMU 可以验证通用键盘逻辑，ESWIN 的供电、DMA、中断路由和内部 Hub 拓扑仍需在 FML13V03 上验证。
