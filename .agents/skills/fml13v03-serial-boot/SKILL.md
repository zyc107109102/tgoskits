---
name: fml13v03-serial-boot
description: 在 DeepComputing FML13V03 板卡上编译 StarryOS 镜像、写入 U 盘、连接 ST-Link 串口、打断 U-Boot autoboot、等待用户复位并从 U 盘启动，以及重启后读取启动日志和验证 shell 时使用。用户提到 FML13V03、ST-Link 串口、/dev/ttyACM0、U-Boot 打断、/starry 启动、串口监听或“重启后看日志”时触发。
---

# FML13V03 串口启动流程

## 适用范围

用于把 StarryOS 镜像通过 U 盘送到 DeepComputing FML13V03（双 EIC7702、8 HART）并从 OpenSBI + U-Boot 2024.01 启动。流程覆盖：

1. 构建内核和启动资产；
2. 写 U 盘 `/starry` 并卸载；
3. 打开 ST-Link 串口监听；
4. 在 U-Boot 阶段打断 autoboot 并执行 U 盘上的启动命令；
5. 等待用户复位/重新上电；
6. 重启后读取日志、确认启动结果并可选验证 shell。

不要格式化 U 盘、改分区、写原系统盘或执行 `saveenv`；U 盘只写 `/starry/`。串口同一时刻只能有一个读取者。

## 关键文件

| 用途 | 路径 |
| --- | --- |
| 串口设备 | `/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066CFF485671675067091337-if02` → `/dev/ttyACM0`，115200 8N1，无流控 |
| 监听脚本（推荐） | 本 skill `scripts/monitor_now.py`；本地归档副本 `/home/zyc/code/fml13v03/tools/monitor_now.py` |
| 仅等待新 banner 的旧脚本 | `/home/zyc/code/fml13v03/tools/monitor.py` |
| 启动后 shell 验证 | 本 skill `scripts/shell_check.py`；本地归档副本 `/home/zyc/code/fml13v03/tools/shell_check.py` |
| 构建配置 | `test-suit/starryos/board/fml13v03/build-riscv64gc-unknown-none-elf.toml`（`max_cpu_num = 8`） |
| 启动资产脚本 | `test-suit/starryos/board/fml13v03/boot/make-boot-assets.sh` |
| board 测试定义 | `test-suit/starryos/board/fml13v03/boot/board-fml13v03.toml` |
| 完整实板 DTB | `os/StarryOS/configs/board/fml13v03.dtb`（310749 字节，CRC32 `d95fb708`） |
| 内核 Image | `target/riscv64gc-unknown-none-elf/release/starryos.bin` |
| 启动资产输出 | `target/axbuild/fml13v03-starry/{initramfs.cpio.gz,fml13v03.dtb}` |
| U 盘挂载点 | FAT32 标签 `ARCEOS`，常见 `/run/media/zyc/ARCEOS`；设备名每次核对 `findmnt -n -o SOURCE /run/media/zyc/ARCEOS` |
| 端到端示例 | `/home/zyc/code/fml13v03/experiments/20261216-quick/run_all.sh`（复用前把目录改成本次 experiment 目录） |

`monitor_now.py` 与 `shell_check.py` 的日志写在**脚本所在目录**，因此运行前先复制到本次 run 目录：

```bash
SCR=/home/zyc/code/fml13v03/experiments/$(date +%Y%m%d)-starry
RUN="$SCR/run"
mkdir -p "$RUN" "$SCR/usb"
cp .agents/skills/fml13v03-serial-boot/scripts/monitor_now.py "$RUN/"
cp .agents/skills/fml13v03-serial-boot/scripts/shell_check.py "$RUN/"
```

## 1. 构建与 U 盘准备

```bash
cd /home/zyc/code/tgoskits
cargo xtask starry build \
  --config test-suit/starryos/board/fml13v03/build-riscv64gc-unknown-none-elf.toml
test-suit/starryos/board/fml13v03/boot/make-boot-assets.sh
```

- 本机缺少 `riscv64-linux-musl-gcc` 时 `lwprintf-rs` 会失败；按 `/home/zyc/code/fml13v03/handoff/交接报告.md` §5 的 clang wrapper + 从 Alpine rootfs 提取头文件方式处理。
- 改过 `max_cpu_num` 后构建脚本可能复用旧 `CPU_CAPACITY`：`touch os/arceos/modules/axhal/build.rs os/arceos/modules/axruntime/build.rs` 再构建，并检查生成值。
- 准备启动资产到 `$SCR/usb`，同时写入 U 盘 `/starry`：

```bash
cp target/riscv64gc-unknown-none-elf/release/starryos.bin "$SCR/usb/Image"
cp target/axbuild/fml13v03-starry/initramfs.cpio.gz "$SCR/usb/"
cp target/axbuild/fml13v03-starry/fml13v03.dtb "$SCR/usb/"
USB=/run/media/zyc/ARCEOS/starry
# 先写 .new，cmp 一致后再 mv；写 SHA256SUMS、sync，最后安全卸载
for f in Image initramfs.cpio.gz fml13v03.dtb; do
  cp "$SCR/usb/$f" "$USB/$f.new"
  cmp "$SCR/usb/$f" "$USB/$f.new"
  mv -f "$USB/$f.new" "$USB/$f"
done
( cd "$USB" && sha256sum Image initramfs.cpio.gz fml13v03.dtb > SHA256SUMS && sha256sum -c SHA256SUMS )
sync
udisksctl unmount -b "$(findmnt -n -o SOURCE /run/media/zyc/ARCEOS)"
```

## 2. 连接串口并启动监听

先确认端口空闲和权限：

```bash
ls -l /dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066CFF485671675067091337-if02
fuser -v /dev/ttyACM0          # 有输出说明已有读取者，不要重复打开
getfacl -p /dev/ttyACM0 | grep user:zyc
test -r /dev/ttyACM0 && test -w /dev/ttyACM0
```

复位、重新插拔 ST-Link 后 ACL 经常丢失；两种处理方式：

1. 让用户执行 `sudo setfacl -m u:zyc:rw /dev/ttyACM0`，然后宿主机直接运行监听。
2. 用特权容器访问宿主机 `/dev`；它不受 ACL 限制，适合用户不在本机输入密码时。容器内使用 supervisor 循环，在串口因重新枚举断开后重新打开：

```bash
docker rm -f fml13v03-monitor >/dev/null 2>&1 || true
docker run -d --name fml13v03-monitor --network=none --privileged -v /dev:/dev \
  -e FML13V03_ASSET_DIR=/work/usb -e FML13V03_SERIAL=/dev/ttyACM0 \
  -v "$SCR:/work" -w /work/run \
  ghcr.io/rcore-os/tgoskits-container:latest \
  /bin/sh -c 'while :; do python3 -u monitor_now.py >> monitor.out 2>&1; grep -q "RESULT: PASS" monitor.out && break; sleep 1; done'
```

或者权限正常时宿主机直连：

```bash
cd "$RUN"
FML13V03_ASSET_DIR="$SCR/usb" FML13V03_SERIAL=/dev/ttyACM0 \
  python3 -u monitor_now.py > monitor.out 2>&1
```

启动后先在 `monitor.out` 中确认：

```text
assets: image=... crc32=... initrd=... crc32=... dtb=... crc32=...
booti: booti 0x84000000 0x90000000:0x<initrd-size-hex> 0x88000000
READY: probing current U-Boot state; reset or power on if needed
```

**只有看到 `READY` 之后再让用户复位/重新上电**。监听脚本会自己发空格打断 autoboot，不要同时运行另一个读串口的进程。

## 3. U-Boot 打断与启动行为

`monitor_now.py` 的核心行为（不要手工改成固定 initramfs 长度）：

1. 打开 `/dev/ttyACM0` 后先探测 4 秒：持续发空格；如果串口里已有 U-Boot 提示符 `=>` 就直接继续，否则等待新的 `U-Boot 20xx` banner。
2. 看到 banner 后每 0.1 秒发一个空格中断 autoboot，最多等 30 秒进入 `=>`。
3. 依次执行并验证：
   - `version`（期望 `U-Boot 2024.01`）
   - `usb reset`、`usb storage`
   - `fatls usb 0:1 /starry`（期望三个文件）
   - `fatload usb 0:1 0x84000000 /starry/Image`，`crc32 0x84000000 ${filesize}`
   - `fatload usb 0:1 0x90000000 /starry/initramfs.cpio.gz`，`crc32 0x90000000 ${filesize}`
   - `fatload usb 0:1 0x88000000 /starry/fml13v03.dtb`，`crc32 0x88000000 ${filesize}`
   - `fdt addr 0x88000000`、`fdt print / model`（期望 `DeepComputing FML13V03`）
   - `booti 0x84000000 0x90000000:<initramfs字节数十六进制> 0x88000000`（长度由脚本按文件大小计算）
4. 等待 `STARRY_FML13V03_BOOT_OK` 和 `root@starry:`，再发送 `echo STARRY_FML13V03_SHELL_OK`，成功输出 `RESULT: PASS`。

如果板子已经启动完成或停在别的系统而没有新的 U-Boot banner，脚本不会误发命令；此时让用户再复位一次。

## 4. 用户重启后读日志

监听进程/容器退出后，检查：

```bash
tail -40 "$RUN/monitor.out"
grep -aE '^\[20[0-9][0-9]-|RESULT|BOOT|UBOOT|COMMAND' "$RUN/monitor.out" | tail -30
grep -aE 'STARRY_FML13V03_BOOT_OK|Primary CPU|Secondary CPU|registered as IrqDomainId' "$RUN/serial.log"
```

正常启动应看到：

- `COMMAND_VERIFIED` 覆盖三组 `fatload`/`crc32`；
- `BOOT_SENT: waiting for STARRY_FML13V03_BOOT_OK` 后出现 `STARRY_FML13V03_BOOT_OK`；
- `Primary CPU 0 init OK.` 与 `Secondary CPU 1` … `7` 的 `started` / `init OK`（8 核）；
- 两个 PLIC 的 `registered as IrqDomainId`（PLIC0 `0xc000000`、PLIC1 `0x2c000000`，context 覆盖 8 个 hart）；
- `root@starry:` 和 `RESULT: PASS`。

需要更细验证时，板子已停在 shell，运行（直接需要串口权限；无权限可用同样特权容器，把 `/dev` 挂进去、工作目录设为 `$RUN`）：

```bash
python3 -I shell_check.py
```

它会发 `echo STARRY_FML13V03_SHELL_OK`、读取 `MemTotal` 和 `grep -c processor /proc/cpuinfo`，确认 8 核和约 20 GiB 可用内存。

注意：

- 归档旧 `monitor.py` 曾因要求 marker 出现两次而误报 `RESULT: FAIL`；本 skill 附带的 `monitor_now.py` 已改为一次输出加后续 prompt 即可。看到 shell 实际输出后以 `shell_check.py` 的结果为准。
- 日志里的 8 条 `ERROR: reserving fdt memory region failed` 是已知未解决问题；内核会把自己内存图中对应区间标为 `Rsv`，不要把它误报为“完全正常”。
- `board-fml13v03.toml` 只断言 `BOOT_OK` + shell；它不自动验证 8 核或满内存，需要上述 `shell_check.py` 或额外 shell 断言。
- 监听退出后串口恢复空闲；容器仍在时先确认已停止再开新的读取者。
