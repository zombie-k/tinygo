# 编译双车固件（构建 / 尺寸 / 测试 / 烧录）

在仓库根目录执行。

## 构建 + 尺寸

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
```

预算：Flash ≤63,000B、RAM ≤12,288B。最终实测：AkeMan 37,736/4,316（Flash
余量 25,264）；Arcade 34,216/4,316（余量 28,784）。`-size short` 不计
TinyGo 堆上的 OLED `Device`（约 2.1KB）；实际 RAM 估算约 6.4KB。两车均用
`Sleep` 10ms 网格（OI-10 已关闭）。

## Host 单元测试

```bash
go test -count=1 \
  ./firmware/internal/control \
  ./firmware/internal/comm \
  ./pkg/protocol \
  ./pkg/textfmt \
  ./firmware/internal/drivers/motor \
  ./firmware/internal/drivers/oled \
  ./firmware/internal/drivers/oled/fb \
  ./firmware/internal/drivers/servo \
  ./firmware/internal/drivers/mpu6050 \
  ./firmware/internal/drivers/ps2/buttons \
  ./host/internal/link
```

基线：207 个 Go 测试 + 33 个 Python 测试（desktop/bluetooth/gui）。

## 上位机 / 蓝牙

```bash
go build ./host/ioctl ./host/pi4b ./host/gamepad
python3 -m py_compile host/desktop/*.py host/bluetooth/*.py host/gui/*.py
python3 host/desktop/main.py --self-test
python3 host/bluetooth/btctl.py --self-test
python3 -m unittest discover -s host/desktop -p 'test_*.py'
python3 -m unittest discover -s host/bluetooth -p 'test_*.py'
python3 -m unittest discover -s host/gui -p 'test_*.py'
```

## 外设示例（可选）

```bash
scripts/build-examples.sh   # 8 个示例构建到 /tmp
```

示例接线/判据见 `firmware/examples/README.md`；不参与两车生产固件。

## 烧录（SWD，一次一辆车）

```bash
tinygo flash -target=bluepill ./firmware/akeman
# 或
tinygo flash -target=bluepill ./firmware/arcade
```

## 报告

- 逐条给出命令与 exit code；失败时贴完整编译错误。
- 贴出两车 `code/data/bss/flash/ram` 尺寸并对照预算；若任一车余量明显下降
  必须说明原因。
- 只在实车执行后报告实车结果；构建/测试通过不等于实车验证。
