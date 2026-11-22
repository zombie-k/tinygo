# 编译双车固件

在仓库根目录执行：

```bash
tinygo build -target=bluepill -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -o /tmp/arcade.elf ./firmware/arcade
```

烧录（需 SWD）：

```bash
tinygo flash -target=bluepill ./firmware/akeman
# 或
tinygo flash -target=bluepill ./firmware/arcade
```

报告每个命令的 exit code；失败时贴完整编译错误。
