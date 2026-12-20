# 编译四套生产固件

在仓库根目录执行统一构建脚本（自动清理 CGO 环境变量、校验 TinyGo F103 TIM1 补丁、并应用 4KB 栈 target）：

```bash
./scripts/build.sh
```

烧录（默认 ST-Link SWD 200kHz；支持 `--uart` 串口 Bootloader）：

```bash
./scripts/flash.sh ./firmware/app/akeman
./scripts/flash.sh ./firmware/app/arcade/enc
./scripts/flash.sh ./firmware/app/arcade/tt
./scripts/flash.sh ./firmware/app/follow
```

运行全仓主机测试与协议一致性检查：

```bash
./scripts/test.sh
```

报告每个命令的 exit code；失败时贴完整错误输出。
