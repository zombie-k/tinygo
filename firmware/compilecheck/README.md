# compilecheck

临时编译检查 app：只做 blank import，确保 `firmware/internal/` 下的包能被
TinyGo 针对 `bluepill` 编译通过。

**仅编译检查，不烧录。**

```bash
tinygo build -target=bluepill -size short -o /tmp/compilecheck.elf ./firmware/compilecheck
```

后续新增内部驱动包时，在此追加对应的 `_ "..."` blank import。
