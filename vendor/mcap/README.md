# vendor/mcap

第三方源码，按上游原始版本归档，不在这里打补丁。

- 上游：https://github.com/foxglove/mcap
- 版本：commit `34daf9ad03ca980cb27f20e86382313d0b0e09b1`（2026-10-28），mcap C++ 2.2.0
- 内容：仅 `cpp/mcap/include/mcap/`（header-only 的 C++ 写入器）
- 用途：`src/mcap_recorder` 写 MCAP 文件；实现由 `src/mcap_recorder/src/mcap_impl.cpp`
  在一个编译单元里 define `MCAP_IMPLEMENTATION` 生成
- 许可：MIT（见 `LICENSE`）

## 更新方式

```bash
git clone --depth 1 https://github.com/foxglove/mcap /tmp/mcap
rsync -a --delete /tmp/mcap/cpp/mcap/include/mcap/ vendor/mcap/include/mcap/
cp /tmp/mcap/cpp/mcap/LICENSE vendor/mcap/LICENSE
```

压缩后端（`lz4` / `zstd`）**没有** vendored：它们是系统库，CMake 找不到开发包时
会自动关闭对应压缩方式（仍然能编译、能录包，只是不压缩）。
