# vendor/lz4

- 上游：https://github.com/lz4/lz4
- 版本：commit `0abbf9f346b029529a7bec7c9a2e7f5595e2b5e2`（2026-10-31）
- 内容：`lib/lz4.c`、`lz4hc.c`、`lz4frame.c`、`xxhash.c` 及对应头文件
- 许可：BSD-2-Clause（见 `LICENSE`）
- 编译：由 `src/mcap_recorder/CMakeLists.txt` 编成静态库；系统装了 liblz4-dev
  时优先用系统库
