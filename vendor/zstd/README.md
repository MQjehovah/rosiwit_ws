# vendor/zstd

- 上游：https://github.com/facebook/zstd
- 版本：commit `49cf51799ea051457f57243527aa2058f999f005`（2026-10-05）
- 内容：只归档编码侧 `lib/common`、`lib/compress` 与 `zstd.h`/`zstd_errors.h`
  （写 MCAP 只需要压缩，不需要解压/字典）
- 许可：BSD-3-Clause（见 `LICENSE`）
- 编译：由 `src/mcap_recorder/CMakeLists.txt` 以 `XXH_NAMESPACE=ZSTD_`、
  `ZSTD_MULTITHREAD=0` 编成静态库；系统装了 libzstd-dev 时优先用系统库
