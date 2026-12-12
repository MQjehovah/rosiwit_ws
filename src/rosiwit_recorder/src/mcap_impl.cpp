// SPDX-License-Identifier: Apache-2.0
// mcap C++ is a single-header library: the implementation is emitted into
// exactly one translation unit by defining MCAP_IMPLEMENTATION.
// If you build without lz4/zstd available, add -DMCAP_COMPRESSION_NO_LZ4 /
// -DMCAP_COMPRESSION_NO_ZSTD to the compile definitions.
#define MCAP_IMPLEMENTATION
#include <mcap/writer.hpp>
#include <mcap/reader.hpp>
