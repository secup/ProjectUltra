# miniz 3.1.2

The files in [SHA256SUMS](SHA256SUMS) come unchanged from the
[upstream release](https://github.com/richgel999/miniz/releases/tag/3.1.2) at
[`77d0dce8627735138c51770d1799a1ef48f2117d`](https://github.com/richgel999/miniz/tree/77d0dce8627735138c51770d1799a1ef48f2117d).
See [LICENSE](LICENSE) for the MIT terms. Run `sha256sum -c SHA256SUMS` in this directory
to check the files. The local attributes preserve upstream line endings.

The link module uses raw DEFLATE for individual items. The static target compiles the
compressor, decompressor and their support functions in `miniz.c` as C++. Upstream
`miniz.h` includes `miniz_zip.h` unconditionally. Archive support, stdio, time and
zlib-style APIs are disabled. CMake generates `miniz_export.h` in the build tree.
