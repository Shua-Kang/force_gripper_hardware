# FlexiTac firmware

Both FlexiTac Nanos run `32_16_fast.ino` from
[FlexiTac/FlexiTac_Hardware_Repo](https://github.com/FlexiTac/FlexiTac_Hardware_Repo)
at commit `9cf98bf5329c9d43cb1f46f7d598410693f2beac`. It is not copied here because the
upstream repo has no license; `./fetch.sh` downloads that exact version and patches in a
side byte after the header (`SIDE_LEFT` -> `'L'`, `SIDE_RIGHT` -> `'R'`).

- 16 x 32 scanned (12 rows wired), 2 Mbaud, frame = `0xAA 0x55 'L'|'R'` + 512 uint8 bytes, ~94 frames/s
- Use `tools/visualize_sensors.py`; the upstream viewer `fast_32_16.py` expects frames
  without the side byte

Flash: `bash tools/flash.sh flexitac_left` or `bash tools/flash.sh flexitac_right` (fetches automatically).
