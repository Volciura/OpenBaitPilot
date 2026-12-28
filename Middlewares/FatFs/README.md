# FatFs R0.12c

Source: STM32Cube_FW_F4_V1.28.3, `Middlewares/Third_Party/FatFs/src`.
The license and copyright notice by ChaN are retained in `ff.c` and `ff.h`.

The imported sources use normalized line endings. In `integer.h`, `LONG` and
`DWORD` use fixed-width 32-bit types so host tests and STM32 agree. The local
`ffconf.h` selects one 512-byte-sector volume, short filenames and no exFAT
or formatting support in firmware.

CubeIDE scans Core and Drivers. `Core/Src/fatfs_volume.c` includes `ff.c` once.
Do not compile `ff.c` a second time. `Core/Src/sd_disk.c` implements the disk
interface. See the [boat log documentation](../../docs/BOAT_LOGS.md).
