# Linux GCC compatibility (unified integration candidate)

Target STM32F407VET6. Same 51 C source paths as the existing Keil MDK
project; startup assembly is the existing CMSIS GCC template. Main
firmware logic and hardware parameters are unchanged in this checkpoint;
only the two existing Motor.h references have matching case. Flash 512 KiB,
main SRAM 128 KiB (CCM unused), HSE 8 MHz, Cortex-M4 hard-float, C99, newlib
nosys. ARMCC binary equivalence, real board behavior and flash NOT_RUN.

In a clean shell with an existing ARM GCC, CMake and Ninja toolchain:

```bash
cd STM32F4 && cmake --preset debug && cmake --build --preset debug
```

Default output `build/debug` is ignored and isolated by checkout. For the
workplace artifact root, use an explicit per-checkout output directory
(`cmake --preset debug -B PATH` and `cmake --build PATH`); do not reuse
another checkout's CMake cache. The original Keil project remains unchanged.
The CI ELF/HEX/BIN/MAP are integration candidates, not validated flash
images. No automatic flashing, physical motion or shared dependency install.
