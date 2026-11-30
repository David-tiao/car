# Linux GCC migration (initial build only)

Target STM32F407VET6. Original Keil source list and GPIO, PID, timing, protocol and application logic are unchanged. GCC startup is from the existing CMSIS tree. Flash 512 KiB, main SRAM 128 KiB; CCM is unused initially. HSE_VALUE=8000000U across the GCC build. Hard-float ABI, C99, full newlib with nosys specs; ARMCC binary equivalence and runtime behavior are NOT_RUN. Debug optimization differs from Keil.

Build in this directory: `cmake --preset debug && cmake --build --preset debug`.
No automatic flash, push, or main-branch merge. Before any hardware attach or flash, physically disconnect actuator power, preserve the original firmware, and verify the actual hardware and symbols. Do not halt a powered moving robot.
