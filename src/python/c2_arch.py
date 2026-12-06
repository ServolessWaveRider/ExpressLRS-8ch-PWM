Import("env")

# ESP32-C2 只有 RV32IMC（无 F/D/A），而 riscv32-esp-elf-gcc 的默认是 rv32imafdc。
# 编译期必须指定正确 -march；链接期同样必须指定，否则会从默认 multilib 里
# 取到带硬件浮点的 libstdc++，运行到第一条浮点指令就 Illegal instruction。
_flags = env.get("BUILD_FLAGS", [])
_joined = " ".join(_flags) if isinstance(_flags, list) else str(_flags)

if "PLATFORM_ESP32_C2" in _joined:
    arch = ["-march=rv32imc_zicsr_zifencei", "-mabi=ilp32"]
    env.Append(CCFLAGS=arch)
    env.Append(LINKFLAGS=arch)
