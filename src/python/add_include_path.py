Import("env")

# 把工程 include 目录放进 SCons 的 CPPPATH，而不是放在 build_flags 的 -I 里。
# 原因：pioarduino 走 ESP-IDF 构建时会把 build_flags 透传给 IDF 组件，
# 导致 ELRS 的 include/common.h 抢在 IDF wpa_supplicant 的 common.h 之前被匹配，
# 进而报 "Arduino.h: No such file or directory"（IDF 内 419 个文件受影响）。
# CPPPATH / CCFLAGS 只作用于 SCons 编译阶段，不会污染 IDF。
env.Append(CPPPATH=["$PROJECTSRC_DIR/include"])

# 同理，-include target/Unified_*.h 也不能放在 build_flags 里，
# 否则 IDF 的 .c 文件会被强制包含 ELRS 的目标头（并因找不到而中断编译）。
flags = env.get("BUILD_FLAGS", [])
joined = " ".join(flags) if isinstance(flags, list) else str(flags)
if "TARGET_RX" in joined:
    env.Append(CCFLAGS=["-include", "target/Unified_ESP_RX.h"])
elif "TARGET_TX" in joined:
    env.Append(CCFLAGS=["-include", "target/Unified_ESP32_TX.h"])
