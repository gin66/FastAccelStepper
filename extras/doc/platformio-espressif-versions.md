# PlatformIO ESP32 Platform — Release / ESP-IDF / Arduino Cross-Reference

Version mapping extracted from https://github.com/platformio/platform-espressif32/releases.

## Version Table

| PlatformIO | ESP-IDF | Arduino Core | Arduino's underlying IDF | Key Notes |
|---|---|---|---|---|
| **9.0.0** | **v6.1.1** | **v4.0.0** | **v6.1.1** | 29 new boards, Arduino 4.x (major API break), initial C5/H2 support, Python 3.15, toolchain 15.2.0+20251204 |
| **8.0.0** | **v6.1** | **v3.3.12** | **v5.5.5** | 72 new boards, Arduino 3.x (major API break), esptool 5.4, Arduino toolchain 14.2.0+20260121 |
| **7.1.x** | v6.1.0 | v2.0.17 | v4.4.7 | 7.1.1–7.1.3 bug fixes only |
| **7.1.0** | **v6.1.0** | v2.0.17 | v4.4.7 | First IDF 6.1 support |
| **7.0.1** | **v6.0.1** | v2.0.17 | v4.4.7 | |
| **7.0.0** | **v6.0.0** | v2.0.17 | v4.4.7 | Major IDF 6.0, toolchain 15.2.0 |
| **6.13.0** | **v5.5.3** | v2.0.17 | v4.4.7 | Toolchain 14.2.0+20251107 |
| **6.12.0** | **v5.5.0** | v2.0.17 | v4.4.7 | CMake 3.30, Secure Features |
| **6.11.0** | **v5.4.1** | — | — | ROM ELF package added |
| **6.10.0** | **v5.4.0** | v2.0.17 | v4.4.7 | Toolchain 14.2.0 |
| **6.9.0** | **v5.3.1** | v2.0.17 | v4.4.7 | |
| **6.8.1** | — | — | — | Debug print fix |
| **6.8.0** | **v5.3.0** | **v2.0.17** | — | Arduino 2.0.17 support |
| **6.7.0** | **v5.2.1** | **v2.0.16** | v4.4.7 | Toolchain 13.2.0 |
| **6.6.0** | **v5.2.1** | **v2.0.14** | — | LTO via GCC wrapped ar/ranlib |
| **6.5.0** | **v5.1.2** | **v2.0.14** | — | |
| **6.4.0** | **v5.1.1** | **v2.0.11** | — | ESP32-C6 initial support |
| **5.4.0** | **v4.4.5** | **v2.0.6** | — | |
| **6.3.2** | **v5.0.2** | **v2.0.9** | — | Strict Python deps |
| **6.3.1** | **v5.0.2** | **v2.0.9** | — | urllib3 fix |
| **6.3.0** | **v5.0.2** | **v2.0.9** | — | |
| **6.2.0** | **v5.0.1** | **v2.0.8** | — | esptoolpy 4.5.1 |
| **6.1.0** | **v5.0.1** | **v2.0.7** | — | |
| **6.0.1** | **v5.0.0** | **v2.0.6** | — | Python deps handling |
| **6.0.0** | **v5.0.0** | **v2.0.6** | — | **Major IDF 5.0**, GCC 11.2.0 |
| **5.3.0** | **v4.4.3** | **v2.0.6** | — | Toolchains 8.4.0r2-patch5 |
| **5.2.0** | **v4.4.2** | **v2.0.5** | — | |
| **5.1.1** | **v4.4.1** | **v2.0.4** | — | |
| **5.1.0** | **v4.4.1** | **v2.0.4** | — | Prebuilt bootloader merge |
| **5.0.0** | **v4.4.1** | **v2.0.3** | — | ESP-based debug probes |
| **4.4.0** | — | — | — | PIO Core 6.0 compat |
| **4.3.0** | — | **v2.0.3** | — | |
| **4.2.0** | — | **v2.0.2** | — | CMSIS-DAP debug |
| **4.1.0** | — | **v2.0.1** | — | Toolchain 8.4.0-patch3 |
| **4.0.0** | — | **v2.0.0** | — | Dynamic toolchain, Simba/Pumbaa deprecated |
| **3.5.0** | **v4.3.2** | — | — | |
| **3.4.0** | **v4.3.1** | — | — | |
| **3.3.2** | — | — | — | |
| **3.3.1** | — | — | — | |
| **3.3.0** | **v4.3** | — | — | **ESP32-C3** support |
| **3.2.1** | **v4.2.1** | — | — | |
| **3.2.0** | — | **v1.0.6** | — | |
| **3.1.1** | — | **v1.0.5** | — | |
| **3.1.0** | — | **v1.0.5** | — | |
| **3.0.0** | **v4.2** | — | — | **ESP32-S2** support |
| **2.1.0** | — | — | — | |
| **2.0.0** | **v4.1** | — | — | ESP32-S2 Beta |
| **1.12.4** | — | — | — | |
| **1.12.3** | — | — | — | |
| **1.12.2** | **v4.0.1** | — | — | |

## Key Observations

1. **Arduino 2.x runs on ESP-IDF v4.4.7** regardless of which ESP-IDF version
   the platform uses directly. When you select `framework = arduino` with
   Arduino core 2.x, you get Arduino on top of IDF v4.4.7, even if the
   platform's native ESP-IDF is v6.x. Arduino core 3.x (8.0.0) is instead
   based on IDF v5.5.5, and Arduino core 4.x (9.0.0+) on IDF v6.1.1.

2. **IDF version jumps** (major platform releases):
   - **6.0.0** → ESP-IDF 5.0 (major API break)
   - **7.0.0** → ESP-IDF 6.0 (major API break)
   - **7.1.0** → ESP-IDF 6.1
   - **8.0.0** → still ESP-IDF 6.1, but switches to Arduino core v3.3.12
     (IDF v5.5.5) — a major Arduino API break. No ESP-IDF 7.x yet.
   - **9.0.0** → ESP-IDF 6.1.1, and switches to Arduino core v4.0.0
     (IDF v6.1.1) — another major Arduino API break.

3. **Arduino core versions** progressed from v1.0.x → v2.0.x → v3.3.x →
    v4.0.x, with v4.0.0 being the latest as of 9.0.0.

4. **Toolchain progression**: GCC toolchains went from 8.4.0 → 13.2.0 → 14.2.0 →
    15.2.0 across the releases. 8.0.0 uses 14.2.0+20260121 for Arduino, while
    9.0.0 uses 15.2.0+20251204 for both Arduino and ESP-IDF.

5. **ESP32 chip support expansion**:
   - Original ESP32 → ESP32-S2 (3.0.0) → ESP32-C3 (3.3.0) → ESP32-C6
     (6.4.0) → ESP32-H2 and ESP32-C5 (9.0.0)

6. **ESP32-H2 needs 9.0.0+** on the official `espressif32` platform: it is the
   first release that ships the `esp32-h2-devkitm-1` board for both Arduino and
   ESP-IDF. Older platforms require the pioarduino fork for H2.
