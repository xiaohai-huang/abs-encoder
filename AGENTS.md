# AGENTS.md

Firmware for a battery-free multi-turn absolute encoder on an STM32F103C8Tx (Cortex-M3, 72 MHz from 8 MHz HSE × PLL9). Active peripherals: SPI1, SPI2, I2C1, TIM2, GPIO — four MT6701 absolute encoders (User Labels CSN1..CSN4), two per SPI bus. Multi-turn position is decoded from coprime gear tooth positions (`docs/architecture.md`), so the firmware keeps no persistent state — the four MT6701s are the only source of truth. TIM2 (1 kHz update interrupt) is the sample clock; the DWT cycle counter is the µs clock. I2C1 is the host port: the device acts as an I2C slave (address 0x50) serving the position register map (`docs/i2c.md`).

## Layout

- `Core/` — application code (CubeMX-generated `main.c`, `spi.c`, `i2c.c`, `tim.c`, `gpio.c`, IT/MSP files)
- `App/` — hand-written C++11 application logic (classes + `constexpr`; compiled with `-fno-exceptions -fno-rtti -fno-threadsafe-statics`), split by hardware dependency:
  - `hal.h` — the only interface the logic depends on: `class Hal` (virtual SPI byte exchange + CS, µs clock, busy-wait delay, and the short critical section used to publish the I2C snapshot) and `extern Hal& hal` (the backend instance) — grblHAL-style HAL
  - `mt6701.h/.cpp` — MT6701 SSI protocol layer (`class Mt6701`, stateless): 24-bit frame decode, status validation, retries; CRC-6 validation, X^6+X+1 per datasheet §7.8.2 — see `docs/MT6701.md`. All calls are indexed by `EncoderRole` — `Sun` is the input shaft, `Gear1..3` the driven gears (wiring: Sun/Gear1 on SPI1 via CSN1/CSN2, Gear2/Gear3 on SPI2 via CSN3/CSN4 — the `_encoderWiring` table in `hal_stm32.cpp`)
  - `gear_config.h` — compile-time mechanical config and role-indexed types: `enum class EncoderRole`, the `RoleArray<T>`/`GearAngles` sample type, plus the `GearConfig` `constexpr` namespace (input + driven tooth counts, turn-field width, slew limit); changing gears = edit this header, rebuild, reflash
  - `gear_decode.h/.cpp` — absolute multi-turn decode (`class GearDecoder`): the constructor validates the geometry; the first sample after construction/`Reset` is the absolute CRT solve over the three gear residues, later samples track the continuous de-rotated tooth position (advances `InputTeeth` teeth per input turn) against the candidate turn counts within `GearConfig::MaxTurnsDelta`, so a small mechanical error at a tooth-slot boundary cannot flip the decode; a sample with no consistent candidate is rejected as a misread, tracking stays on the last accepted turn count, and the map publishes the rejected CRT decode flagged invalid. No storage; the only state is the last accepted turn count, one tooth-position reference per driven gear, and whether a sample has been seen
  - `i2c_pos.h/.cpp` — I2C slave host port (`class PositionRegister`, shared `positionRegister` instance): the decoded position as one combined 27-bit count (`turns·16384 + angle`), a one-byte status (bit0 = valid, bits 1..4 = per-encoder read health), a 16-bit sample counter, the constant full-scale count (`MaxPosition`, register 0x07, derived from `gear_config.h` so a host scales against this build's real range), each gear's own measured angle (register 0x0B, one uint16 per `EncoderRole` — the raw per-wheel readings, for bring-up) and a per-wheel read-diagnostics block (register 0x13, 8 bytes per `EncoderRole`: failure cause — magnetic vs no-valid-frame —, the raw MT6701 status, saturating per-cause failure counters, and the seq of that wheel's last failure); pure logic (no HAL). The whole snapshot (position, status, counter, angles, diagnostics) is published under a short HAL critical section and copied once by the address-match read, so a transaction never mixes samples; wire protocol in `docs/i2c.md`
  - `app_entry.h/.cpp` — the only C-compatible surface (`extern "C"` `AppInit` / `AppProcessSample` / `AppReset`): owns the firmware's sample state and decoder instance, called from the CubeMX-generated C `main.c` (`AppReset` re-arms the decoder and clears the map; the sim GUI uses it to re-sync after an arbitrary shaft jump). The first absolute fix requires a complete sample — all four reads successful — because a failed read holds the previous (at boot, zero) angle and decoding that mix would latch a bogus reference; once a fix exists, an isolated failed read is decoded from the held angles and only clears the valid bit
  - `hal_stm32.cpp` — STM32 backend (`class Stm32Hal`): SPI1 + SPI2, role-keyed `_encoderWiring` wiring table binding each `EncoderRole` to its CSN pin and SPI bus, DWT µs clock, and the I2C1 slave transport (own address applied at runtime, EV/ER interrupts, listen-IT callbacks); the only firmware file that touches STM32 HAL
- `sim/` — PC build of the same `App/` logic (test only, not in the firmware build); layout and commands in `sim/README.md`:
  - `hal/hal_sim.cpp` — PC backend (`class SimHal`: QPC clock on Windows, `steady_clock` on POSIX; SPI bridged to the fake chips)
  - `model/mt6701_slave_sim.h/.cpp` — simulated MT6701 speaking the real 24-bit SSI frame (`class Mt6701SlaveSim`), with fault/CRC injection controls; frames are built by `Mt6701::EncodeFrame`, so the layout cannot drift from the driver. Also models one input shaft and the gear train (`SetShaftPosition`/`AdvanceShaft`) so all four wheels move together
  - `model/gear_train_sim.h` — header-only mechanical plant (one input-shaft position → the four wheel angles via `AnglesAt`), shared by the chip simulator, the harness and the unit test
  - `common/check.h` — check macro/counters/summary shared by the two test binaries
  - `common/sim_control.h` — fault-injection state and helpers shared by the console and GUI
  - `common/sim_util.h` — shared role-name/parse and little-endian register helpers for the console and GUI
  - `tests/test_integration.cpp` — check-based integration harness (shaft model → SSI read path → decode → I2C register map, including a moving shaft)
  - `tests/test_gear_decode.cpp` — standalone unit test of `GearDecoder` (links only `App/gear_decode.cpp`, no simulated hardware); uses the same plant via `gear_train_sim.h`
  - `tools/console_main.cpp` — stdin console (`make console`): place/move the modelled shaft, read chips, run `AppProcessSample`, dump the register map, inject faults
  - `tools/gui_main.cpp`, `tools/gui_page.h` — localhost web GUI (`make gui`, http://127.0.0.1:8080/): gear-train view, shaft slider/play, decoded position, chips, register diagnostics and fault injection over a tiny embedded HTTP server; the browser page lives in its own header
  - `Makefile` (`make run`) — builds and runs the two test binaries; `make console`/`make gui` build the two tools
- `Drivers/` — STM32F1xx HAL + CMSIS (vendor code, don't hand-edit)
- `multi-turn-absolute-encoder.ioc` — STM32CubeMX project; source of truth for peripheral config
- `docs/MT6701.md` — MT6701 datasheet summary (Rev 1.8); the protocol layer is verified against it
- `docs/architecture.md` — battery-free multi-turn design (coprime gear tooth-position tracking: 13-tooth input gear driving 17/19/23-tooth gears, each with its own MT6701; 7,429-turn absolute range)
- `docs/i2c.md` — I2C host port spec (slave address, register map, transactions)
- `docs/i2c-host-guide.md` — host-side integration guide (wire walk-through, STM32 HAL example code)
- `docs/pcb-design-guide.md` — hardware-side contract for the PCB (pin map/netlist, power, MT6701 circuit, gear-axis placement, routing, BOM, fab, bring-up over I2C)
- `STM32F103XX_FLASH.ld` — linker script (referenced by the `Makefile`)
- `startup_stm32f103xb.s` — startup assembly
- `Makefile` — authoritative firmware build: Debug/Release, GCC flags, OpenOCD `flash` target
- `.vscode/c_cpp_properties.json` — C/C++ IntelliSense include paths, defines and compiler path
- `CMakeLists.txt`, `CMakePresets.json`, `cmake/` — CubeMX may generate these on demand; unused (the `Makefile` is the build system actually used) and gitignored — do not rely on them being present

## Build

The root `Makefile` is the firmware build. It needs `arm-none-eabi-gcc/g++` on
`PATH`; set `GCC_PATH` to a toolchain's `bin` directory if it is not on `PATH`:

```sh
make                                      # Debug -> build/Debug/awesome-abs-encoder.elf
make CONFIG=Release                       # Release -> build/Release/...
make flash                                # build Debug + program via OpenOCD/ST-Link
make clean
```

In VS Code, `Ctrl+Shift+B` runs the `build` task; the `flash` task programs via
OpenOCD; `F5` starts the Cortex-Debug launch config (OpenOCD/ST-Link, and it
runs `build` first). Outputs (`.elf`/`.hex`/`.bin`/`.map`) land in
`build/<Config>/`; `build/` is gitignored. There is no separate CLI flash
script beyond `make flash`.

Build flags: C11 + C++11, `-fno-exceptions -fno-rtti -fno-threadsafe-statics
-fno-unwind-tables`, `-Wall`, newlib-nano, `-lm`, function/data sections,
`--gc-sections`, `-funsigned-char`; Debug = `-Og`, Release = `-Os`. The
`Makefile` globs `Core/Src/*.c`, `Drivers/STM32F1xx_HAL_Driver/Src/*.c` and
`App/*.cpp`, plus `startup_stm32f103xb.s`.

### PC test build (sim/)

`App/` logic (Mt6701 + GearDecoder + PositionRegister) is compiled against the sim backend and the fake MT6701 chip — same source, no firmware needed:

```
cd sim && make run        # host g++: system compiler on Linux/macOS,
                          # MinGW-w64 on Windows
cd sim && make console    # console: move the shaft, read chips, run samples
cd sim && make gui        # web GUI: http://127.0.0.1:8080/
```

Exit code 0 = all checks pass. CRC-6 validation is always on.

## CubeMX regeneration rules

Code under `Core/` is regenerated from the `.ioc`. Any manual code must live inside `/* USER CODE BEGIN x */ ... /* USER CODE END x */` blocks — anything outside them is overwritten on regeneration. New user source files, include paths, and defines go in the `Makefile`; its wildcards cover `Core/Src/`, `Drivers/STM32F1xx_HAL_Driver/Src/` and `App/`. Don't put hand code in `Core/` outside USER CODE blocks — put it in `App/`. Keep `sim/` out of the firmware build (the `Makefile` does not reference it); files there are PC-only.

## Gotchas

- The four CSN pins (User Labels CSN1..CSN4) are configured as push-pull outputs initialized **HIGH** (deselected) via `PinState` in the `.ioc` (high speed); `hal.Init()` also raises them defensively before the first frame. Keep referencing them by label — CubeMX regenerates `CSNx_Pin`/`CSNx_GPIO_Port` from the labels.
- The I2C slave address is applied at runtime: generated `i2c.c` keeps `OwnAddress1 = 0`, `hal_stm32.cpp` re-inits with `PositionRegister::Address` in `hal.Init()`. The `I2C1_EV/ER_IRQHandler` stubs live in the file-level USER CODE block of `stm32f1xx_it.c` (the `.ioc` has no I2C1 NVIC lines) — if you enable those lines in CubeMX, delete the stubs. PB6/PB7 are open-drain; the bus needs external pull-ups.
- Only `app_entry.h` is C-compatible — `Core/Src/main.c` must not include the other App headers (they are C++: classes, references, constexpr). The generated C code talks to the application exclusively through the `extern "C"` `AppInit`/`AppProcessSample` bridge.
- The CMake files are a CubeMX byproduct (gitignored and untracked; CubeMX may recreate them on every code generation). The `Makefile` is the build system; if CMake is ever run, `cmake --preset Debug` writes to `build/Debug` and would clobber the Makefile artifacts, so avoid it.
- C/C++ IntelliSense is configured by `.vscode/c_cpp_properties.json`, which deliberately sets no `compilerPath` so no machine-specific path is tracked: each machine supplies the toolchain via the project-local, gitignored `.vscode/settings.json` (`C_Cpp.default.compilerPath`). No `compile_commands.json` or `.clangd` is needed.
- The VS Code tasks rely on `arm-none-eabi-*` being on `PATH` (e.g. the toolchain's `bin` directory added from the shell profile). For a different toolchain, put its `bin` on `PATH` or pass `GCC_PATH` to `make`; update the local `.vscode/launch.json` GDB path and the `C_Cpp.default.compilerPath` in `.vscode/settings.json`. `.vscode/launch.json` and `.vscode/settings.json` are gitignored; `.vscode/tasks.json` and `.vscode/c_cpp_properties.json` are tracked — keep local absolute paths out of the tracked files.
- `.clang-format` is Microsoft-based: 4 spaces, Linux brace style, `SortIncludes: false`, no column limit. Match it for new code.
- Commit messages follow Conventional Commits: `type(scope): description`, e.g. `fix(encoder): correct SPI read timing` or `feat(core): add raw mode`. One line, imperative mood.
