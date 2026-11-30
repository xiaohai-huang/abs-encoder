# sim — PC simulation and tests

Host-side build of the `App/` logic against a simulated gear train and four
MT6701 SSI slaves. Nothing here is part of the firmware build: the same
`App/` sources are compiled unchanged against the PC HAL backend.

## Layout

| Path | Purpose |
| --- | --- |
| `hal/hal_sim.cpp` | `Hal` backend for the host: SPI bridged to the fake chips, monotonic µs clock |
| `model/gear_train_sim.h` | Header-only mechanical plant: one shaft position → the four wheel angles |
| `model/mt6701_slave_sim.h/.cpp` | Fake MT6701 chips (real 24-bit SSI frame via `Mt6701::EncodeFrame`), shaft model and fault injection |
| `common/check.h` | Check macro, counters and summary for the test binaries |
| `common/sim_control.h` | Fault-injection state/helpers shared by the console and GUI |
| `common/sim_util.h` | Role names/parsing and little-endian register helpers |
| `tests/test_integration.cpp` | Integration harness: shaft → SSI → decode → I2C register map |
| `tests/test_gear_decode.cpp` | Decoder unit test (no HAL, no fake chips) |
| `tools/console_main.cpp` | stdin console |
| `tools/gui_main.cpp`, `tools/gui_page.h` | Localhost web GUI and its embedded browser page |

## Build and run

From this directory:

```sh
make run        # build and run the two test binaries (exit 0 = all pass)
make console    # interactive console (type `help`)
make gui        # web GUI at http://127.0.0.1:8080/
make clean
```

`make` uses `g++` by default (`CXX=...` overrides); MinGW-w64 works on
Windows. Build products land in `build/`, which is gitignored. The GUI takes
an optional port argument: `./build/enc-gui 8081`.

## Test coverage

- `test-gear-decode` links only `App/gear_decode.cpp`; every sample is a
  `GearAngles` tuple built from `GearTrainSim::AnglesAt`, so the decoder is
  exercised without the SPI or I2C layers.
- `test-integration` links the full `App/` stack (`Mt6701`, `GearDecoder`,
  `PositionRegister`, `AppProcessSample`) and the fake chips, checking the
  SSI read path, fault handling, a moving shaft and the byte layout of the
  I2C register map.

## Fault injection

Both tools expose the same controls through `common/sim_control.h`:
`track` (loss of track), `field` (raw Mg status), `crc` (corrupt CRC) and
`stuck` (MISO held high). The console prints the result; the GUI mirrors the
state in its JSON API. The chips are also driven mechanically
(`SetShaftPosition`/`AdvanceShaft`), so all four wheels move together.
