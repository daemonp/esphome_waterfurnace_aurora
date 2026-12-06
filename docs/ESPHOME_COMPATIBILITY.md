# ESPHome Compatibility

The component is not vendored: it compiles against whatever ESPHome release is
installed. CI (`.github/workflows/ci.yml`) installs the newest stable
(`pip install esphome`) and the newest beta (`pip install --pre esphome`) on
every push, so each pull request is built against both.

## Tested versions

| ESPHome | Channel | Result |
| --- | --- | --- |
| 2026.11.2 | stable (PyPI) | unit tests pass; config valid; ESP32 Arduino and ESP-IDF compile clean |
| 2026.12.0b1 | beta (PyPI pre-release) | unit tests pass; config valid; ESP32 Arduino and ESP-IDF compile clean |

Regression was run on 2026-12-06: `cd tests && make test` (all four suites),
`esphome config tests/waterfurnace-test.yaml`, then
`esphome compile tests/waterfurnace-test.yaml` for both releases, plus a
temporary ESP-IDF copy of the test config because ESPHome 2026.7 made ESP-IDF
the default ESP32 framework. All builds finished with zero compiler warnings.

The minimum documented version (2026.1) is unchanged; older releases were not
re-tested here.

## Upgrade review, 2026.2 → 2026.12

Breaking-change entries from the ESPHome changelogs that touch surfaces this
component uses, and why each one is safe:

| Release | Change | Impact here |
| --- | --- | --- |
| 2026.2 | `[api] Deprecate WATER_HEATER_COMMAND_HAS_STATE` (#13892) | Water heater uses `traits()` feature flags and operation modes, not that enum. |
| 2026.5 | `[core] decouple main loop cadence from scheduler wake timing` (#15792); `[esphome][ota] Disable loop while idle` (#15636) | Hub is a `PollingComponent` driven by `millis()` deadlines; unit tests pin the setup/poll timing. |
| 2026.6 | `[core] Remove deprecated custom_components folder loading` (#16679) | Distributed as `external_components`, not `custom_components`. |
| 2026.7 | `[esp32] Make ESP-IDF the default toolchain` (#16910) | Test config pins Arduino; ESP-IDF was compiled separately and also passes. |
| 2026.7 | `[select] Remove deprecated state member` (#17027) | Selects publish through `publish_state()`. |
| 2026.7 | `[core] Drop Python 3.11 support` (#17280) | CI uses Python 3.12; dev machines need 3.12+ for current ESPHome. |
| 2026.10 | `[esp8266] Make the native Arduino toolchain the default` (#19886) | ESP8266 is not in the CI matrix; not tested with this toolchain. |
| 2026.11 | `[esp32] Require ESP-IDF 5.1` (#21398) | Bundled toolchain already satisfies this. |
| 2026.11 | `[core] Add relation option to sub-devices` (#21232) | Optional metadata only. |
| 2026.11 | `[esp32_rmt] Check that RMT components fit the chip's RMT channels` (#22172) | Component uses UART, no RMT. |
| 2026.11 | `[web_server] Do not match internal entities by URL unless include_internal` (#20883); `[web_server] Report numbers without a state as NA` (#20973) | Web server users may see URL/state presentation changes; entity IDs are unchanged. |
| 2026.12 (beta) | Only two breaking-change PRs merged (#23693 `[epaper_spi]`, #23444 `[mqtt]`) | Neither touches this component. |

## Changes worth using

- 2026.12 `[number] Keep number ranges in flash instead of a RAM copy per number`
  (#23002): saves a little RAM per number entity (11 configured here).
- 2026.11/2026.12 API work consolidates entity state updates and message
  encoding (#23482, #23487); less per-update overhead with the ~100 entities
  this component publishes.
- 2026.2/2026.3 ESP32 build-size reductions (Arduino build, PROGMEM strings)
  leave more flash headroom on 4 MB boards.
- 2026.11 optional boot-log buffer replayed over the API can help diagnose
  startup detection problems in the field.

## Re-running the regression

```bash
# Unit tests
cd tests && make test

# Configure check
esphome config tests/waterfurnace-test.yaml

# Compile (repeat in a venv with the beta via `pip install --pre esphome`)
esphome compile tests/waterfurnace-test.yaml
```

For the ESP-IDF variant, copy `tests/waterfurnace-test.yaml`, change
`esp32.framework.type` to `esp-idf` and the `esphome.name`, then compile that
copy. Do not commit it.
