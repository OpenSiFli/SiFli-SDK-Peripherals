# Camera Framework Tests

## Layout

- `common`: shared test harness and assertions
- `handle`: handle-layer tests with fake `camera_device_ops_t`
- `ov2640_jpeg_assembler_test.c`, `camera_xclk_test.c`: host-only unit tests

## Static Checks (run on the host, no board needed)

`PYTHONPATH` must point at the SDK's bundled `kconfiglib.py` (e.g.
`<SDK>/tools/build`).

```bash
cd camera_framework/tests
PYTHONPATH=<SDK>/tools/build python camera_xclk_ownership_test.py
PYTHONPATH=<SDK>/tools/build python camera_examples_capability_test.py
PYTHONPATH=<SDK>/tools/build python bf30a2_driver_review_test.py
PYTHONPATH=<SDK>/tools/build python gc032a_settings_test.py
python bt656_epic_contract_test.py
python camera_blit_host_test.py  # requires host gcc
python camera_preview_host_test.py  # requires host gcc
PYTHONPATH=<SDK>/tools/build python camera_kconfig_test.py
PYTHONPATH=<SDK>/tools/kconfig python camera_module_discovery_test.py  # needs SCons
PYTHONPATH=<SDK>/tools/kconfig python kconfig_configdefault_test.py
```

| Script | What it locks down |
| --- | --- |
| `bt656_epic_contract_test.py` | native LE format propagation, callback serialization, DMA lifetime, stable-frame error handling and hardware display copies |
| `camera_blit_host_test.py` | compiles the example-owned EPIC wrapper against host SDK stubs, exercises UYVY/LE/BE inputs, AHD scaling descriptors, strided output, stale tokens, submit failure, completion timeout and unsupported SDK configurations |
| `camera_preview_host_test.py` | exercises the real bus dispatch and display functions with host stubs, covering SDK-owned BT.656 frames, external-buffer validation, width-only/height-only overflow, full-screen scaling, native-size centering and failure buffer release |
| `camera_xclk_ownership_test.py` | SCCB muxes no pin; `camera_xclk.c` only drives the board-named PWM (no pad scan, no hard-coded device name, missing name is a compile error); XCLK starts before SCCB and is stopped on every open failure |
| `camera_examples_capability_test.py` | each example advertises a configuration its Kconfig/`proj.conf` can actually produce |
| `bf30a2_driver_review_test.py`, `gc032a_settings_test.py` | driver register-table / settings sanity |
| `camera_kconfig_test.py` | menu structure per sensor/interface, derived symbols and board-symbol direction across the discovered fragments |
| `camera_module_discovery_test.py` | stages a temporary SF-PKG tree, adds mock modules, and runs real SCons scripts with a stub SDK group API; checks source selection, disabled builds, removal, and conflicting settings. Run with the SDK Python environment (SCons installed). |
| `kconfig_configdefault_test.py` | board model/interface default stubs and component-owned choices stay compatible with the patched SDK kconfiglib: the board writes default-only `choice` stubs, the component owns the full model/interface choices, menuconfig choices win over board defaults, and a component-less pass treats the empty stubs as inert (no warnings) |
| `camera_sdcard_example_test.py` | the SD-card example keeps a single synchronous `take_photo` command (currently expects an RGB565 sensor in its `proj.conf`) |

## On-target Suite (`tests/handle`)

Builds the same framework sources as production code, but enables
`CAMERA_HANDLE_TESTING` and injects fake sensor ops through
`camera_handle_set_test_ops()`, so handle behavior is tested without a real
sensor driver or a real DVP backend.

Run after flashing:

```text
run_camera_handle_tests
run_camera_sensor_smoke
```

`run_camera_handle_tests` exercises the handle API with fake sensor operations.
`run_camera_sensor_smoke` opens the sensor selected in Kconfig and captures one
real frame. Camera pads are muxed by the board's `bsp_pinmux.c`, so the tests do
not configure any pin: board symbols (`CAMERA_I2C_DEVICE_NAME`,
`CAMERA_XCLK_*`) come from the board's `Kconfig.board`, and the direction is
board -> framework only (see `develop.md` sections 4.1, 4.3 and Appendix A).

## What The Handle Suite Covers

- init / deinit flow
- capture rejection while streaming
- streaming ready-frame queue behavior
- dropped-frame accounting
- idempotent `camera_stop_stream()` behavior

## Suggested Future Coverage

- `driver`: fake SCCB + fake data-bus adapters
- `bus`: board-level integration tests for concrete backends
- `examples`: smoke tests for command parsing and filesystem flows
