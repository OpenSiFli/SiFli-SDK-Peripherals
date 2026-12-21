#!/usr/bin/env python3

import pathlib

import kconfiglib


ROOT = pathlib.Path(__file__).resolve().parents[1]
KCONFIG = ROOT / "Kconfig"
DRIVER_ROOT = ROOT / "core" / "driver"


def configuration_text():
    files = [KCONFIG, *sorted((ROOT / "core").rglob("Kconfig*"))]
    return "\n".join(path.read_text(encoding="utf-8") for path in files)


def load_config(module):
    config = kconfiglib.Kconfig(str(KCONFIG), warn=False)
    config.syms["PKG_USING_CAMERA_FRAMEWORK"].set_value(2)
    config.syms["CAMERA_MODULE_" + module].set_value(2)
    return config


def expect_value(config, symbol, expected):
    actual = config.syms[symbol].str_value
    if actual != expected:
        raise AssertionError(
            f"{symbol}: expected {expected}, got {actual}"
        )


def test_ov2640_selects_dvp():
    config = load_config("OV2640_DVP")
    expect_value(config, "CAMERA_USING_DVP", "y")
    expect_value(config, "CAMERA_USING_SERIAL", "n")


def test_gc032a_dvp_selects_dvp():
    config = load_config("GC032A_DVP")
    expect_value(config, "CAMERA_USING_DVP", "y")
    expect_value(config, "CAMERA_USING_SERIAL", "n")


def test_gc032a_serial_selects_only_serial():
    config = load_config("GC032A_SERIAL2BIT")
    expect_value(config, "CAMERA_USING_DVP", "n")
    expect_value(config, "CAMERA_USING_SERIAL", "y")
    # The only serial capture path is the DCMI SPI packet mode: the GPIO
    # sampling + timer DMA backend is gone, together with its buffers.
    expect_value(config, "CAMERA_SERIAL_SPI_2BIT", "y")
    for symbol in (
        "CAMERA_SERIAL_GPIO_SAMPLING",
        "CAMERA_SERIAL_SAMPLE_BUFFER_SIZE",
        "CAMERA_SERIAL_WORKER_STACK_SIZE",
    ):
        if symbol in configuration_text():
            raise AssertionError(f"GPIO serial sampling must stay removed: {symbol}")
    # The camera I2C pads come from the board's bsp_pinmux.c, and so does the
    # bus name: no SCCB option may come back into the framework menu.
    for symbol in (
        "CAMERA_SCCB_SCL_PIN",
        "CAMERA_SCCB_SDA_PIN",
        "CAMERA_SCCB_I2C_BUS_NAME",
        "CAMERA_SCCB_TIMEOUT_MS",
        "CAMERA_SCCB_MAX_HZ",
    ):
        if symbol in config.syms:
            raise AssertionError(f"SCCB option must live in board/driver code: {symbol}")
    # Board names, driver constants: the framework menu carries neither the
    # MCLK wiring nor any bus timing.
    for symbol in (
        "CAMERA_XCLK_PIN",
        "CAMERA_XCLK_BOARD_MUXED",
        "CAMERA_READ_TIMEOUT_MS",
        "CAMERA_ARDUCAM_SPI_MOSI_PIN",
        "CAMERA_ARDUCAM_SPI_MISO_PIN",
        "CAMERA_ARDUCAM_SPI_SCLK_PIN",
        "CAMERA_ARDUCAM_SPI_CS_PIN",
        "CAMERA_ARDUCAM_SPI_DEVICE_NAME",
        "CAMERA_ARDUCAM_SPI_MAX_HZ",
        "CAMERA_ARDUCAM_FIFO_SCRATCH_SIZE",
        "CAMERA_ARDUCAM_FIFO_WORKER_STACK_SIZE",
        "CAMERA_BF30A2_SPI_DEVICE_NAME",
        "CAMERA_BF30A2_DMA_BUFFER_SIZE",
        "CAMERA_DCMI_PCLK_FALLING",
        "CAMERA_SERIAL_SPI_PACKET_SIZE",
        "CAMERA_SERIAL_SPI_PACKET_IDS",
        "CAMERA_SERIAL_SPI_SYNC_WORD",
        "CAMERA_SERIAL_SPI_SAMPLE_FALLING",
        "CAMERA_SERIAL_SPI_DI_SWAP",
    ):
        if f"config {symbol}" in configuration_text():
            raise AssertionError(f"framework Kconfig must stay hardware-free: {symbol}")


def test_module_switch_updates_adapter():
    config = load_config("OV2640_ARDUCAM_FIFO")
    config.syms["CAMERA_MODULE_BF30A2_SPI_STREAM"].set_value(2)
    expect_value(config, "CAMERA_USING_ARDUCAM_FIFO", "n")
    expect_value(config, "SENSOR_USING_OV2640", "n")
    expect_value(config, "CAMERA_USING_SPI_STREAM", "y")
    expect_value(config, "CAMERA_SPI_BUS_NAME", "")


def test_arducam_spi_bus_is_selectable():
    dvp = load_config("OV2640_DVP")
    assert not dvp.syms["CAMERA_SPI_BUS_NAME"].visibility
    arducam = load_config("OV2640_ARDUCAM_FIFO")
    bus = arducam.syms["CAMERA_SPI_BUS_NAME"]
    assert bus.type == kconfiglib.STRING and bus.visibility
    assert bus.str_value == ""
    bus.set_value("auxspi")
    assert bus.str_value == "auxspi"
    expect_value(arducam, "CAMERA_USING_ARDUCAM_FIFO", "y")


def test_gpio_dvp_backend_is_gone():
    """The GPIO/timer-DMA DVP simulation loses data and must stay removed."""
    kconfig = configuration_text()
    if "CAMERA_DVP_BACKEND_GPIO" in kconfig:
        raise AssertionError("the GPIO DVP backend must not come back")
    for symbol in (
        "CAMERA_DVP_PCLK_PIN",
        "CAMERA_DVP_HSYNC_PIN",
        "CAMERA_DVP_VSYNC_PIN",
        "CAMERA_DVP_PINGPONG_POOL_SIZE",
    ):
        if symbol in kconfig:
            raise AssertionError(f"stale DVP pin option: {symbol}")

    data_bus = ROOT / "core" / "bus" / "data"
    for name in ("dvp.c", "dvp.h"):
        if any(data_bus.rglob(name)):
            raise AssertionError(f"{name} must stay deleted")


def test_gpio_serial_sampling_is_gone():
    """The 2-bit serial GPIO sampling + timer DMA backend is not used on any
    board, so its sources, tests and buffer options must stay deleted."""
    data_bus = ROOT / "core" / "bus" / "data"
    for name in (
        "camera_serial.c",
        "camera_serial.h",
        "camera_serial_hw.c",
        "camera_serial_hw.h",
        "camera_serial_decoder.c",
        "camera_serial_decoder.h",
        "camera_serial_packer.c",
        "camera_serial_packer.h",
    ):
        if any(data_bus.rglob(name)):
            raise AssertionError(f"{name} must stay deleted")

    scripts = [ROOT / "SConscript", *data_bus.rglob("SConscript")]
    sconscript = "\n".join(path.read_text(encoding="utf-8") for path in scripts)
    if "camera_serial" in sconscript:
        raise AssertionError("SConscript still builds the GPIO sampling backend")

    kconfig = configuration_text()
    for symbol in (
        "CAMERA_SERIAL_GPIO_SAMPLING",
        "CAMERA_SERIAL_SAMPLE_BUFFER_SIZE",
        "CAMERA_SERIAL_WORKER_STACK_SIZE",
        "CAMERA_SERIAL_GPIO_PORT",
    ):
        if symbol in kconfig:
            raise AssertionError(f"GPIO serial sampling must stay removed: {symbol}")


def test_bf30a2_uses_24mhz_xclk():
    source = (DRIVER_ROOT / "bf30a2" / "bf30a2.c").read_text()
    if ".xclk_frequency_hz = 24000000U" not in source:
        raise AssertionError("BF30A2 must own its XCLK frequency")


def test_xclk_frequency_is_driver_owned():
    kconfig = configuration_text()
    if "CAMERA_XCLK_FREQ" in kconfig:
        raise AssertionError("XCLK frequency must not be a global Kconfig option")

    expected = {
        "ov2640/ov2640.c": ".xclk_frequency_hz = 24000000U",
        "gc032a/gc032a.c": ".xclk_frequency_hz = 24000000U",
    }
    for relative_path, field in expected.items():
        source = (DRIVER_ROOT / relative_path).read_text()
        if field not in source:
            raise AssertionError(f"{relative_path}: missing driver-owned XCLK frequency")


def test_mclk_requirement_follows_the_sensor():
    dvp = load_config("OV2640_DVP")
    expect_value(dvp, "CAMERA_XCLK_REQUIRED", "y")

    arducam = load_config("OV2640_ARDUCAM_FIFO")
    expect_value(arducam, "CAMERA_XCLK_REQUIRED", "n")

    expect_value(load_config("GC032A_DVP"), "CAMERA_XCLK_REQUIRED", "y")
    expect_value(load_config("BF30A2_SPI_STREAM"), "CAMERA_XCLK_REQUIRED", "y")


def test_board_symbols_are_never_written_by_the_framework():
    """Dependency direction: the board declares, the framework reads.

    The framework may *test* a board symbol (a section may only activate when the
    board wired the hardware), but it must never *select* one: a select makes the
    board's value follow the framework, which is the inversion we want to avoid.
    The mirror rule - no CAMERA_FRAMEWORK_*/CAMERA_USING_* symbol inside
    customer/boards/ - lives in docs/hardware_ownership_refactor.md, because the
    board tree is not part of this repository.
    """
    for number, line in enumerate(configuration_text().splitlines(), 1):
        stripped = line.strip()
        if stripped.startswith("select") and "BOARD_" in stripped:
            raise AssertionError(
                f"Kconfig:{number}: framework must not select a board symbol: "
                f"{stripped}"
            )


def test_serial_kconfig_does_not_select_spi():
    config = load_config("GC032A_SERIAL2BIT")
    expect_value(config, "CAMERA_USING_SPI_MODULE", "n")
    assert not config.syms["CAMERA_SPI_BUS_NAME"].visibility


if __name__ == "__main__":
    test_ov2640_selects_dvp()
    test_gc032a_dvp_selects_dvp()
    test_gc032a_serial_selects_only_serial()
    test_module_switch_updates_adapter()
    test_arducam_spi_bus_is_selectable()
    test_bf30a2_uses_24mhz_xclk()
    test_xclk_frequency_is_driver_owned()
    test_mclk_requirement_follows_the_sensor()
    test_board_symbols_are_never_written_by_the_framework()
    test_serial_kconfig_does_not_select_spi()
    test_gpio_dvp_backend_is_gone()
    test_gpio_serial_sampling_is_gone()
    print("camera_kconfig_test: PASS")
