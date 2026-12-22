#!/usr/bin/env python3
import pathlib


ROOT = pathlib.Path(__file__).resolve().parents[1]
DRIVER = ROOT / "core" / "driver" / "bf30a2" / "bf30a2.c"
HEADER = ROOT / "core" / "driver" / "bf30a2" / "bf30a2.h"
KCONFIG = DRIVER.parent / "Kconfig"
SCONSCRIPT = DRIVER.parent / "SConscript"
DATA = ROOT / "core/bus/data"
HANDLE = ROOT / "core" / "handle" / "camera_handle.h"


def read(path):
    return path.read_text(encoding="utf-8")


def test_bf30a2_uses_camera_handle_ops_only():
    source = read(DRIVER)
    assert "const camera_device_ops_t bf30a2_ops" in source
    assert "CAMERA_DRIVER_EXPORT(bf30a2, &bf30a2_ops)" in source
    assert ".capture_async = bf30a2_capture_async" in source
    assert ".start_stream = bf30a2_start_stream" in source
    assert "rt_device_register" not in source
    assert "MSH_CMD_EXPORT" not in source


def test_bf30a2_reports_real_capability():
    assert "FRAMESIZE_240X320" in read(HANDLE)
    source = read(DRIVER)
    assert "FRAMESIZE_240X320" in source
    assert ".max_buffer_size = BF30A2_FRAME_SIZE" in source
    assert "#define BF30A2_FRAME_SIZE" in read(HEADER)


def test_bf30a2_build_wiring_is_sensor_scoped():
    kconfig = read(KCONFIG)
    sconscript = read(SCONSCRIPT)
    assert "config SENSOR_USING_BF30A2" in kconfig
    # The driver has no menu options left: everything it needs is either a board
    # symbol or a constant in its own source.
    assert "SENSOR_USING_BF30A2" in sconscript
    assert "select CAMERA_USING_SPI_STREAM" in read(DRIVER.parent / "Kconfig.module")


def test_bf30a2_controls_are_board_owned():
    kconfig = read(KCONFIG)
    source = read(DRIVER)
    # The module has no reset GPIO.
    assert "BF30A2_RESET_PIN" not in source
    assert "rt_device_pin_mode" not in source
    assert "CAMERA_SCCB_SCL_PIN" not in kconfig
    assert "CAMERA_SCCB_SCL_PIN" not in source
    assert "HAL_PIN_Set" not in source
    assert "PAD_PA" not in source
    # The control bus comes from the board's own CAMERA_I2C_DEVICE_NAME.
    assert "sccb_init(" in source and "sccb_read_checked(" in source
    assert "rt_i2c_" not in source
    assert "camera_xclk_start(g_hw_config.xclk_frequency_hz)" in source
    start = source.index("ret = xclk_start();")
    pulse = source.index("BSP_CAMERA_PowerDown();", start)
    power_up = source.index("BSP_CAMERA_PowerUp();", pulse)
    assert power_up < source.index("sccb_init(")
    shutdown = source.index("BSP_CAMERA_PowerDown();", source.index("sccb_deinit();"))
    assert shutdown < source.index("xclk_stop();", start)


def test_bf30a2_names_its_bus_instead_of_muxing_it():
    """The board owns the pads; the adapter consumes a bus name, not an index."""
    kconfig = read(DATA / "Kconfig") + read(DATA / "spi_stream/Kconfig")
    source = read(DRIVER)
    assert "CAMERA_SPI_INSTANCE" not in kconfig
    assert "select BSP_USING_SPI1" not in kconfig
    assert "select BSP_USING_SPI2" not in kconfig
    assert "config CAMERA_SPI_BUS_NAME" in kconfig
    assert "CAMERA_SPI_BUS_NAME" not in source
    assert "bus_adapter_current()" in source and "bus_adapter_read_span(" in source
    assert "rt_spi_" not in source and "CNDTR" not in source
    assert "CAMERA_USING_SPI_STREAM" in read(DATA / "spi_stream/SConscript")
    assert "SPI2_CS" not in source


def test_bf30a2_outputs_rgb565_msb_first():
    source = read(DRIVER)
    expected = """\
        *rgb++ = (uint8_t)(p0 >> 8);
        *rgb++ = (uint8_t)p0;
        *rgb++ = (uint8_t)(p1 >> 8);
        *rgb++ = (uint8_t)p1;"""
    assert expected in source


if __name__ == "__main__":
    test_bf30a2_uses_camera_handle_ops_only()
    test_bf30a2_reports_real_capability()
    test_bf30a2_build_wiring_is_sensor_scoped()
    test_bf30a2_controls_are_board_owned()
    test_bf30a2_names_its_bus_instead_of_muxing_it()
    test_bf30a2_outputs_rgb565_msb_first()
