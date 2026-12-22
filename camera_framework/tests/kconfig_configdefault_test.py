#!/usr/bin/env python3
"""Test the component-owned module choice with SDK board defaults.

Run with PYTHONPATH pointing at the SDK's ``tools/kconfig``.
"""

import atexit
import os
import pathlib
import shutil
import sys

import kconfiglib


ROOT = pathlib.Path(__file__).resolve().parents[1]
COMPONENT = ROOT / "Kconfig"
SDK_ROOT = pathlib.Path(os.environ.get(
    "SIFLI_SDK", pathlib.Path(kconfiglib.__file__).resolve().parents[2]))
SDK_CAMERA_KCONFIG = SDK_ROOT / "customer" / "peripherals" / "camera" / "Kconfig"
# Keep the scratch tree inside the repository: some sandboxes only allow the
# workspace to be written to. It is removed when the test exits.
WORK = ROOT.parent / ".kconfig_test_tmp"
WORK.mkdir(exist_ok=True)
atexit.register(shutil.rmtree, str(WORK), ignore_errors=True)


MODULES = {
    # Module: sensor, adapter, external clock required
    "OV2640_DVP": ("OV2640", "DVP", True),
    "OV2640_ARDUCAM_FIFO": ("OV2640", "ARDUCAM_FIFO", False),
    "GC032A_DVP": ("GC032A", "DVP", True),
    "GC032A_SERIAL2BIT": ("GC032A", "SERIAL", True),
    "BF30A2_SPI_STREAM": ("BF30A2", "SPI_STREAM", True),
    "ARK7128_BT656": ("ARK7128", "BT656", False),
}


BOARD = """\
config SOC_SF32LB57X
    bool
    default {soc}

config BSP_USING_DCMI
    bool
    default n

config BSP_USING_I2C
    bool
    default n

config BSP_USING_I2C1
    bool
    default n

config BSP_USING_PWM
    bool
    default n

config BSP_USING_PWMT1
    bool
    default n

config BSP_USING_PWMT2
    bool
    default n

config BSP_USING_CAMERA1
    bool "Camera 1"
    default {camera}

if BSP_USING_CAMERA1 && PKG_USING_CAMERA_FRAMEWORK
{module_stub}
{spi_stub}
    configdefault CAMERA_I2C_DEVICE_NAME
        default "i2c1"

    configdefault CAMERA_XCLK_ENABLE
        default y

    configdefault CAMERA_XCLK_PWM_DEVICE_NAME
        default "pwmt2"

    configdefault CAMERA_XCLK_PWM_CHANNEL
        default 1
endif
"""


def choice_default(choice, member):
    if member is None:
        return ""
    return f"    choice {choice}\n        default {choice}_{member}\n    endchoice\n"


def load(module="OV2640_DVP", spi=None, camera=True, with_component=True,
         extra_config="", soc="y"):
    board = WORK / "board.Kconfig"
    board.write_text(BOARD.format(
        module_stub=choice_default("CAMERA_MODULE", module),
        spi_stub=('    configdefault CAMERA_SPI_BUS_NAME\n'
                  f'        default "{spi}"\n' if spi is not None else ""),
        soc=soc, camera="y" if camera else "n"))

    top = WORK / "top.Kconfig"
    sources = 'source "{}"\n'.format(board.as_posix())
    sources += 'source "{}"\n'.format(SDK_CAMERA_KCONFIG.as_posix())
    if with_component:
        sources += 'source "{}"\n'.format(COMPONENT.as_posix())
    top.write_text(sources)

    fragment = WORK / "in.config"
    fragment.write_text(
        "CONFIG_BSP_USING_CAMERA1={}\n".format("y" if camera else "n")
        + extra_config
    )

    config = kconfiglib.Kconfig(str(top), warn_to_stderr=False)
    config.load_config(str(fragment))
    # This is what tools/kconfig/kconfig.py calls before checking warnings.
    config.check_undefined_configdefaults()
    config.write_config(str(WORK / "out.config"))
    return config


def expect_value(config, symbol, expected):
    actual = config.syms[symbol].str_value
    if actual != expected:
        raise AssertionError("{}: expected {!r}, got {!r}"
                             .format(symbol, expected, actual))


def expect_no_warnings(config, case):
    if config.warnings:
        raise AssertionError("{} warned: {}"
                             .format(case, "; ".join(config.warnings)))


def expect_one(config, symbols, selected):
    for symbol in symbols:
        expect_value(config, symbol, "y" if symbol == selected else "n")


def test_board_module_defaults():
    sensors = {"SENSOR_USING_" + value[0] for value in MODULES.values()}
    adapters = {"CAMERA_USING_" + value[1] for value in MODULES.values()}
    for module, (sensor, adapter, clock) in MODULES.items():
        config = load(module)
        expect_no_warnings(config, module)
        choice = config.named_choices["CAMERA_MODULE"]
        assert {"CAMERA_MODULE_" + m for m in MODULES} <= {sym.name for sym in choice.syms}
        assert choice.selection.name == "CAMERA_MODULE_" + module
        expect_one(config, sensors, "SENSOR_USING_" + sensor)
        expect_one(config, adapters, "CAMERA_USING_" + adapter)
        for name in sensors | adapters:
            assert not config.syms[name].visibility, name
        expect_value(config, "CAMERA_CONFIG_VALID", "y")
        expect_value(config, "CAMERA_USING_SCCB", "n" if sensor == "ARK7128" else "y")
        expect_value(config, "CAMERA_SW_ISP", "y" if sensor == "GC032A" else "n")
        expect_value(config, "CAMERA_I2C_DEVICE_NAME", "i2c1")
        expect_value(config, "BSP_USING_DCMI", "y" if adapter in ("DVP", "SERIAL") else "n")
        for name in ("CAMERA_XCLK_REQUIRED", "CAMERA_XCLK_ENABLE", "BSP_USING_PWMT2"):
            expect_value(config, name, "y" if clock else "n")
        if clock:
            expect_value(config, "CAMERA_XCLK_PWM_DEVICE_NAME", "pwmt2")
            expect_value(config, "CAMERA_XCLK_PWM_CHANNEL", "1")
        if adapter in ("ARDUCAM_FIFO", "SPI_STREAM"):
            expect_value(config, "CAMERA_SPI_BUS_NAME", "")
            config = load(module, spi="spi3")
            expect_no_warnings(config, module + " board bus")
            expect_value(config, "CAMERA_SPI_BUS_NAME", "spi3")
            config = load(module, spi="spi3", extra_config='CONFIG_CAMERA_SPI_BUS_NAME="auxspi"\n')
            expect_no_warnings(config, module + " bus override")
            expect_value(config, "CAMERA_SPI_BUS_NAME", "auxspi")
        else:
            config = load(module, spi="spi3")
            expect_no_warnings(config, module + " inactive bus")
            assert not config.syms["CAMERA_SPI_BUS_NAME"].visibility
            expect_value(config, "CAMERA_SPI_BUS_NAME", "")


def test_module_fallback_and_override():
    config = load(module=None, soc="n")
    expect_no_warnings(config, "component fallback")
    expect_value(config, "CAMERA_MODULE_OV2640_DVP", "y")
    assert not config.syms["CAMERA_MODULE_ARK7128_BT656"].visibility
    assert not config.named_choices["CAMERA_ARK7128_VIDEO_FORMAT"].visibility
    config = load(extra_config="CONFIG_CAMERA_MODULE_GC032A_SERIAL2BIT=y\n")
    expect_no_warnings(config, "menuconfig override")
    expect_value(config, "SENSOR_USING_GC032A", "y")
    expect_value(config, "SENSOR_USING_OV2640", "n")
    expect_value(config, "CAMERA_USING_SERIAL", "y")
    expect_value(config, "CAMERA_USING_DVP", "n")


def test_camera_off_disables_everything():
    config = load("GC032A_SERIAL2BIT", camera=False)
    expect_no_warnings(config, "camera off")
    expect_value(config, "PKG_USING_CAMERA_FRAMEWORK", "n")
    for module, (sensor, adapter, _) in MODULES.items():
        expect_value(config, "CAMERA_MODULE_" + module, "n")
        expect_value(config, "SENSOR_USING_" + sensor, "n")
        expect_value(config, "CAMERA_USING_" + adapter, "n")


def test_component_absent_keeps_defaults_inert():
    config = load("BF30A2_SPI_STREAM", spi="spi3", with_component=False)
    expect_no_warnings(config, "component absent")


def test_ark7128_bt656_formats():
    formats = ("CVBS_NTSC", "CVBS_PAL", "AHD_720P_25", "AHD_720P_30")
    for video_format in formats:
        config = load(extra_config=(
            "CONFIG_CAMERA_MODULE_ARK7128_BT656=y\n"
            "CONFIG_CAMERA_ARK7128_VIDEO_{}=y\n".format(video_format)))
        expect_no_warnings(config, "ARK7128 " + video_format)
        assert config.named_choices["CAMERA_ARK7128_VIDEO_FORMAT"].visibility
        expect_value(config, "SENSOR_USING_ARK7128", "y")
        expect_value(config, "CAMERA_USING_BT656", "y")
        expect_value(config, "BSP_USING_BT656", "y")
        expect_value(config, "BSP_USING_ARK7128", "y")
        expect_value(config, "CAMERA_USING_DVP", "n")
        assert "CAMERA_DATA_BUS_ADAPTER_NAME" not in config.syms
        expect_value(config, "CAMERA_CONFIG_VALID", "y")
        expect_value(config, "CAMERA_XCLK_ENABLE", "n")
        expect_one(config, ["CAMERA_ARK7128_VIDEO_" + value for value in formats],
                   "CAMERA_ARK7128_VIDEO_" + video_format)


def test_xclk_follows_selected_source_requirement():
    # Old clock values and board defaults must become inactive for ARK7128.
    config = load(extra_config=(
        "CONFIG_CAMERA_MODULE_ARK7128_BT656=y\n"
        "CONFIG_CAMERA_XCLK_ENABLE=y\n"
        'CONFIG_CAMERA_XCLK_PWM_DEVICE_NAME="pwmt2"\n'
        "CONFIG_CAMERA_XCLK_PWM_CHANNEL=1\n"))
    expect_no_warnings(config, "ARK7128 with saved XCLK configuration")
    expect_value(config, "CAMERA_XCLK_REQUIRED", "n")
    expect_value(config, "CAMERA_XCLK_ENABLE", "n")
    expect_value(config, "CAMERA_XCLK_PWM_DEVICE_NAME", "")
    expect_value(config, "CAMERA_XCLK_PWM_CHANNEL", "")
    for name in ("CAMERA_XCLK_ENABLE", "CAMERA_XCLK_PWM_DEVICE_NAME",
                 "CAMERA_XCLK_PWM_CHANNEL"):
        assert config.syms[name].visibility == 0, name

    for name in ("BSP_USING_PWM", "BSP_USING_PWMT1", "BSP_USING_PWMT2"):
        expect_value(config, name, "n")
    header = WORK / "rtconfig.h"
    config.write_autoconf(str(header))
    assert "#define CAMERA_XCLK_" not in header.read_text()

    # Returning to a clocked sensor restores the board hardware defaults.
    config.syms["CAMERA_MODULE_GC032A_DVP"].set_value("y")
    expect_value(config, "CAMERA_XCLK_REQUIRED", "y")
    expect_value(config, "CAMERA_XCLK_ENABLE", "y")
    expect_value(config, "CAMERA_XCLK_PWM_DEVICE_NAME", "pwmt2")
    expect_value(config, "CAMERA_XCLK_PWM_CHANNEL", "1")

    config = load(extra_config="CONFIG_CAMERA_XCLK_ENABLE=n\n")
    expect_no_warnings(config, "MCU XCLK disabled")
    for name in ("CAMERA_XCLK_PWM_DEVICE_NAME", "CAMERA_XCLK_PWM_CHANNEL"):
        assert config.syms[name].visibility == 0, name
        expect_value(config, name, "")

    config = load("OV2640_ARDUCAM_FIFO")
    expect_no_warnings(config, "ArduCam FIFO clock")
    expect_value(config, "CAMERA_XCLK_REQUIRED", "n")
    expect_value(config, "CAMERA_XCLK_ENABLE", "n")


if __name__ == "__main__":
    test_board_module_defaults()
    test_module_fallback_and_override()
    test_camera_off_disables_everything()
    test_component_absent_keeps_defaults_inert()
    test_ark7128_bt656_formats()
    test_xclk_follows_selected_source_requirement()
    print("kconfig_configdefault_test: PASS")
    sys.exit(0)
