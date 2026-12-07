#!/usr/bin/env python3
"""Guard raw BT.656 framework output and example-owned EPIC conversion."""
from pathlib import Path
import unittest
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = (ROOT / "core/bus/data/bt656/bt656_adapter.c").read_text(encoding="utf-8")
DRIVER = (ROOT / "core/driver/ark7128/ark7128_camera.c").read_text(encoding="utf-8")
BLIT = (ROOT / "examples/take_photo_to_screen/src/camera/camera_blit.c").read_text(encoding="utf-8")
APP = (ROOT / "examples/take_photo_to_screen/src/app/camera_app.c").read_text(encoding="utf-8")
DISPLAY = (ROOT / "examples/take_photo_to_screen/src/display/camera_display.c").read_text(encoding="utf-8")
DELIVER = SOURCE.split("static int bt656_deliver(", 1)[1].split("static void bt656_adapter_worker", 1)[0]
WORKER = SOURCE.split("static void bt656_adapter_worker", 1)[1].split("static int bt656_adapter_config", 1)[0]


class Bt656EpicContractTest(unittest.TestCase):
    def test_framework_format_overrides_saved_sdk_choice(self):
        header = ROOT / "core/bus/data/bt656/bt656_sdk_config.h"
        formats = ("CVBS_NTSC", "CVBS_PAL", "AHD_720P_25", "AHD_720P_30")
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "rtconfig.h"
            for selected in formats:
                for saved in formats:
                    config.write_text(
                        "#define PKG_USING_CAMERA_FRAMEWORK 1\n"
                        "#define SENSOR_USING_ARK7128 1\n"
                        f"#define CAMERA_ARK7128_VIDEO_{selected} 1\n"
                        f"#define ARK7128_VIDEO_{saved} 1\n",
                        encoding="utf-8")
                    result = subprocess.run(
                        ["gcc", "-E", "-dM", "-x", "c", "-I", directory,
                         "-include", str(header), "-"],
                        input="", capture_output=True, text=True, check=True)
                    macros = {line.split()[1] for line in result.stdout.splitlines()
                              if line.startswith("#define ARK7128_VIDEO_")}
                    self.assertEqual(macros, {"ARK7128_VIDEO_" + selected})

    def test_framework_preserves_native_uyvy(self):
        self.assertIn("config->mode != BUS_CAPTURE_MODE_YUV422", SOURCE)
        self.assertIn("memcpy(destination, frame->data, frame->bytes)", DELIVER)
        self.assertNotIn("camera_blit", SOURCE)
        self.assertIn("PIXFORMAT_YUV422", DRIVER)
        self.assertNotIn("PIXFORMAT_RGB565", DRIVER)

    def test_example_epic_output_uses_sdk_supported_rgb565(self):
        self.assertIn("output.color_mode = EPIC_COLOR_RGB565;", BLIT)
        self.assertNotIn("output.color_mode = EPIC_COLOR_RGB565_SWAP;", BLIT)
        self.assertIn("EPIC_INPUT_YUV422_PACKED_UYVY", BLIT)
        self.assertIn("EPIC_LayerConfigTypeDef layers[2] = {0};", BLIT)
        self.assertIn("drv_epic_blend(layers, 1, &output, camera_blit_done)", BLIT)
        self.assertIn("rt_sem_release(&s_epic_done);", BLIT)
        self.assertIn('rt_sem_init(&s_epic_done, "cam_epic", 0,', BLIT)
        self.assertNotIn("drv_epic_wait_done(", BLIT)

    def test_callback_completion_keeps_sdk_frame_borrowed_until_release(self):
        timeout = BLIT.split("if (rt_sem_take(&s_epic_done, rt_tick_from_millisecond(100))", 1)[1]
        self.assertLess(timeout.index("rt_sem_take(&s_epic_done, RT_WAITING_FOREVER)"),
                        timeout.index("rt_mutex_release(&s_blit_lock)"))
        stream_delivery = WORKER.split("if (state->streaming)", 1)[1]
        self.assertIn("destination = state->streaming ? received.data", WORKER)
        self.assertIn("state->stream.frame_callback(", stream_delivery)
        self.assertIn("static int bt656_adapter_release(", SOURCE)
        self.assertIn("bt656_release(&released);", SOURCE)

    def test_example_displays_borrowed_raw_frame_and_releases_it(self):
        self.assertIn("camera_handler_instance_init(&camera_instance)", APP)
        self.assertIn("format = PIXFORMAT_YUV422;", APP)
        self.assertIn("camera_display_show_yuv422(\n                dma_frame.buffer", APP)
        self.assertIn("camera_release_stream_frame(camera_instance, &dma_frame)", APP)
        capture = APP.split("static void camera_capture_thread", 1)[1].split("static int camera_app_acquire_frame", 1)[0]
        self.assertLess(capture.index("camera_display_show_yuv422"), capture.rindex("camera_release_stream_frame"))

    def test_scheduler_yield_and_display_hardware_copy_remain(self):
        self.assertIn("rt_thread_mdelay(1);", WORKER)
        self.assertIn("state, 2048, 16, 10", SOURCE)
        self.assertIn("camera_blit_rgb565(", DISPLAY)
        self.assertIn("camera_display_submit(cpu_written)", DISPLAY)


if __name__ == "__main__":
    unittest.main()
