#!/usr/bin/env python3
"""Exercise stream dispatch and display geometry with host SDK stubs."""
from pathlib import Path
import shutil
import subprocess
import tempfile

from camera_blit_host_test import ROOT, RTTHREAD

BUS_MAIN = r"""
#include <assert.h>
#include "data_bus_adapter.c"
static int starts;
static void frame_ready(void *context, const bus_stream_frame_t *frame) {}
static int start(bus_adapter_t *bus, const bus_stream_config_t *config) {
    starts++;
    return BUS_OK;
}
int main(void) {
    const bus_adapter_ops_t ops = {.start_stream=start};
    bus_adapter_t bus = {.type=BUS_TYPE_BT656, .ops=&ops, .capabilities=BUS_CAP_BORROWED_FRAMES};
    bus_stream_config_t config = {.buffer_size=1280*720*2,
        .mode=BUS_STREAM_MODE_FRAME, .frame_callback=frame_ready};
    assert(bus_adapter_start_stream(&bus, &config)==BUS_OK);
    assert(starts==1);
    if (bus_adapter_register(&bus) != BUS_OK || bus_adapter_current() != &bus)
        return 21;
    bus_adapter_t other = {.type=BUS_TYPE_DVP, .ops=&ops};
    if (bus_adapter_register(&other) != BUS_ERR_INVALID || bus_adapter_current() != &bus)
        return 22;
    assert(bus_adapter_register(&bus)==BUS_OK);
    other.type=BUS_TYPE_BT656;
    assert(bus_adapter_register(&other)==BUS_ERR_NO_SLOT);
    assert(bus_adapter_current()==&bus);
    bus.capabilities=0;
    const bus_type_t external[] = {BUS_TYPE_GENERIC, BUS_TYPE_DVP, BUS_TYPE_SERIAL_2BIT, BUS_TYPE_ARDUCAM_FIFO, BUS_TYPE_SPI_STREAM};
    for (unsigned i=0; i<sizeof(external)/sizeof(external[0]); i++) {
        bus.type=external[i];
        config.buffers[0]=config.buffers[1]=NULL;
        assert(bus_adapter_start_stream(&bus, &config)==BUS_ERR_INVALID);
        config.buffers[0]=&bus;
        assert(bus_adapter_start_stream(&bus, &config)==BUS_ERR_INVALID);
        config.buffers[1]=&config;
        assert(bus_adapter_start_stream(&bus, &config)==BUS_OK);
    }
    bus.type=BUS_TYPE_BT656;
    bus.capabilities=BUS_CAP_BORROWED_FRAMES;
    config.buffers[0]=config.buffers[1]=NULL;
    config.buffer_size=0;
    assert(bus_adapter_start_stream(&bus, &config)==BUS_ERR_INVALID);
    config.buffer_size=1280*720*2;
    config.frame_callback=NULL;
    assert(bus_adapter_start_stream(&bus, &config)==BUS_ERR_INVALID);
    assert(bus_adapter_start_stream(NULL, &config)==BUS_ERR_INVALID);
    assert(bus_adapter_start_stream(&bus, NULL)==BUS_ERR_INVALID);
    assert(starts==1 + sizeof(external)/sizeof(external[0]));
    return 0;
}
"""

DISPLAY_PREFIX = r"""
#include <assert.h>
#include <string.h>
#include "camera_source.h"
#include "camera_blit.h"
#define RT_NULL NULL
#define RT_TICK_PER_SECOND 1000
#define CAMERA_DISPLAY_PUSH_TIMEOUT_MS 5000
static uint8_t preview_buffers[2][1024*600*2];
static uint8_t input[1280*720*2];
static uint8_t *preview_buffer=preview_buffers[0];
static uint16_t preview_width=1024, preview_height=600;
static uint16_t placed_width[2], placed_height[2];
static uint8_t back_index;
static rt_bool_t preview_swap;
static struct rt_semaphore buffers_free={1};
static int calls, result, submits;
static uint16_t last_sw, last_sh, last_dw, last_dh;
static const void *last_source;
static void *last_destination;
static camera_blit_format_t last_format;
static uint32_t camera_display_preview_bytes(void) {return 1024*600*2;}
static void mpu_dcache_clean(void *p, uint32_t bytes) {}
int rt_sem_take(struct rt_semaphore *s, int timeout) {
    if (!s->value) return -1;
    s->value--;
    return 0;
}
int rt_sem_release(struct rt_semaphore *s) {s->value++; return 0;}
rt_tick_t rt_tick_get(void) {return 0;}
rt_tick_t rt_tick_from_millisecond(int ms) {return ms;}
static int camera_display_submit(rt_bool_t cpu) {
    assert(!cpu);
    submits++;
    rt_sem_release(&buffers_free);
    return 0;
}
int camera_blit_rgb565_scaled(const void *s, uint32_t ss, camera_blit_format_t f,
    uint16_t sw, uint16_t sh, void *d, uint32_t ds, uint16_t dw, uint16_t dh,
    camera_blit_timing_t *t) {
    assert(ss==sw*2U && ds==preview_width*2U);
    calls++;
    last_source=s; last_destination=d; last_format=f;
    last_sw=sw; last_sh=sh; last_dw=dw; last_dh=dh;
    return result;
}
int camera_blit_rgb565(const void *s, uint32_t ss, camera_blit_format_t f,
    void *d, uint32_t ds, uint16_t w, uint16_t h, camera_blit_timing_t *t) {
    return camera_blit_rgb565_scaled(s,ss,f,w,h,d,ds,w,h,t);
}
"""

DISPLAY_MAIN = r"""
int main(void) {
    const uint16_t sizes[][2]={{1280,720},{1280,240},{640,720},{1024,600},{640,480}};
    for (unsigned i=0; i<sizeof(sizes)/sizeof(sizes[0]); i++) {
        uint16_t w=sizes[i][0], h=sizes[i][1];
        rt_bool_t scale=w>1024 || h>600, cpu=RT_TRUE;
        uint16_t dw=scale ? 1024 : w, dh=scale ? 600 : h;
        camera_frame_t frame={.data=input,.width=w,.height=h,
            .size=w*h*2U,.format=CAMERA_PIXEL_RGB565_LE};
        int before=calls;
        preview_buffer=preview_buffers[back_index];
        assert(camera_display_blit(&frame,&cpu)==0 && !cpu);
        assert(calls==before+1 && last_source==input);
        assert(last_sw==w && last_sh==h && last_dw==dw && last_dh==dh);
        assert(last_destination==preview_buffer+((600-dh)/2*1024+(1024-dw)/2)*2);
        assert(placed_width[back_index]==dw && placed_height[back_index]==dh);
        preview_swap=RT_TRUE;
        frame.format=CAMERA_PIXEL_RGB565_BE;
        assert(camera_display_blit(&frame,&cpu)==0);
        if (scale) assert(last_format==CAMERA_BLIT_RGB565_BE && !cpu);
        else assert(cpu);
        preview_swap=RT_FALSE;
        assert(camera_display_show_yuv422(input,w,h,NULL)==0);
        assert(last_format==CAMERA_BLIT_UYVY && last_source==input);
        assert(last_sw==w && last_sh==h && last_dw==dw && last_dh==dh);
        assert(buffers_free.value==1);
    }
    int before=submits;
    result=-1;
    assert(camera_display_show_yuv422(input,1280,720,NULL)<0);
    assert(buffers_free.value==1 && submits==before);
    before=calls;
    assert(camera_display_show_yuv422(input,1279,720,NULL)<0 && calls==before);
    return 0;
}
"""


def main():
    gcc = shutil.which("gcc")
    if not gcc:
        raise SystemExit("gcc is required for camera_preview_host_test")
    example = ROOT / "examples/take_photo_to_screen/src"
    display = (example / "display/camera_display.c").read_text(encoding="utf-8")
    blit = display.split("static int camera_display_blit(", 1)[1].split(
        "static int camera_display_submit(", 1)[0]
    yuv = display.split("int camera_display_show_yuv422(", 1)[1].split(
        "int camera_display_show_photo(", 1)[0]
    display_test = (DISPLAY_PREFIX + "\nstatic int camera_display_blit(" + blit
                    + "\nint camera_display_show_yuv422(" + yuv + DISPLAY_MAIN)
    with tempfile.TemporaryDirectory(prefix="camera_preview_") as directory:
        tmp = Path(directory)
        (tmp / "rtthread.h").write_text(RTTHREAD)
        for name, source in (("bus", BUS_MAIN), ("display", display_test)):
            test = tmp / (name + ".c")
            test.write_text(source, encoding="utf-8")
            binary = tmp / (name + ".exe")
            (tmp / "rtconfig.h").write_text("#define CAMERA_BUS_TYPE BUS_TYPE_BT656\n")
            subprocess.run([gcc, "-std=c99", "-Werror", "-I", str(tmp),
                            "-I", str(ROOT / "core/bus/data"),
                            "-I", str(example / "camera"), str(test),
                            "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
            print(f"camera_preview_host_test: {name} PASS")


if __name__ == "__main__":
    main()
