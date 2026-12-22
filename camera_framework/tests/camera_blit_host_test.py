#!/usr/bin/env python3
"""Run the real shared EPIC wrapper against a synchronous host SDK stub."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
RTTHREAD = r"""
#ifndef RTTHREAD_H
#define RTTHREAD_H
#include <stdint.h>
#include <stddef.h>
#include <assert.h>
typedef uint32_t rt_tick_t;
typedef int rt_bool_t;
struct rt_mutex { int locked; };
struct rt_semaphore { int value; };
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_EOK 0
#define RT_ERROR 1
#define RT_EINVAL 10
#define RT_ENOSYS 6
#define RT_WAITING_FOREVER (-1)
#define RT_IPC_FLAG_PRIO 0
#define RT_IPC_FLAG_FIFO 0
#define INIT_BOARD_EXPORT(fn)
int rt_mutex_init(struct rt_mutex *, const char *, int);
int rt_mutex_take(struct rt_mutex *, int);
int rt_mutex_release(struct rt_mutex *);
int rt_mutex_detach(struct rt_mutex *);
int rt_sem_init(struct rt_semaphore *, const char *, int, int);
int rt_sem_take(struct rt_semaphore *, int);
int rt_sem_release(struct rt_semaphore *);
int rt_kprintf(const char *, ...);
rt_tick_t rt_tick_get(void);
rt_tick_t rt_tick_from_millisecond(int);
#endif
"""
EPIC = r"""
#ifndef DRV_EPIC_H
#define DRV_EPIC_H
#include <string.h>
#include "rtthread.h"
typedef struct { int unused; } EPIC_HandleTypeDef;
typedef struct {
    uint8_t *data;
    struct { uint8_t *y_buf; } yuv;
    uint32_t color_mode, width, height, total_width, data_size;
    uint32_t alpha, color_en;
    struct { uint32_t scale_x, scale_y; int16_t pivot_x, pivot_y; } transform_cfg;
} EPIC_LayerConfigTypeDef;
#define EPIC_INPUT_SCALE_NONE 1024
#define EPIC_INPUT_YUV422_PACKED_UYVY 10
#define EPIC_COLOR_RGB565 20
#define EPIC_COLOR_RGB565_SWAP 30
void HAL_EPIC_LayerConfigInit(EPIC_LayerConfigTypeDef *);
void drv_gpu_open(void);
int drv_epic_blend(EPIC_LayerConfigTypeDef *, int,
                   EPIC_LayerConfigTypeDef *, void (*)(EPIC_HandleTypeDef *));
#define __DSB() ((void)0)
#endif
"""
MAIN = r"""
#include <stdio.h>
#include "camera_blit.c"
static int submit_count, open_count, timeout_job, fail_job, forever_count;
static rt_tick_t ticks;
static EPIC_LayerConfigTypeDef last_input, last_output;
static void (*pending)(EPIC_HandleTypeDef *);
int rt_mutex_init(struct rt_mutex *m, const char *n, int f) { m->locked=0; return 0; }
int rt_mutex_take(struct rt_mutex *m, int t) { assert(!m->locked); m->locked=1; return 0; }
int rt_mutex_release(struct rt_mutex *m) { assert(m->locked); m->locked=0; return 0; }
int rt_mutex_detach(struct rt_mutex *m) { return 0; }
int rt_sem_init(struct rt_semaphore *s, const char *n, int v, int f) { s->value=v; return 0; }
int rt_sem_release(struct rt_semaphore *s) { s->value++; return 0; }
int rt_sem_take(struct rt_semaphore *s, int timeout) {
    if (timeout == RT_WAITING_FOREVER) {
        assert(s_blit_lock.locked);
        assert(pending);
        forever_count++;
        pending(NULL);
        pending=NULL;
    }
    if (!s->value) return -2;
    s->value--;
    return 0;
}
int rt_kprintf(const char *f, ...) { return 0; }
rt_tick_t rt_tick_get(void) { return ++ticks; }
rt_tick_t rt_tick_from_millisecond(int ms) { return ms; }
void HAL_EPIC_LayerConfigInit(EPIC_LayerConfigTypeDef *l) { memset(l,0,sizeof(*l)); }
void drv_gpu_open(void) { open_count++; }
int drv_epic_blend(EPIC_LayerConfigTypeDef *in, int count,
                   EPIC_LayerConfigTypeDef *out, void (*cb)(EPIC_HandleTypeDef *)) {
    assert(s_blit_lock.locked);
    assert(s_epic_done.value == 0);
    assert(count == 1 && in[1].data == NULL);
    assert(out->color_mode == EPIC_COLOR_RGB565);
    submit_count++;
    last_input=in[0];
    last_output=*out;
    if (fail_job) return -1;
    if (timeout_job) pending=cb;
    else cb(NULL);
    return 0;
}
int main(void) {
    uint8_t input[64]={0}, output[96]={0};
    camera_blit_timing_t timing;
    assert(camera_blit_init() == 0);
    assert(camera_blit_rgb565(NULL,8,CAMERA_BLIT_RGB565_LE,output,8,4,2,NULL)<0);
    assert(camera_blit_rgb565(input,7,CAMERA_BLIT_RGB565_LE,output,8,4,2,NULL)<0);
    assert(camera_blit_rgb565(input,8,CAMERA_BLIT_UYVY,output,8,3,2,NULL)<0);
    assert(submit_count == 0);
    /* A stale callback token cannot satisfy a new operation. */
    s_epic_done.value=1;
    assert(camera_blit_rgb565(input,12,CAMERA_BLIT_UYVY,output,16,4,2,&timing)==0);
    assert(last_input.color_mode == EPIC_INPUT_YUV422_PACKED_UYVY);
    assert(last_input.yuv.y_buf == input);
    assert(last_input.total_width == 6 && last_output.total_width == 8);
    assert(last_input.data_size == 20 && last_output.data_size == 24);
    assert(last_input.alpha == 255 && last_output.color_en == 0);
    assert(timing.prepare > 0 && timing.submit > 0 && timing.wait > 0);
    assert(camera_blit_rgb565(input,8,CAMERA_BLIT_RGB565_LE,output,8,4,2,NULL)==0);
    assert(last_input.color_mode == EPIC_COLOR_RGB565);
    assert(camera_blit_rgb565(input,8,CAMERA_BLIT_RGB565_BE,output,8,4,2,NULL)==0);
    assert(last_input.color_mode == EPIC_COLOR_RGB565_SWAP);
    assert(last_input.transform_cfg.scale_x == EPIC_INPUT_SCALE_NONE);
    assert(last_input.transform_cfg.scale_y == EPIC_INPUT_SCALE_NONE);
    int scaled_before=submit_count;
    assert(camera_blit_rgb565_scaled(input,2560,CAMERA_BLIT_UYVY,1280,720,
                                     output,2048,1024,600,NULL)==0);
    assert(submit_count == scaled_before+1);
    assert(last_input.data == input && last_input.yuv.y_buf == input);
    assert(last_input.width == 1280 && last_input.height == 720);
    assert(last_output.width == 1024 && last_output.height == 600);
    assert(last_input.total_width == 1280 && last_output.total_width == 1024);
    assert(last_input.data_size == 1280*720*2);
    assert(last_output.data_size == 1024*600*2);
    assert(last_input.transform_cfg.scale_x == 1280);
    assert(last_input.transform_cfg.scale_y == 1228);
    assert(last_input.transform_cfg.pivot_x == 0 && last_input.transform_cfg.pivot_y == 0);
    assert(camera_blit_rgb565_scaled(input,2560,CAMERA_BLIT_UYVY,1279,720,
                                     output,2048,1024,600,NULL)<0);
    assert(camera_blit_rgb565_scaled(input,2558,CAMERA_BLIT_UYVY,1280,720,
                                     output,2048,1024,600,NULL)<0);
    assert(camera_blit_rgb565_scaled(input,2560,CAMERA_BLIT_UYVY,1280,720,
                                     output,2046,1024,600,NULL)<0);
    assert(camera_blit_rgb565_scaled(input,2560,CAMERA_BLIT_UYVY,1280,720,
                                     output,2048,0,600,NULL)<0);
    assert(submit_count == scaled_before+1);
    fail_job=1;
    assert(camera_blit_rgb565(input,8,CAMERA_BLIT_RGB565_LE,output,8,4,2,NULL)<0);
    assert(camera_blit_failed());
    int before=submit_count;
    assert(camera_blit_rgb565(input,8,CAMERA_BLIT_RGB565_LE,output,8,4,2,NULL)<0);
    assert(submit_count == before && open_count == before);
    /* Reset only the fake hardware state to exercise a separate boot. */
    s_epic_failed=0;
    fail_job=0;
    timeout_job=1;
    assert(camera_blit_rgb565(input,8,CAMERA_BLIT_RGB565_LE,output,8,4,2,NULL)<0);
    assert(camera_blit_failed() && forever_count == 1 && pending == NULL);
    assert(!s_blit_lock.locked);
    puts("camera_blit_host_test: PASS");
    return 0;
}
"""
STUB_MAIN = r"""
#include <assert.h>
#include "camera_blit.c"
int main(void) {
    camera_blit_timing_t t = {1,2,3,4};
    assert(!camera_blit_failed());
    assert(camera_blit_rgb565(NULL,0,CAMERA_BLIT_RGB565_LE,NULL,0,0,0,&t)==-RT_ENOSYS);
    assert(t.prepare==0 && t.submit==0 && t.wait==0 && t.cache==0);
    t.prepare=1;
    assert(camera_blit_rgb565_scaled(NULL,0,CAMERA_BLIT_UYVY,0,0,NULL,0,0,0,&t)==-RT_ENOSYS);
    assert(t.prepare==0 && t.submit==0 && t.wait==0 && t.cache==0);
    return 0;
}
"""


def main():
    gcc = shutil.which("gcc")
    if not gcc:
        raise SystemExit("gcc is required for camera_blit_host_test")
    with tempfile.TemporaryDirectory(prefix="camera_blit_") as directory:
        tmp = Path(directory)
        (tmp / "rtthread.h").write_text(RTTHREAD)
        (tmp / "rtconfig.h").write_text("")
        (tmp / "drv_epic.h").write_text(EPIC)
        for name, source, defines in (
            ("epic", MAIN, ["-DBSP_USING_EPIC"]),
            ("unsupported", STUB_MAIN, []),
            ("new_api", STUB_MAIN, ["-DBSP_USING_EPIC", "-DDRV_EPIC_NEW_API"]),
        ):
            (tmp / "test.c").write_text(source)
            binary = tmp / (name + ".exe")
            subprocess.run([gcc, "-std=c99", "-Werror", *defines,
                            "-I", str(tmp), "-I", str(ROOT / "examples/take_photo_to_screen/src/camera"),
                            str(tmp / "test.c"), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
    print("camera_blit_host_test: unsupported configurations PASS")


if __name__ == "__main__":
    main()
