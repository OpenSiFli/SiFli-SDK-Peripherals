/* SPDX-License-Identifier: Apache-2.0 */
#include "camera_blit.h"
#include <rtconfig.h>
#include <string.h>
#if defined(BSP_USING_EPIC) && !defined(DRV_EPIC_NEW_API)
#include <drv_epic.h>

static struct rt_mutex s_blit_lock;
static struct rt_semaphore s_epic_done;
static volatile rt_bool_t s_epic_failed;
static rt_bool_t s_initialized;

static void camera_blit_done(EPIC_HandleTypeDef *epic)
{
    (void)epic;
    rt_sem_release(&s_epic_done);
}

static int camera_blit_init(void)
{
    int result = rt_mutex_init(&s_blit_lock, "cam_blit", RT_IPC_FLAG_PRIO);
    if (result != RT_EOK)
        return result;
    result = rt_sem_init(&s_epic_done, "cam_epic", 0, RT_IPC_FLAG_FIFO);
    if (result != RT_EOK)
    {
        rt_mutex_detach(&s_blit_lock);
        return result;
    }
    s_initialized = RT_TRUE;
    return RT_EOK;
}
INIT_BOARD_EXPORT(camera_blit_init);

rt_bool_t camera_blit_failed(void)
{
    return s_epic_failed;
}

int camera_blit_rgb565_scaled(const void *source, uint32_t source_stride,
                              camera_blit_format_t format,
                              uint16_t source_width, uint16_t source_height,
                              void *destination, uint32_t destination_stride,
                              uint16_t destination_width,
                              uint16_t destination_height,
                              camera_blit_timing_t *timing)
{
    camera_blit_timing_t measured = {0};
    int result = -RT_ERROR;
    if (!source || !destination || !source_width || !source_height ||
        !destination_width || !destination_height ||
        source_stride < (uint32_t)source_width * 2U ||
        destination_stride < (uint32_t)destination_width * 2U ||
        ((source_stride | destination_stride) & 1U) ||
        source_stride / 2U > UINT16_MAX || destination_stride / 2U > UINT16_MAX ||
        (unsigned)format > CAMERA_BLIT_RGB565_BE ||
        (format == CAMERA_BLIT_UYVY && (source_width & 1U)))
        return -RT_EINVAL;
    if (!s_initialized)
        return -RT_ERROR;

    rt_mutex_take(&s_blit_lock, RT_WAITING_FOREVER);
    if (s_epic_failed)
        goto done;
    rt_tick_t started = rt_tick_get();
    drv_gpu_open();
    while (rt_sem_take(&s_epic_done, 0) == RT_EOK) {}

    /* The SDK cache manager inspects two descriptors for a single input. */
    EPIC_LayerConfigTypeDef layers[2] = {0};
    EPIC_LayerConfigTypeDef output;
    HAL_EPIC_LayerConfigInit(&layers[0]);
    layers[0].data = (uint8_t *)source;
    layers[0].color_mode = format == CAMERA_BLIT_UYVY ?
        EPIC_INPUT_YUV422_PACKED_UYVY : format == CAMERA_BLIT_RGB565_BE ?
        EPIC_COLOR_RGB565_SWAP : EPIC_COLOR_RGB565;
    if (format == CAMERA_BLIT_UYVY)
        layers[0].yuv.y_buf = (uint8_t *)source;
    layers[0].width = source_width;
    layers[0].height = source_height;
    layers[0].total_width = source_stride / 2U;
    layers[0].data_size = (uint32_t)(source_height - 1U) * source_stride + source_width * 2U;
    layers[0].alpha = 255;
    layers[0].transform_cfg.scale_x =
        ((uint32_t)source_width * EPIC_INPUT_SCALE_NONE) / destination_width;
    layers[0].transform_cfg.scale_y =
        ((uint32_t)source_height * EPIC_INPUT_SCALE_NONE) / destination_height;
    if (layers[0].transform_cfg.scale_x == 0U)
        layers[0].transform_cfg.scale_x = 1U;
    if (layers[0].transform_cfg.scale_y == 0U)
        layers[0].transform_cfg.scale_y = 1U;
    layers[0].transform_cfg.pivot_x = 0;
    layers[0].transform_cfg.pivot_y = 0;

    HAL_EPIC_LayerConfigInit(&output);
    output.data = destination;
    /* RGB565_SWAP is supported only as input by the SDK HAL. */
    output.color_mode = EPIC_COLOR_RGB565;
    output.width = destination_width;
    output.total_width = destination_stride / 2U;
    output.height = destination_height;
    output.data_size = (uint32_t)(destination_height - 1U) * destination_stride + destination_width * 2U;
    output.color_en = RT_FALSE;
    measured.prepare = rt_tick_get() - started;
    started = rt_tick_get();
    if (drv_epic_blend(layers, 1, &output, camera_blit_done) != RT_EOK)
    {
        measured.submit = rt_tick_get() - started;
        /* A failed SDK submission can retain its global GPU lock. */
        s_epic_failed = RT_TRUE;
        rt_kprintf("camera: EPIC submit failed, disabled until reboot\n");
        goto done;
    }
    measured.submit = rt_tick_get() - started;
    started = rt_tick_get();
    if (rt_sem_take(&s_epic_done, rt_tick_from_millisecond(100)) != RT_EOK)
    {
        measured.wait = rt_tick_get() - started;
        /* No per-job abort exists. Neither buffer may be recycled yet. */
        s_epic_failed = RT_TRUE;
        rt_kprintf("camera: EPIC timeout, retaining buffers until completion\n");
        rt_sem_take(&s_epic_done, RT_WAITING_FOREVER);
        goto done;
    }
    measured.wait = rt_tick_get() - started;
    started = rt_tick_get();
    /* SDK gpu_unlock invalidates the destination before invoking our callback.
     * It also cleans input/output before DMA, including strided canvases. */
    __DSB();
    measured.cache = rt_tick_get() - started;
    result = RT_EOK;
done:
    if (timing)
        *timing = measured;
    rt_mutex_release(&s_blit_lock);
    return result;
}
#else
rt_bool_t camera_blit_failed(void)
{
    return RT_FALSE;
}
int camera_blit_rgb565_scaled(const void *source, uint32_t source_stride,
                              camera_blit_format_t format,
                              uint16_t source_width, uint16_t source_height,
                              void *destination, uint32_t destination_stride,
                              uint16_t destination_width,
                              uint16_t destination_height,
                              camera_blit_timing_t *timing)
{
    (void)source;
    (void)source_stride;
    (void)format;
    (void)destination;
    (void)destination_stride;
    (void)source_width;
    (void)source_height;
    (void)destination_width;
    (void)destination_height;
    if (timing)
        memset(timing, 0, sizeof(*timing));
    return -RT_ENOSYS;
}
#endif

int camera_blit_rgb565(const void *source, uint32_t source_stride,
                       camera_blit_format_t format, void *destination,
                       uint32_t destination_stride, uint16_t width,
                       uint16_t height, camera_blit_timing_t *timing)
{
    return camera_blit_rgb565_scaled(source, source_stride, format, width, height,
                                    destination, destination_stride, width,
                                    height, timing);
}
