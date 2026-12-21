/**
 * @file bf30a2.c
 * @brief BF30A2 SPI camera sensor driver for camera_handle.
 *
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026
 */

#include "bf30a2.h"

#include "../camera_driver_desc.h"
#include "bf30a2_regs.h"
#include "bf0_hal.h"
#include "camera_xclk.h"
#include "drv_io.h"
#include "rtdevice.h"
#include "rthw.h"
#include "sccb.h"
#include <string.h>

#define DBG_TAG "bf30a2"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

#include "data_bus_adapter.h"

#define BF30A2_LINE_BYTES         (BF30A2_WIDTH * 2U)
#define BF30A2_FRAME_TIMEOUT_MS   1000U

/* BF30A2 has no oscillator: the missing-MCLK case is a build error raised by
 * camera_xclk.c (CAMERA_XCLK_REQUIRED / CAMERA_XCLK_ENABLE). */

typedef enum
{
    PARSE_FIND_SYNC,
    PARSE_GET_TYPE,
    PARSE_FRAME_FORMAT,
    PARSE_FRAME_WIDTH_H,
    PARSE_FRAME_WIDTH_L,
    PARSE_FRAME_HEIGHT_H,
    PARSE_FRAME_HEIGHT_L,
    PARSE_LINE_NUM_H,
    PARSE_LINE_NUM_L,
    PARSE_DATA_SYNC_1,
    PARSE_DATA_SYNC_2,
    PARSE_DATA_SYNC_3,
    PARSE_DATA_TYPE,
    PARSE_DATA_SIZE_H,
    PARSE_DATA_SIZE_L,
    PARSE_PIXEL_DATA,
} bf30a2_parse_state_t;

typedef struct
{
    bus_adapter_t *adapter;
    rt_bool_t powered;
    rt_bool_t control_open;
    struct rt_semaphore frame_sem;
    rt_mutex_t lock;
    rt_thread_t thread;
    struct rt_semaphore exited;
    uint8_t line_yuv[BF30A2_LINE_BYTES];
    bf30a2_parse_state_t state;
    uint8_t ff_count;
    uint16_t frame_width;
    uint16_t frame_height;
    uint16_t line_num;
    uint16_t data_size;
    uint16_t data_pos;
    uint16_t lines_received;
    uint16_t chip_id;
    uint8_t *frame_buffer;
    rt_size_t frame_capacity;
    rt_size_t frame_size;
    rt_bool_t in_frame;
    rt_bool_t frame_ready;
    rt_bool_t initialized;
    rt_bool_t open;
    rt_bool_t running;
    volatile rt_bool_t stop_request;
    camera_capture_done_callback_t async_callback;
    void *async_context;
    camera_stream_frame_callback_t stream_callback;
    void *stream_context;
    uint8_t *stream_buffers[2];
    rt_size_t stream_buffer_size;
    uint8_t stream_buffer_index;
    uint32_t sequence;
} bf30a2_device_t;

static bf30a2_device_t s_device;

typedef struct
{
    uint32_t xclk_frequency_hz;
} bf30a2_hw_config_t;

static const bf30a2_hw_config_t g_hw_config =
{
    .xclk_frequency_hz = 24000000U,
};

static const pixformat_t s_pixformats[] =
{
    PIXFORMAT_RGB565,
};

static const framesize_t s_framesizes[] =
{
    FRAMESIZE_240X320,
};

static const camera_capabilities_t s_capabilities =
{
    .pixformats = s_pixformats,
    .num_pixformats = sizeof(s_pixformats) / sizeof(s_pixformats[0]),
    .framesizes = s_framesizes,
    .num_framesizes = sizeof(s_framesizes) / sizeof(s_framesizes[0]),
    .max_buffer_size = BF30A2_FRAME_SIZE,
};

static const camera_capture_config_t s_default_config =
{
    .pixformat = PIXFORMAT_RGB565,
    .framesize = FRAMESIZE_240X320,
    .quality = 0,
};

static int bf30a2_open(void);
static int bf30a2_close(void);
static int bf30a2_set_pixformat(pixformat_t pixformat);
static int bf30a2_set_framesize(framesize_t framesize);
static rt_size_t bf30a2_capture(void *buffer, rt_size_t buffer_size);
static int bf30a2_capture_async(void *buffer,
                                rt_size_t buffer_size,
                                camera_capture_done_callback_t callback,
                                void *context);
static int bf30a2_start_stream(const camera_stream_start_args_t *args);
static int bf30a2_stop_stream(void);

const camera_device_ops_t bf30a2_ops =
{
    .capabilities = &s_capabilities,
    .default_config = &s_default_config,
    .open = bf30a2_open,
    .close = bf30a2_close,
    .set_pixformat = bf30a2_set_pixformat,
    .set_framesize = bf30a2_set_framesize,
    .set_quality = RT_NULL,
    .capture = bf30a2_capture,
    .capture_async = bf30a2_capture_async,
    .start_stream = bf30a2_start_stream,
    .stop_stream = bf30a2_stop_stream,
};

CAMERA_DRIVER_EXPORT(bf30a2, &bf30a2_ops);

static uint8_t clamp8(int value)
{
    if (value < 0)
    {
        return 0U;
    }
    if (value > 255)
    {
        return 255U;
    }
    return (uint8_t)value;
}

static void yuv422_line_to_rgb565(const uint8_t *yuv, uint8_t *rgb)
{
    uint32_t x;

    for (x = 0; x < BF30A2_WIDTH; x += 2U)
    {
        int y0 = yuv[0];
        int cb = yuv[1] - 128;
        int y1 = yuv[2];
        int cr = yuv[3] - 128;
        uint16_t p0;
        uint16_t p1;

        yuv += 4;
        p0 = (uint16_t)(((clamp8(y0 + ((359 * cr) >> 8)) & 0xf8U) << 8) |
                        ((clamp8(y0 - ((88 * cb + 183 * cr) >> 8)) & 0xfcU) << 3) |
                        (clamp8(y0 + ((454 * cb) >> 8)) >> 3));
        p1 = (uint16_t)(((clamp8(y1 + ((359 * cr) >> 8)) & 0xf8U) << 8) |
                        ((clamp8(y1 - ((88 * cb + 183 * cr) >> 8)) & 0xfcU) << 3) |
                        (clamp8(y1 + ((454 * cb) >> 8)) >> 3));
        *rgb++ = (uint8_t)(p0 >> 8);
        *rgb++ = (uint8_t)p0;
        *rgb++ = (uint8_t)(p1 >> 8);
        *rgb++ = (uint8_t)p1;
    }
}

static void parse_reset(bf30a2_device_t *dev)
{
    dev->state = PARSE_FIND_SYNC;
    dev->ff_count = 0;
    dev->frame_width = 0;
    dev->frame_height = 0;
    dev->line_num = 0;
    dev->data_size = 0;
    dev->data_pos = 0;
    dev->lines_received = 0;
    dev->in_frame = RT_FALSE;
    dev->frame_ready = RT_FALSE;
    dev->frame_size = 0;
}

static void frame_start(bf30a2_device_t *dev)
{
    dev->in_frame = RT_TRUE;
    dev->lines_received = 0;
}

static void frame_complete(bf30a2_device_t *dev)
{
    if (!dev->in_frame || dev->lines_received < (BF30A2_HEIGHT * 8U / 10U))
    {
        dev->in_frame = RT_FALSE;
        return;
    }

    dev->frame_ready = RT_TRUE;
    dev->frame_size = BF30A2_FRAME_SIZE;
    dev->sequence++;

    if (dev->stream_callback != RT_NULL)
    {
        camera_stream_frame_t frame = {0};

        frame.buffer_index = dev->stream_buffer_index;
        frame.buffer = dev->frame_buffer;
        frame.buffer_size = dev->stream_buffer_size;
        frame.frame_size = BF30A2_FRAME_SIZE;
        frame.sequence = dev->sequence;
        frame.is_complete = RT_TRUE;
        dev->stream_callback(dev->stream_context, &frame);
        dev->stream_buffer_index ^= 1U;
        dev->frame_buffer = dev->stream_buffers[dev->stream_buffer_index];
        dev->frame_capacity = dev->stream_buffer_size;
        parse_reset(dev);
        return;
    }

    dev->in_frame = RT_FALSE;
}

static void line_complete(bf30a2_device_t *dev)
{
    if (dev->in_frame && dev->line_num < BF30A2_HEIGHT &&
        dev->frame_buffer != RT_NULL &&
        dev->frame_capacity >= BF30A2_FRAME_SIZE)
    {
        yuv422_line_to_rgb565(dev->line_yuv,
                              dev->frame_buffer +
                              ((uint32_t)dev->line_num * BF30A2_LINE_BYTES));
        dev->lines_received++;
    }
}

static void parse_byte(bf30a2_device_t *dev, uint8_t value)
{
    switch (dev->state)
    {
    case PARSE_FIND_SYNC:
        if (value == 0xffU)
        {
            dev->ff_count++;
            if (dev->ff_count >= 3U)
            {
                dev->state = PARSE_GET_TYPE;
                dev->ff_count = 0;
            }
        }
        else
        {
            dev->ff_count = 0;
        }
        break;
    case PARSE_GET_TYPE:
        if (value == 0x01U)
        {
            dev->state = PARSE_FRAME_FORMAT;
        }
        else if (value == 0x02U)
        {
            dev->state = PARSE_LINE_NUM_H;
        }
        else if (value == 0x00U)
        {
            frame_complete(dev);
            dev->state = PARSE_FIND_SYNC;
        }
        else
        {
            dev->state = PARSE_FIND_SYNC;
            dev->ff_count = value == 0xffU ? 1U : 0U;
        }
        break;
    case PARSE_FRAME_FORMAT:
        dev->state = value == 0x00U ? PARSE_FRAME_WIDTH_H : PARSE_FIND_SYNC;
        break;
    case PARSE_FRAME_WIDTH_H:
        dev->frame_width = (uint16_t)value << 8;
        dev->state = PARSE_FRAME_WIDTH_L;
        break;
    case PARSE_FRAME_WIDTH_L:
        dev->frame_width |= value;
        dev->state = PARSE_FRAME_HEIGHT_H;
        break;
    case PARSE_FRAME_HEIGHT_H:
        dev->frame_height = (uint16_t)value << 8;
        dev->state = PARSE_FRAME_HEIGHT_L;
        break;
    case PARSE_FRAME_HEIGHT_L:
        dev->frame_height |= value;
        if (dev->frame_width == BF30A2_WIDTH &&
            dev->frame_height == BF30A2_HEIGHT)
        {
            frame_start(dev);
        }
        dev->state = PARSE_FIND_SYNC;
        dev->ff_count = 0;
        break;
    case PARSE_LINE_NUM_H:
        dev->line_num = (uint16_t)value << 8;
        dev->state = PARSE_LINE_NUM_L;
        break;
    case PARSE_LINE_NUM_L:
        dev->line_num |= value;
        dev->state = PARSE_DATA_SYNC_1;
        break;
    case PARSE_DATA_SYNC_1:
        dev->state = value == 0xffU ? PARSE_DATA_SYNC_2 : PARSE_FIND_SYNC;
        break;
    case PARSE_DATA_SYNC_2:
        dev->state = value == 0xffU ? PARSE_DATA_SYNC_3 : PARSE_FIND_SYNC;
        break;
    case PARSE_DATA_SYNC_3:
        dev->state = value == 0xffU ? PARSE_DATA_TYPE : PARSE_FIND_SYNC;
        break;
    case PARSE_DATA_TYPE:
        dev->state = value == 0x40U ? PARSE_DATA_SIZE_H : PARSE_FIND_SYNC;
        break;
    case PARSE_DATA_SIZE_H:
        dev->data_size = (uint16_t)value << 8;
        dev->state = PARSE_DATA_SIZE_L;
        break;
    case PARSE_DATA_SIZE_L:
        dev->data_size |= value;
        if (dev->data_size == BF30A2_LINE_BYTES)
        {
            dev->data_pos = 0;
            dev->state = PARSE_PIXEL_DATA;
        }
        else
        {
            dev->state = PARSE_FIND_SYNC;
        }
        break;
    case PARSE_PIXEL_DATA:
        dev->line_yuv[dev->data_pos++] = value;
        if (dev->data_pos >= BF30A2_LINE_BYTES)
        {
            line_complete(dev);
            dev->state = PARSE_FIND_SYNC;
            dev->ff_count = 0;
        }
        break;
    default:
        parse_reset(dev);
        break;
    }
}

static void capture_thread(void *arg)
{
    bf30a2_device_t *dev = arg;
    while (!dev->stop_request)
    {
        const uint8_t *data;
        uint32_t length;
        if (bus_adapter_read_span(dev->adapter, &data, &length) != BUS_OK)
            break;
        for (uint32_t i = 0; i < length && !dev->stop_request; ++i)
        {
            parse_byte(dev, data[i]);
            if (dev->frame_ready && !dev->stream_callback)
            {
                dev->stop_request = RT_TRUE;
                break;
            }
        }
    }
    bus_adapter_stop(dev->adapter);
    camera_capture_done_callback_t done = dev->async_callback;
    void *context = dev->async_context;
    rt_bool_t ready = dev->frame_ready;
    dev->async_callback = RT_NULL;
    dev->async_context = RT_NULL;
    if (dev->stream_callback)
    {
        dev->stream_callback = RT_NULL;
        dev->stream_context = RT_NULL;
    }
    else if (!done)
        rt_sem_release(&dev->frame_sem);
    rt_sem_release(&dev->exited);
    if (done)
        done(context, ready ? CAMERA_OK : CAMERA_ERROR, ready ? BF30A2_FRAME_SIZE : 0);
}

static int sensor_check_id(void)
{
    uint8_t high;
    uint8_t low;
    int ret;

    ret = sccb_read_checked(BF30A2_ADDR, 0xfc, &high);
    if (ret == RT_EOK)
    {
        ret = sccb_read_checked(BF30A2_ADDR, 0xfd, &low);
    }
    if (ret != RT_EOK)
    {
        return ret;
    }

    s_device.chip_id = (uint16_t)(((uint16_t)high << 8) | low);
    if (s_device.chip_id != BF30A2_CHIP_ID)
    {
        LOG_E("unexpected chip ID: 0x%04x", s_device.chip_id);
        return -RT_ERROR;
    }
    LOG_I("Detected BF30A2, ID=0x%04x", s_device.chip_id);
    return RT_EOK;
}

static int sensor_load_regs(void)
{
    uint32_t i;
    uint8_t pda;
    int ret = RT_EOK;

    for (i = 0; bf30a2_default_regs[i].reg != BF30A2_REGLIST_TAIL; i++)
    {
        if (bf30a2_default_regs[i].reg == BF30A2_REG_DELAY)
        {
            rt_thread_mdelay(bf30a2_default_regs[i].value);
            continue;
        }
        ret = sccb_write(BF30A2_ADDR, (uint8_t)bf30a2_default_regs[i].reg,
                            bf30a2_default_regs[i].value);
        if (ret != RT_EOK)
        {
            return ret;
        }
        if (bf30a2_default_regs[i].reg == 0xf2U)
        {
            rt_thread_mdelay(10);
        }
    }

    if (sccb_read_checked(BF30A2_ADDR, 0xcf, &pda) == RT_EOK && (pda & 0x01U) != 0U)
    {
        ret = sccb_write(BF30A2_ADDR, 0xcf, 0xb0);
        rt_thread_mdelay(10);
    }
    return ret;
}

static int xclk_start(void)
{
    return camera_xclk_start(g_hw_config.xclk_frequency_hz) == CAMERA_XCLK_OK ?
           RT_EOK : -RT_ERROR;
}

static void xclk_stop(void)
{
    camera_xclk_stop();
}

static int allocate_runtime(void)
{
    int ret;

    if (s_device.initialized)
    {
        return RT_EOK;
    }
    ret = rt_sem_init(&s_device.frame_sem, "bf30_frm", 0, RT_IPC_FLAG_FIFO);
    if (ret != RT_EOK)
        return ret;
    ret = rt_sem_init(&s_device.exited, "bf_exit", 0, RT_IPC_FLAG_FIFO);
    if (ret != RT_EOK)
    {
        rt_sem_detach(&s_device.frame_sem);
        return ret;
    }
    s_device.lock = rt_mutex_create("bf30a2", RT_IPC_FLAG_PRIO);
    if (s_device.lock == RT_NULL)
    {
        rt_sem_detach(&s_device.frame_sem);
        rt_sem_detach(&s_device.exited);
        return -RT_ENOMEM;
    }
    s_device.initialized = RT_TRUE;
    return RT_EOK;
}

/* Serialize capture ownership under lock. An async callback may rearm. */
static rt_bool_t capture_busy(void)
{
    if (s_device.running && rt_sem_take(&s_device.exited, 0) == RT_EOK)
    {
        s_device.running = RT_FALSE;
        s_device.thread = RT_NULL;
    }
    return s_device.running;
}

static int start_capture_locked(uint8_t *buffer, rt_size_t size)
{
    if (!s_device.open || capture_busy() ||
        buffer == RT_NULL || size < BF30A2_FRAME_SIZE)
    {
        return -RT_EINVAL;
    }

    rt_sem_control(&s_device.frame_sem, RT_IPC_CMD_RESET, RT_NULL);
    parse_reset(&s_device);
    s_device.frame_buffer = buffer;
    s_device.frame_capacity = size;
    s_device.stop_request = RT_FALSE;
    s_device.running = RT_TRUE;
    if (bus_adapter_start(s_device.adapter) != BUS_OK)
    {
        s_device.running = RT_FALSE;
        return -RT_ERROR;
    }
    s_device.thread = rt_thread_create("bf30a2",
                                      capture_thread,
                                      &s_device,
                                      2048,
                                      RT_THREAD_PRIORITY_HIGH,
                                      10);
    if (s_device.thread == RT_NULL)
    {
        bus_adapter_stop(s_device.adapter);
        s_device.running = RT_FALSE;
        return -RT_ENOMEM;
    }
    if (rt_thread_startup(s_device.thread) != RT_EOK)
    {
        rt_thread_delete(s_device.thread);
        s_device.thread = RT_NULL;
        bus_adapter_stop(s_device.adapter);
        s_device.running = RT_FALSE;
        return -RT_ERROR;
    }
    return RT_EOK;
}

static void stop_capture_locked(void)
{
    if (!s_device.running)
    {
        return;
    }
    s_device.stop_request = RT_TRUE;
    rt_sem_take(&s_device.exited, RT_WAITING_FOREVER);
    s_device.running = RT_FALSE;
    s_device.thread = RT_NULL;
}

static int bf30a2_open(void)
{
    int ret;

    ret = allocate_runtime();
    if (ret != RT_EOK)
    {
        return ret;
    }
    if (s_device.open)
    {
        return RT_EOK;
    }

    ret = xclk_start();
    if (ret == RT_EOK)
    {
        /* Stabilize XCLK before the board releases PDN. */
        rt_thread_mdelay(10);
        BSP_CAMERA_PowerDown();
        rt_thread_mdelay(30);
        BSP_CAMERA_PowerUp();
        s_device.powered = RT_TRUE;
        const sccb_config_t config = {.timeout_ms = 1000, .max_hz = 100000};
        ret = sccb_init(&config);
        s_device.control_open = (ret == RT_EOK);
    }
    if (ret == RT_EOK)
    {
        ret = sensor_check_id();
    }
    if (ret == RT_EOK)
    {
        ret = sensor_load_regs();
    }
    if (ret == RT_EOK)
    {
        bus_adapter_t *adapter = bus_adapter_current();
        if (!adapter || bus_adapter_init(adapter) != BUS_OK)
            ret = -RT_ERROR;
        else
            s_device.adapter = adapter;
    }
    if (ret != RT_EOK)
    {
        bf30a2_close();
        return ret;
    }

    s_device.open = RT_TRUE;
    return RT_EOK;
}

static int bf30a2_close(void)
{
    if (s_device.running && s_device.thread == rt_thread_self())
        return -RT_EBUSY;
    if (s_device.lock != RT_NULL)
    {
        rt_mutex_take(s_device.lock, RT_WAITING_FOREVER);
        stop_capture_locked();
        rt_mutex_release(s_device.lock);
    }
    if (s_device.adapter)
    {
        if (bus_adapter_deinit(s_device.adapter) != BUS_OK)
            return -RT_ERROR;
        s_device.adapter = RT_NULL;
    }
    if (s_device.control_open)
    {
        sccb_deinit();
        s_device.control_open = RT_FALSE;
    }
    if (s_device.powered)
    {
        BSP_CAMERA_PowerDown();
        s_device.powered = RT_FALSE;
    }
    xclk_stop();
    s_device.open = RT_FALSE;
    return RT_EOK;
}

static int bf30a2_set_pixformat(pixformat_t pixformat)
{
    return pixformat == PIXFORMAT_RGB565 ? RT_EOK : -RT_EINVAL;
}

static int bf30a2_set_framesize(framesize_t framesize)
{
    return framesize == FRAMESIZE_240X320 ? RT_EOK : -RT_EINVAL;
}

static rt_size_t bf30a2_capture(void *buffer, rt_size_t buffer_size)
{
    rt_int32_t timeout = (rt_int32_t)
        ((BF30A2_FRAME_TIMEOUT_MS * RT_TICK_PER_SECOND + 999U) / 1000U);
    rt_size_t frame_size = 0;

    if (s_device.lock == RT_NULL)
    {
        return 0;
    }
    rt_mutex_take(s_device.lock, RT_WAITING_FOREVER);
    if (start_capture_locked((uint8_t *)buffer, buffer_size) == RT_EOK)
    {
        rt_mutex_release(s_device.lock);
        if (rt_sem_take(&s_device.frame_sem, timeout) == RT_EOK)
        {
            frame_size = s_device.frame_size;
        }
        rt_mutex_take(s_device.lock, RT_WAITING_FOREVER);
        stop_capture_locked();
    }
    rt_mutex_release(s_device.lock);
    return frame_size;
}

static int bf30a2_capture_async(void *buffer,
                                rt_size_t buffer_size,
                                camera_capture_done_callback_t callback,
                                void *context)
{
    int ret;

    if (callback == RT_NULL || s_device.lock == RT_NULL)
    {
        return -RT_EINVAL;
    }
    rt_mutex_take(s_device.lock, RT_WAITING_FOREVER);
    if (capture_busy())
    {
        rt_mutex_release(s_device.lock);
        return -RT_EBUSY;
    }
    s_device.async_callback = callback;
    s_device.async_context = context;
    ret = start_capture_locked((uint8_t *)buffer, buffer_size);
    if (ret != RT_EOK)
    {
        s_device.async_callback = RT_NULL;
        s_device.async_context = RT_NULL;
    }
    rt_mutex_release(s_device.lock);
    return ret;
}

static int bf30a2_start_stream(const camera_stream_start_args_t *args)
{
    int ret;

    if (args == RT_NULL || !args->frame_callback || args->mode != CAMERA_STREAM_MODE_FRAME ||
        args->buffers[0] == RT_NULL ||
        args->buffers[1] == RT_NULL || args->buffer_size < BF30A2_FRAME_SIZE ||
        s_device.lock == RT_NULL)
    {
        return -RT_EINVAL;
    }
    rt_mutex_take(s_device.lock, RT_WAITING_FOREVER);
    if (capture_busy())
    {
        rt_mutex_release(s_device.lock);
        return -RT_EBUSY;
    }
    s_device.stream_buffers[0] = (uint8_t *)args->buffers[0];
    s_device.stream_buffers[1] = (uint8_t *)args->buffers[1];
    s_device.stream_buffer_size = args->buffer_size;
    s_device.stream_buffer_index = 0;
    s_device.stream_callback = args->frame_callback;
    s_device.stream_context = args->callback_context;
    ret = start_capture_locked(s_device.stream_buffers[0], args->buffer_size);
    if (ret != RT_EOK)
    {
        s_device.stream_callback = RT_NULL;
        s_device.stream_context = RT_NULL;
    }
    rt_mutex_release(s_device.lock);
    return ret;
}

static int bf30a2_stop_stream(void)
{
    if (s_device.running && s_device.thread == rt_thread_self())
    {
        s_device.stop_request = RT_TRUE;
        return RT_EOK;
    }
    if (s_device.lock == RT_NULL)
    {
        return RT_EOK;
    }
    rt_mutex_take(s_device.lock, RT_WAITING_FOREVER);
    stop_capture_locked();
    s_device.stream_callback = RT_NULL;
    s_device.stream_context = RT_NULL;
    s_device.stream_buffers[0] = RT_NULL;
    s_device.stream_buffers[1] = RT_NULL;
    rt_mutex_release(s_device.lock);
    return RT_EOK;
}
