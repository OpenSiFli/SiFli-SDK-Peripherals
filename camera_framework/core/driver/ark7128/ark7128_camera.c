/* SPDX-License-Identifier: Apache-2.0 */
#include "camera_driver_desc.h"
#include "camera_sensor_runtime.h"

#if defined(CAMERA_ARK7128_VIDEO_CVBS_PAL)
#define ARK_FRAME_SIZE FRAMESIZE_720X288
#define ARK_FRAME_BYTES (720U * 288U * 2U)
#elif defined(CAMERA_ARK7128_VIDEO_AHD_720P_25) || defined(CAMERA_ARK7128_VIDEO_AHD_720P_30)
#define ARK_FRAME_SIZE FRAMESIZE_HD
#define ARK_FRAME_BYTES (1280U * 720U * 2U)
#else
#define ARK_FRAME_SIZE FRAMESIZE_720X240
#define ARK_FRAME_BYTES (720U * 240U * 2U)
#endif

static camera_sensor_runtime_t s_runtime;
/* ARK7128 YUV422 is packed UYVY. CVBS delivers one field per event. */
static const pixformat_t s_formats[] = {
    PIXFORMAT_YUV422,
};
static const framesize_t s_sizes[] = {ARK_FRAME_SIZE};
static const camera_capabilities_t s_capabilities =
{
    .pixformats = s_formats,
    .num_pixformats = sizeof(s_formats) / sizeof(s_formats[0]),
    .framesizes = s_sizes,
    .num_framesizes = 1,
    .max_buffer_size = ARK_FRAME_BYTES,
};
static const camera_capture_config_t s_default =
{
    .pixformat = PIXFORMAT_YUV422,
    .framesize = ARK_FRAME_SIZE,
};
static const camera_sensor_runtime_config_t s_config =
{
    .adapter_name = CAMERA_DATA_BUS_ADAPTER_NAME,
    .adapter_type = BUS_TYPE_BT656,
    .frame_timeout_ms = 1500U,
    .default_config = &s_default,
};

static int ark_camera_open(void)
{
    /* Decoder init/deinit is owned by the SDK BT.656 decoder driver. */
    return camera_sensor_runtime_open(&s_runtime, &s_config);
}

static int ark_camera_close(void)
{
    return camera_sensor_runtime_close(&s_runtime);
}

static int ark_camera_format(pixformat_t format)
{
    for (unsigned i = 0; i < s_capabilities.num_pixformats; ++i)
        if (s_formats[i] == format)
            return camera_sensor_runtime_set_pixformat(&s_runtime, format);
    return -RT_EINVAL;
}

static int ark_camera_size(framesize_t size)
{
    if (size != ARK_FRAME_SIZE)
        return -RT_EINVAL;
    return camera_sensor_runtime_set_framesize(&s_runtime, size);
}

static rt_size_t ark_camera_capture(void *buffer, rt_size_t size)
{
    return camera_sensor_runtime_capture(&s_runtime, buffer, size);
}

static rt_size_t ark_camera_capture_timeout(void *buffer, rt_size_t size, uint32_t timeout_ms)
{
    return camera_sensor_runtime_capture_timeout(&s_runtime, buffer, size, timeout_ms);
}

static int ark_camera_async(void *buffer, rt_size_t size,
                            camera_capture_done_callback_t callback, void *context)
{
    return camera_sensor_runtime_capture_async(&s_runtime, buffer, size, callback, context);
}

static int ark_camera_stream(const camera_stream_start_args_t *args)
{
    return camera_sensor_runtime_start_stream(&s_runtime, args);
}

static int ark_camera_stop(void)
{
    return camera_sensor_runtime_stop_stream(&s_runtime);
}

static rt_bool_t ark_camera_valid(const camera_stream_frame_t *frame)
{
    return camera_sensor_runtime_stream_frame_is_valid(&s_runtime, frame);
}

static int ark_camera_release_frame(const camera_stream_frame_t *frame)
{
    return camera_sensor_runtime_release_stream_frame(&s_runtime, frame);
}

static const camera_device_ops_t s_camera_ops =
{
    .capabilities = &s_capabilities,
    .default_config = &s_default,
    .open = ark_camera_open,
    .close = ark_camera_close,
    .set_pixformat = ark_camera_format,
    .set_framesize = ark_camera_size,
    .capture = ark_camera_capture,
    .capture_timeout = ark_camera_capture_timeout,
    .capture_async = ark_camera_async,
    .start_stream = ark_camera_stream,
    .stop_stream = ark_camera_stop,
    .is_stream_frame_valid = ark_camera_valid,
    .release_stream_frame = ark_camera_release_frame,
    .stream_buffers_external = RT_TRUE,
};
CAMERA_DRIVER_EXPORT(ark7128, &s_camera_ops);
