/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CAMERA_BLIT_H
#define CAMERA_BLIT_H

#include <rtthread.h>
#include <stdint.h>

typedef enum
{
    CAMERA_BLIT_UYVY,
    CAMERA_BLIT_RGB565_LE,
    CAMERA_BLIT_RGB565_BE,
} camera_blit_format_t;

typedef struct
{
    rt_tick_t prepare;
    rt_tick_t submit;
    rt_tick_t wait;
    rt_tick_t cache;
} camera_blit_timing_t;

/* Synchronous SDK EPIC operation with sleeping completion wait. Output is
 * little-endian RGB565. Strides are bytes, at least width * 2, and even.
 * Buffers must be EPIC-accessible, non-overlapping, and remain exclusively
 * owned until return. Cache-line neighbours must also remain unmodified.
 * On completion timeout ownership is retained until the callback arrives.
 * A hardware failure disables further example EPIC jobs until reboot.
 * timing may be NULL. Unsupported SDK configurations return -RT_ENOSYS. */
int camera_blit_rgb565(const void *source, uint32_t source_stride,
                       camera_blit_format_t format, void *destination,
                       uint32_t destination_stride, uint16_t width,
                       uint16_t height, camera_blit_timing_t *timing);
/* Scale the entire source to the destination rectangle independently in X/Y.
 * Each stride must hold its own rectangle width. The ownership and completion
 * contract above also applies to this operation. */
int camera_blit_rgb565_scaled(const void *source, uint32_t source_stride,
                              camera_blit_format_t format,
                              uint16_t source_width, uint16_t source_height,
                              void *destination, uint32_t destination_stride,
                              uint16_t destination_width,
                              uint16_t destination_height,
                              camera_blit_timing_t *timing);
rt_bool_t camera_blit_failed(void);

#endif
