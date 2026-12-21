/********************************************************************************
 * Copyright (C) 2026 SiFli, Inc.(Gmbh) or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file data_bus_adapter.c
 *
 * @par dependencies
 * - data_bus_adapter.h
 * - string.h
 *
 * @author SiFli 思澈科技
 *
 * @brief Data bus adapter registry and dispatch implementation.
 *
 * This module provides a lightweight static registry for `bus_adapter_t`
 * instances and implements thin wrapper APIs that validate pointers then
 * dispatch lifecycle/capture operations through `bus_adapter_ops_t`.
 *
 * Processing flow:
 * - Backend registers itself once via `bus_adapter_register()`.
 * - Upper layers locate backend by name with `bus_adapter_find()`.
 * - Wrapper APIs (`bus_adapter_*`) check `self` and op pointers.
 * - On valid dispatch, wrappers call into backend implementation directly.
 *
 * Notes:
 * - Registry is static and has a fixed capacity (`BUS_ADAPTER_MAX`).
 * - Duplicate registration by adapter name is treated as success.
 * - Wrappers return unified error codes for invalid/unsupported operations.
 *
 * @version V1.0 2026-5-11
 *
 * @note 1 tab == 4 spaces!
 *
 ******************************************************************************/
#include "data_bus_adapter.h"
#include <string.h>

#define BUS_ADAPTER_MAX 4
static bus_adapter_t *g_adapters[BUS_ADAPTER_MAX];
static int g_adapter_count = 0;

/** @brief Register adapter in static registry (idempotent by name). */
int bus_adapter_register(bus_adapter_t *adapter)
{
    if (!adapter || !adapter->name || !adapter->ops)
        return BUS_ERR_INVALID;

    if (g_adapter_count >= BUS_ADAPTER_MAX)
        return BUS_ERR_NO_SLOT;

    for (int i = 0; i < g_adapter_count; i++) {
        if (strcmp(g_adapters[i]->name, adapter->name) == 0)
            return BUS_OK;
    }

    g_adapters[g_adapter_count++] = adapter;
    return BUS_OK;
}

/** @brief Find adapter by name. */
bus_adapter_t *bus_adapter_find(const char *name)
{
    if (!name)
        return NULL;
    for (int i = 0; i < g_adapter_count; i++) {
        if (strcmp(g_adapters[i]->name, name) == 0)
            return g_adapters[i];
    }
    return NULL;
}

/** @brief Check adapter and ops table pointer. */
static int bus_adapter_check(bus_adapter_t *self)
{
    if (!self || !self->ops)
    {
        return BUS_ERR_INVALID;
    }

    return BUS_OK;
}

int bus_adapter_read_span(bus_adapter_t *self, const uint8_t **data, uint32_t *length)
{
    if (bus_adapter_check(self) != BUS_OK || !data || !length)
        return BUS_ERR_INVALID;
    *data = NULL;
    *length = 0;
    if (!self->ops->read_span)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->read_span(self, data, length);
}

/** @brief Wrapper for generic config op. */
int bus_adapter_config(bus_adapter_t *self, const bus_adapter_config_t *config)
{
    if (bus_adapter_check(self) != BUS_OK || config == NULL)
        return BUS_ERR_INVALID;
    if (!self->ops->config)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->config(self, config);
}

/** @brief Wrapper for init op. */
int bus_adapter_init(bus_adapter_t *self)
{
    if (bus_adapter_check(self) != BUS_OK)
        return BUS_ERR_INVALID;
    if (!self->ops->init)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->init(self);
}

/** @brief Wrapper for deinit op. */
int bus_adapter_deinit(bus_adapter_t *self)
{
    if (bus_adapter_check(self) != BUS_OK)
        return BUS_ERR_INVALID;
    if (!self->ops->deinit)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->deinit(self);
}

/** @brief Wrapper for start op. */
int bus_adapter_start(bus_adapter_t *self)
{
    if (bus_adapter_check(self) != BUS_OK)
        return BUS_ERR_INVALID;
    if (!self->ops->start)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->start(self);
}

/** @brief Wrapper for stop op. */
int bus_adapter_stop(bus_adapter_t *self)
{
    if (bus_adapter_check(self) != BUS_OK)
        return BUS_ERR_INVALID;
    if (!self->ops->stop)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->stop(self);
}

/** @brief Wrapper for frame callback registration op. */
int bus_adapter_set_frame_notify_callback(bus_adapter_t *self,
                                          bus_frame_notify_callback_t callback,
                                          void *user_data)
{
    if (bus_adapter_check(self) != BUS_OK)
        return BUS_ERR_INVALID;
    if (!self->ops->set_frame_notify_callback)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->set_frame_notify_callback(self, callback, user_data);
}

/** @brief Wrapper for start_capture op. */
int bus_adapter_start_capture(bus_adapter_t *self, void *buffer, uint32_t size)
{
    if (bus_adapter_check(self) != BUS_OK)
        return BUS_ERR_INVALID;
    if (!self->ops->start_capture)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->start_capture(self, buffer, size);
}

int bus_adapter_start_capture_frames(bus_adapter_t *self, void *buffer,
                                     uint32_t size, uint32_t frame_count)
{
    if (bus_adapter_check(self) != BUS_OK || buffer == NULL || size == 0U || frame_count == 0U)
        return BUS_ERR_INVALID;
    if (!self->ops->start_capture_frames)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->start_capture_frames(self, buffer, size, frame_count);
}

/** @brief Wrapper for rearm_capture op. */
int bus_adapter_rearm_capture(bus_adapter_t *self, void *buffer, uint32_t size)
{
    if (bus_adapter_check(self) != BUS_OK)
        return BUS_ERR_INVALID;
    if (!self->ops->rearm_capture)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->rearm_capture(self, buffer, size);
}

/** @brief Wrapper for abort_capture op. */
int bus_adapter_abort_capture(bus_adapter_t *self)
{
    if (bus_adapter_check(self) != BUS_OK)
        return BUS_ERR_INVALID;
    if (!self->ops->abort_capture)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->abort_capture(self);
}

/** @brief Wrapper for set_pingpong_size op. */
int bus_adapter_set_pingpong_size(bus_adapter_t *self, uint32_t size)
{
    if (bus_adapter_check(self) != BUS_OK)
        return BUS_ERR_INVALID;
    if (!self->ops->set_pingpong_size)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->set_pingpong_size(self, size);
}

/** @brief Wrapper for set_mode op. */
int bus_adapter_set_mode(bus_adapter_t *self, bus_capture_mode_t mode)
{
    if (bus_adapter_check(self) != BUS_OK)
        return BUS_ERR_INVALID;
    if (!self->ops->set_mode)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->set_mode(self, mode);
}

int bus_adapter_start_stream(bus_adapter_t *self, const bus_stream_config_t *config)
{
    if (bus_adapter_check(self) != BUS_OK || config == NULL ||
        (self->type != BUS_TYPE_BT656 && config->buffers[0] == NULL) ||
        config->buffer_size == 0 || config->frame_callback == NULL ||
        (config->mode != BUS_STREAM_MODE_FRAME &&
         config->mode != BUS_STREAM_MODE_HALF_FRAME) ||
        (config->mode == BUS_STREAM_MODE_FRAME && config->buffers[1] == NULL &&
         self->type != BUS_TYPE_BT656) ||
        (config->mode == BUS_STREAM_MODE_HALF_FRAME && config->buffers[1] != NULL))
        return BUS_ERR_INVALID;
    if (!self->ops->start_stream)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->start_stream(self, config);
}

int bus_adapter_stream_frame_valid(bus_adapter_t *self, const bus_stream_frame_t *frame)
{
    if (bus_adapter_check(self) != BUS_OK || frame == NULL ||
        frame->buffer == NULL || frame->size == 0 || frame->error != BUS_OK ||
        !self->ops->stream_frame_valid)
        return 0;
    return self->ops->stream_frame_valid(self, frame) > 0;
}

int bus_adapter_release_stream_frame(bus_adapter_t *self, const bus_stream_frame_t *frame)
{
    if (self == NULL || self->ops == NULL || self->ops->release_stream_frame == NULL)
        return BUS_ERR_NOT_SUPPORTED;
    return self->ops->release_stream_frame(self, frame);
}

/** @brief Call optional adapter dump_state hook. */
void bus_adapter_dump_state(bus_adapter_t *self)
{
    if (!self || !self->ops || !self->ops->dump_state)
        return;
    self->ops->dump_state(self);
}
