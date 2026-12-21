/* SPDX-License-Identifier: Apache-2.0
 * BT.656 bridge. The receiver lends an internal DMA block to this worker.
 * Streaming lends SDK-owned DMA frames directly to the framework consumer.
 */
#include <rtthread.h>
#include <rthw.h>
#include <stdint.h>
#include <string.h>
#include "data_bus_adapter.h"
#include "bt656.h"

typedef struct
{
    struct rt_mutex lock;
    struct rt_semaphore wake;
    rt_thread_t worker;
    rt_bool_t initialized;
    rt_bool_t active;
    rt_bool_t streaming;
    bus_capture_mode_t mode;
    bus_frame_notify_callback_t notify;
    void *notify_context;
    void *single_buffer;
    bus_stream_config_t stream;
    uint8_t next;
    uint32_t sequence;
    uint32_t short_frames;
    rt_tick_t copy_ticks;
    volatile uint32_t valid[2];
    struct bt656_frame held[2];
    uint8_t held_valid[2];
} bt656_adapter_state_t;

static bt656_adapter_state_t s_state;

typedef enum
{
    BT656_TIME_LOCK,
    BT656_TIME_GET,
    BT656_TIME_DELIVER,
    BT656_TIME_RELEASE,
    BT656_TIME_NOTIFY,
    BT656_TIME_YIELD,
    BT656_TIME_COUNT
} bt656_timing_stage_t;

typedef struct
{
    uint32_t samples;
    uint32_t ticks;
    rt_tick_t maximum;
} bt656_timing_t;

static bt656_timing_t s_timing[BT656_TIME_COUNT];
static rt_tick_t s_timing_started;

static void bt656_add_timing(bt656_timing_stage_t stage, rt_tick_t elapsed)
{
    rt_base_t level = rt_hw_interrupt_disable();
    s_timing[stage].samples++;
    s_timing[stage].ticks += elapsed;
    if (elapsed > s_timing[stage].maximum)
        s_timing[stage].maximum = elapsed;
    rt_hw_interrupt_enable(level);
}

static void bt656_record_timing(bt656_timing_stage_t stage, rt_tick_t started)
{
    bt656_add_timing(stage, rt_tick_get() - started);
}

static int bt656_deliver(bus_capture_mode_t mode, const struct bt656_frame *frame,
                         void *destination)
{
    if (mode != BUS_CAPTURE_MODE_YUV422)
        return BUS_ERR_NOT_SUPPORTED;
    memcpy(destination, frame->data, frame->bytes);
    return BUS_OK;
}

static void bt656_adapter_worker(void *parameter)
{
    bt656_adapter_state_t *state = parameter;
    for (;;)
    {
        rt_sem_take(&state->wake, RT_WAITING_FOREVER);
        for (;;)
        {
            struct bt656_frame received;
            rt_tick_t stage_started = rt_tick_get();
            rt_mutex_take(&state->lock, RT_WAITING_FOREVER);
            bt656_record_timing(BT656_TIME_LOCK, stage_started);
            if (!state->active)
            {
                rt_mutex_release(&state->lock);
                break;
            }
            /* Bound the wait so stop can acquire the mutex, while retaining
             * the receiver's timeout recovery for a stalled signal. */
            stage_started = rt_tick_get();
            int get_result = bt656_get(&received, 100);
            bt656_record_timing(BT656_TIME_GET, stage_started);
            if (get_result == RT_EOK)
            {
                const struct bt656_format *format = bt656_get_format();
                if (received.bytes == format->frame_bytes)
                {
                    uint8_t index = state->next;
                    void *destination = state->streaming ? received.data : state->single_buffer;
                    rt_base_t level = rt_hw_interrupt_disable();
                    state->valid[index] = 0U;
                    rt_hw_interrupt_enable(level);
                    rt_tick_t copy_start = rt_tick_get();
                    int delivery = state->streaming ?
                        (state->mode == BUS_CAPTURE_MODE_YUV422 ? BUS_OK : BUS_ERR_NOT_SUPPORTED) :
                        bt656_deliver(state->mode, &received, destination);
                    state->copy_ticks += rt_tick_get() - copy_start;
                    bt656_record_timing(BT656_TIME_DELIVER, copy_start);
                    uint32_t bytes = delivery == BUS_OK ? received.bytes : 0U;
                    stage_started = rt_tick_get();
                    if (state->streaming)
                    {
                        if (delivery != BUS_OK)
                            state->active = RT_FALSE;
                        bus_stream_frame_t event = {0};
                        event.buffer = destination;
                        event.size = bytes;
                        event.error = delivery;
                        event.sequence = ++state->sequence;
                        if (event.sequence == 0U)
                            event.sequence = ++state->sequence;
                        event.timestamp_ticks = rt_tick_get();
                        event.event_type = BUS_STREAM_EVENT_FRAME;
                        level = rt_hw_interrupt_disable();
                        state->held[index] = received;
                        state->held_valid[index] = delivery == BUS_OK;
                        state->valid[index] = delivery == BUS_OK ? event.sequence : 0U;
                        state->next ^= 1U;
                        rt_hw_interrupt_enable(level);
                        state->stream.frame_callback(state->stream.callback_context, &event);
                        /* A callback may synchronously stop and clear state. The SDK token
                         * remains owned by the published descriptor until explicit release. */
                    }
                    else
                    {
                        stage_started = rt_tick_get();
                        bt656_release(&received);
                        bt656_record_timing(BT656_TIME_RELEASE, stage_started);
                        state->active = RT_FALSE;
                        state->single_buffer = RT_NULL;
                        if (state->notify != RT_NULL)
                            state->notify(destination, bytes, state->notify_context);
                    }
                    bt656_record_timing(BT656_TIME_NOTIFY, stage_started);
                }
                else
                {
                    /* A shortened field cannot represent fixed geometry. */
                    state->short_frames++;
                    bt656_release(&received);
                }
            }
            rt_bool_t active = state->active;
            rt_mutex_release(&state->lock);
            if (!active)
                break;
            /* A ready field can make get return immediately. Block outside
             * the mutex so the preview and control threads can run. */
            stage_started = rt_tick_get();
            rt_thread_mdelay(1);
            bt656_record_timing(BT656_TIME_YIELD, stage_started);
        }
    }
}

static int bt656_adapter_config(bus_adapter_t *self, const bus_adapter_config_t *config)
{
    bt656_adapter_state_t *state = self->priv;
    if (config == RT_NULL || config->mode != BUS_CAPTURE_MODE_YUV422)
        return BUS_ERR_NOT_SUPPORTED;
    rt_mutex_take(&state->lock, RT_WAITING_FOREVER);
    int result = state->active ? -RT_EBUSY : BUS_OK;
    if (result == BUS_OK)
        state->mode = config->mode;
    rt_mutex_release(&state->lock);
    return result;
}

static int bt656_adapter_init(bus_adapter_t *self)
{
    bt656_adapter_state_t *state = self->priv;
    rt_mutex_take(&state->lock, RT_WAITING_FOREVER);
    int result = bt656_init();
    if (result == RT_EOK && state->worker == RT_NULL)
    {
        state->worker = rt_thread_create("cam_bt656", bt656_adapter_worker,
                                         state, 2048, 16, 10);
        if (state->worker == RT_NULL)
        {
            bt656_deinit();
            result = -RT_ENOMEM;
        }
        else
        {
            result = rt_thread_startup(state->worker);
            if (result != RT_EOK)
            {
                rt_thread_delete(state->worker);
                state->worker = RT_NULL;
                bt656_deinit();
            }
        }
    }
    state->initialized = result == RT_EOK;
    rt_mutex_release(&state->lock);
    return result;
}

static int bt656_adapter_stop(bus_adapter_t *self)
{
    bt656_adapter_state_t *state = self->priv;
    /* Recursive for the runtime single-shot callback, which stops capture. */
    rt_mutex_take(&state->lock, RT_WAITING_FOREVER);
    state->active = RT_FALSE;
    rt_base_t level = rt_hw_interrupt_disable();
    state->valid[0] = state->valid[1] = 0U;
    rt_hw_interrupt_enable(level);
    int result = bt656_stop();
    if (result == RT_EOK)
    {
        state->streaming = RT_FALSE;
        state->single_buffer = RT_NULL;
        state->held_valid[0] = state->held_valid[1] = 0U;
        state->valid[0] = state->valid[1] = 0U;
        rt_memset(&state->stream, 0, sizeof(state->stream));
    }
    rt_mutex_release(&state->lock);
    return result;
}

static int bt656_adapter_deinit(bus_adapter_t *self)
{
    bt656_adapter_state_t *state = self->priv;
    /* stop() takes the same mutex, so stop before entering the deinit lock. */
    int result = bt656_adapter_stop(self);
    rt_mutex_take(&state->lock, RT_WAITING_FOREVER);
    if (result == RT_EOK)
        result = bt656_deinit();
    if (result == RT_EOK)
        state->initialized = RT_FALSE;
    rt_mutex_release(&state->lock);
    return result;
}

static int bt656_adapter_start(bus_adapter_t *self)
{
    bt656_adapter_state_t *state = self->priv;
    return state->initialized ? BUS_OK : BUS_ERR_HW;
}

static int bt656_adapter_notify(bus_adapter_t *self,
                                bus_frame_notify_callback_t callback, void *context)
{
    bt656_adapter_state_t *state = self->priv;
    rt_mutex_take(&state->lock, RT_WAITING_FOREVER);
    state->notify = callback;
    state->notify_context = context;
    rt_mutex_release(&state->lock);
    return BUS_OK;
}

/* RGB output is written by DMA. Keep cache maintenance inside the
 * caller's buffer. All supported field sizes are whole cache lines. */
static int bt656_buffer_valid(bus_capture_mode_t mode, const void *buffer)
{
    return buffer != RT_NULL && (mode == BUS_CAPTURE_MODE_YUV422 ||
                                 ((uintptr_t)buffer & 31U) == 0U);
}

static int bt656_adapter_capture(bus_adapter_t *self, void *buffer, uint32_t size)
{
    bt656_adapter_state_t *state = self->priv;
    rt_mutex_take(&state->lock, RT_WAITING_FOREVER);
    const struct bt656_format *format = bt656_get_format();
    int result;
    if (!state->initialized || !bt656_buffer_valid(state->mode, buffer) || format == RT_NULL ||
        size < format->frame_bytes)
        result = BUS_ERR_INVALID;
    else if (state->active)
        result = -RT_EBUSY;
    else
    {
        result = bt656_start();
        if (result == RT_EOK)
        {
            state->single_buffer = buffer;
            state->streaming = RT_FALSE;
            state->active = RT_TRUE;
            rt_sem_release(&state->wake);
        }
    }
    rt_mutex_release(&state->lock);
    return result;
}

static int bt656_adapter_stream(bus_adapter_t *self, const bus_stream_config_t *config)
{
    bt656_adapter_state_t *state = self->priv;
    rt_mutex_take(&state->lock, RT_WAITING_FOREVER);
    const struct bt656_format *format = bt656_get_format();
    int result;
    if (!state->initialized || config == RT_NULL || format == RT_NULL ||
        config->mode != BUS_STREAM_MODE_FRAME ||
        (config->buffers[0] != RT_NULL || config->buffers[1] != RT_NULL) ||
        config->frame_callback == RT_NULL || config->buffer_size < format->frame_bytes ||
        (config->expected_frame_size != 0U && config->expected_frame_size != format->frame_bytes))
        result = BUS_ERR_INVALID;
    else if (state->active)
        result = -RT_EBUSY;
    else
    {
        result = bt656_start();
        if (result == RT_EOK)
        {
            state->stream = *config;
            state->next = 0U;
            state->held_valid[0] = state->held_valid[1] = 0U;
            state->streaming = RT_TRUE;
            state->active = RT_TRUE;
            rt_sem_release(&state->wake);
        }
    }
    rt_mutex_release(&state->lock);
    return result;
}

static int bt656_adapter_valid(bus_adapter_t *self, const bus_stream_frame_t *frame)
{
    bt656_adapter_state_t *state = self->priv;
    const struct bt656_format *format = bt656_get_format();
    if (!state->active || !state->streaming || frame == RT_NULL || format == RT_NULL ||
        frame->error != BUS_OK || frame->event_type != BUS_STREAM_EVENT_FRAME ||
        frame->sequence == 0U || frame->size != format->frame_bytes)
        return 0;
    for (unsigned int index = 0; index < 2U; index++)
    {
        if (state->held_valid[index] && frame->buffer == state->held[index].data &&
            frame->sequence == state->valid[index])
            return 1;
    }
    return 0;
}

static int bt656_adapter_release(bus_adapter_t *self, const bus_stream_frame_t *frame)
{
    bt656_adapter_state_t *state = self->priv;
    struct bt656_frame released = {0};
    rt_base_t level;
    if (frame == RT_NULL)
        return BUS_ERR_INVALID;
    level = rt_hw_interrupt_disable();
    for (unsigned int index = 0U; index < 2U; index++)
    {
        if (state->held_valid[index] && frame->buffer == state->held[index].data &&
            frame->sequence == state->valid[index])
        {
            released = state->held[index];
            state->held_valid[index] = 0U;
            state->valid[index] = 0U;
            rt_hw_interrupt_enable(level);
            bt656_release(&released);
            return BUS_OK;
        }
    }
    rt_hw_interrupt_enable(level);
    return BUS_ERR_INVALID;
}

static int bt656_adapter_size(bus_adapter_t *self, uint32_t size)
{
    (void)self;
    const struct bt656_format *format = bt656_get_format();
    return format != RT_NULL && size / 2U == format->stride && (size & 1U) == 0U ?
           BUS_OK : BUS_ERR_INVALID;
}

static int bt656_adapter_mode(bus_adapter_t *self, bus_capture_mode_t mode)
{
    bus_adapter_config_t config = {.mode = mode};
    return bt656_adapter_config(self, &config);
}

static void bt656_adapter_dump_state(bus_adapter_t *self)
{
    bt656_adapter_state_t *state = self->priv;
    rt_uint32_t captured, dropped, errors;
    bt656_timing_t timing[BT656_TIME_COUNT];
    static const char *const names[BT656_TIME_COUNT] =
    {
        "lock", "get", "deliver", "release", "notify", "yield"
    };
    rt_base_t level = rt_hw_interrupt_disable();
    bt656_stats(&captured, &dropped, &errors);
    uint32_t published = state->sequence;
    uint32_t short_frames = state->short_frames;
    rt_tick_t copy_ticks = state->copy_ticks;
    rt_tick_t tick = rt_tick_get();
    rt_tick_t elapsed = tick - s_timing_started;
    memcpy(timing, s_timing, sizeof(timing));
    memset(s_timing, 0, sizeof(s_timing));
    s_timing_started = tick;
    rt_hw_interrupt_enable(level);
    rt_kprintf("bt656: tick=%u sdk_frames=%u sdk_drop=%u sdk_err=%u "
               "published=%u short=%u copy_ticks=%u\n",
               (unsigned)tick, (unsigned)captured, (unsigned)dropped, (unsigned)errors,
               (unsigned)published, (unsigned)short_frames, (unsigned)copy_ticks);
    rt_kprintf("bt656 timing: window=%u ms, wall time since previous dump\n",
               (unsigned)((uint64_t)elapsed * 1000U / RT_TICK_PER_SECOND));
    for (unsigned int index = 0; index < BT656_TIME_COUNT; index++)
    {
        const bt656_timing_t *sample = &timing[index];
        uint32_t average_x10 = sample->samples == 0U ? 0U :
            (uint32_t)((uint64_t)sample->ticks * 10000U /
                       ((uint64_t)sample->samples * RT_TICK_PER_SECOND));
        uint32_t maximum_x10 = (uint32_t)((uint64_t)sample->maximum *
                                         10000U / RT_TICK_PER_SECOND);
        rt_kprintf("bt656 timing: %s n=%u avg=%u.%u max=%u.%u ms\n",
                   names[index], (unsigned)sample->samples,
                   (unsigned)(average_x10 / 10U), (unsigned)(average_x10 % 10U),
                   (unsigned)(maximum_x10 / 10U), (unsigned)(maximum_x10 % 10U));
    }
}

static const bus_adapter_ops_t s_ops =
{
    .config = bt656_adapter_config,
    .init = bt656_adapter_init,
    .deinit = bt656_adapter_deinit,
    .start = bt656_adapter_start,
    .stop = bt656_adapter_stop,
    .set_frame_notify_callback = bt656_adapter_notify,
    .start_capture = bt656_adapter_capture,
    .rearm_capture = bt656_adapter_capture,
    .abort_capture = bt656_adapter_stop,
    .set_pingpong_size = bt656_adapter_size,
    .set_mode = bt656_adapter_mode,
    .start_stream = bt656_adapter_stream,
    .stream_frame_valid = bt656_adapter_valid,
    .release_stream_frame = bt656_adapter_release,
    .dump_state = bt656_adapter_dump_state,
};

static bus_adapter_t s_adapter =
{
    .name = "bt656",
    .type = BUS_TYPE_BT656,
    .capabilities = BUS_CAP_BORROWED_FRAMES,
    .ops = &s_ops,
    .priv = &s_state,
};

static int bt656_adapter_register(void)
{
    int result = rt_mutex_init(&s_state.lock, "cam_bt", RT_IPC_FLAG_PRIO);
    if (result != RT_EOK)
        return result;
    result = rt_sem_init(&s_state.wake, "cam_btw", 0, RT_IPC_FLAG_FIFO);
    if (result != RT_EOK)
    {
        rt_mutex_detach(&s_state.lock);
        return result;
    }
    s_timing_started = rt_tick_get();
    return bus_adapter_register(&s_adapter);
}
INIT_BOARD_EXPORT(bt656_adapter_register);
