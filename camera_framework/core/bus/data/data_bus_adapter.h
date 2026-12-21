/********************************************************************************
 * Copyright (C) 2026 SiFli, Inc.(Gmbh) or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file data_bus_adapter.h
 *
 * @par dependencies
 * - stdint.h
 * - stddef.h
 *
 * @author SiFli 思澈科技
 *
 * @brief Data bus adapter interface for camera drivers.
 *
 * This header defines a generic data-bus abstraction used by camera sensor
 * drivers (for example OV2640) to decouple upper-layer capture logic from
 * concrete transport backends such as DVP, CSI, or SPI.
 *
 * Main design points:
 * - A concrete backend registers the single configured `bus_adapter_t` instance.
 * - Backend private state is carried through `bus_adapter_t::priv`.
 * - All operations are grouped in `bus_adapter_ops_t` and uniformly receive
 *   `bus_adapter_t *self` as the first argument.
 * - Thin wrapper APIs validate pointers and dispatch calls to the backend ops.
 *
 * Notes:
 * - `bus_adapter_set_frame_notify_callback()` callback is typically invoked in bus ISR
 *   context; callback work should be short and non-blocking.
 * - Wrapper APIs return unified `bus_status_t` style error codes when dispatch
 *   is invalid or unsupported.
 *
 * @version V1.0 2026-5-11
 *
 * @note 1 tab == 4 spaces!
 *
 ******************************************************************************/
#ifndef __DATA_BUS_ADAPTER_H__
#define __DATA_BUS_ADAPTER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

typedef enum {
    BUS_TYPE_INVALID = 0,
    BUS_TYPE_DVP,
    BUS_TYPE_SERIAL_2BIT,
    BUS_TYPE_ARDUCAM_FIFO,
    BUS_TYPE_SPI_STREAM,
    BUS_TYPE_BT656,
    BUS_TYPE_GENERIC, /* New backends without a public type-specific contract. */
    BUS_TYPE_MAX,
} bus_type_t;

/*
 * Generic capture pixel/stream mode advertised to bus adapters.
 *
 * Concrete adapters (e.g. DVP) may translate this to their native enum.
 * Values are stable and shared between upper-layer drivers and bus adapters,
 * so any new format must be appended at the tail to preserve ABI.
 */
typedef enum {
    BUS_CAPTURE_MODE_JPEG   = 0,  /* JPEG stream (variable length, SOI/EOI framed) */
    BUS_CAPTURE_MODE_RAW    = 1,  /* RAW8 / fixed-size capture                      */
    BUS_CAPTURE_MODE_YUV422 = 2,  /* YUV422 fixed-size capture                      */
    BUS_CAPTURE_MODE_RGB565 = 3,  /* RGB565 fixed-size capture                      */
} bus_capture_mode_t;

/* Sensor-owned serial (2-bit) packet format.
 *
 * These values describe how the sensor frames its serial payload, so the
 * sensor driver supplies them; a backend must not invent defaults. They are
 * only meaningful for the DCMI SPI packet mode. */
typedef struct {
    uint16_t packet_size;   /* payload bytes of one line; 0 = not supplied */
    uint32_t packet_ids;    /* frame start/end, line start/end markers */
    uint32_t sync_word;     /* 24-bit pattern to hunt the first boundary */
    uint8_t sample_falling; /* sample the payload on the falling clock edge */
    uint8_t data_line_swap; /* DI1 is the first data line, DI0 the second */
} bus_serial_config_t;

typedef struct {
    bus_capture_mode_t mode;
    bus_serial_config_t serial; /* ignored unless the backend samples serial */
} bus_adapter_config_t;

/* Error codes returned by bus_adapter_* APIs.
 * Negative values represent errors; BUS_OK (0) means success. */
typedef enum {
    BUS_OK              =  0,
    BUS_ERR_INVALID     = -1,  /* invalid argument (NULL self / bad cfg) */
    BUS_ERR_NOT_SUPPORTED = -2,/* op not implemented by this adapter */
    BUS_ERR_NO_SLOT     = -3,  /* registry full */
    BUS_ERR_HW          = -4,  /* underlying hardware reported failure */
} bus_status_t;

struct bus_adapter;
typedef struct bus_adapter bus_adapter_t;

/* Frame ready callback. Called from bus IRQ context; keep work minimal. */
typedef void (*bus_frame_notify_callback_t)(void *buffer,
                                            uint32_t length,
                                            void *user_data);

typedef enum
{
    BUS_STREAM_MODE_FRAME = 0,
    BUS_STREAM_MODE_HALF_FRAME,
} bus_stream_mode_t;

typedef enum
{
    BUS_STREAM_EVENT_FRAME = 0,
    BUS_STREAM_EVENT_HALF_FIRST,
    BUS_STREAM_EVENT_HALF_SECOND,
} bus_stream_event_type_t;

/* Native stream events borrow caller-owned DMA memory. Half-frame events
 * retain the full image buffer address and size, with a paired sequence for
 * HT/TC. A nonzero error reports a capture failure and may carry no buffer.
 * Sequences distinguish reuse across restarts. */
typedef struct
{
    void *buffer;
    uint32_t size;
    uint32_t sequence;
    int error;
    uint32_t timestamp_ticks; /* capture event tick; zero if unavailable */
    bus_stream_event_type_t event_type;
} bus_stream_frame_t;

/* May run in IRQ context; publish metadata only and keep the callback short. */
typedef void (*bus_stream_frame_callback_t)(void *context,
                                            const bus_stream_frame_t *frame);

typedef struct
{
    void *buffers[2];
    uint32_t buffer_size; /* allocated capacity of each buffer */
    bus_stream_frame_callback_t frame_callback;
    void *callback_context;
    /* Expected complete-image bytes; zero uses buffer_size. FRAME requires
     * two contiguous image buffers on DCMI. HALF_FRAME uses only buffers[0]. */
    uint32_t expected_frame_size;
    bus_stream_mode_t mode;
} bus_stream_config_t;

/*
 * Bus adapter operations.
 *
 * - init / deinit / start / stop are lifecycle.
 * - set_frame_notify_callback registers a callback invoked when a complete frame is ready.
 * - start_capture / abort_capture / rearm_capture drive a single-frame capture
 *   sequence that the bus implementation uses to build its data path.
 * - start_capture / rearm_capture / abort_capture represent the minimal
 *   capture-control surface shared across bus backends.
 *
 * Every op takes the owning adapter as `self`; implementations cast `self->priv`
 * to access their private state.
 *
 * Any op may be NULL if the bus does not support that operation; callers must
 * handle NULL gracefully (see bus_adapter_* helper wrappers below).
 */
typedef struct bus_adapter_ops {
    int (*config)(bus_adapter_t *self, const bus_adapter_config_t *config);
    int (*init)(bus_adapter_t *self);
    int (*deinit)(bus_adapter_t *self);
    int (*start)(bus_adapter_t *self);
    int (*stop)(bus_adapter_t *self);
    int (*set_frame_notify_callback)(bus_adapter_t *self,
                                     bus_frame_notify_callback_t callback,
                                     void *user_data);

    int (*start_capture)(bus_adapter_t *self, void *buffer, uint32_t size);
    int (*rearm_capture)(bus_adapter_t *self, void *buffer, uint32_t size);
    int (*abort_capture)(bus_adapter_t *self);
    int (*set_pingpong_size)(bus_adapter_t *self, uint32_t size);
    /*
     * Change the capture mode at runtime.
     *
     * Implementations are expected to (1) abort any in-flight transfer and
     * stop the data path before mutating internal state, and (2) leave the
     * adapter in the same lifecycle state as on entry (i.e. caller is still
     * responsible for re-issuing bus_adapter_start when needed). Returns
     * BUS_OK or a negative bus_status_t value.
     */
    int (*set_mode)(bus_adapter_t *self, bus_capture_mode_t mode);
    /*
     * Optional diagnostics hook. Invoked when the upper layer needs to dump
     * bus-specific hardware state (DMA counters, timer registers, etc.).
     * NULL means this adapter provides no diagnostic output.
     */
    void (*dump_state)(bus_adapter_t *self);
    /* Optional native continuous capture without per-frame rearm calls.
     * FRAME rotates two image buffers; HALF_FRAME reports the two halves of
     * one image buffer. After a failed start, the caller must confirm a
     * successful stop before releasing the buffers.
     * Successful stop/abort/deinit must quiesce DMA and callbacks before return;
     * these lifecycle operations must support retries after a partial failure. */
    int (*start_stream)(bus_adapter_t *self, const bus_stream_config_t *config);
    /* Return 1 only while this generation remains readable and is not a DMA
     * destination. This short query may run with interrupts masked. It neither
     * pins the buffer nor performs cache maintenance. */
    int (*stream_frame_valid)(bus_adapter_t *self, const bus_stream_frame_t *frame);
    /* Return a borrowed native frame after the application has finished using it. */
    int (*release_stream_frame)(bus_adapter_t *self, const bus_stream_frame_t *frame);
    /* Optional bounded continuous JPEG capture. Receive frame_count frames in
     * one hardware run, discard earlier frames and notify once with the last
     * complete JPEG at buffer[0]. size is the total capture storage capacity;
     * exhausting it must fail without wrapping over received data. Stop/abort
     * ownership rules match start_capture and start_stream. */
    int (*start_capture_frames)(bus_adapter_t *self, void *buffer,
                                uint32_t size, uint32_t frame_count);
    /* Optional byte-stream transport; frame-oriented backends leave this NULL. */
    int (*read_span)(bus_adapter_t *self, const uint8_t **data, uint32_t *length);
} bus_adapter_ops_t;

/* Stream semantics are independent of the transport identifier. */
#define BUS_CAP_BORROWED_FRAMES (1U << 0) /* backend supplies and reclaims native buffers */
#define BUS_CAP_JPEG_CHUNKS     (1U << 1) /* each JPEG notification is a partial frame */

struct bus_adapter {
    const char *name;
    bus_type_t type;
    const bus_adapter_ops_t *ops;
    void *priv;
    uint32_t capabilities;
};

static inline int bus_adapter_has_capability(const bus_adapter_t *adapter, uint32_t capability)
{
    return adapter != NULL && (adapter->capabilities & capability) != 0U;
}

/** @brief Register adapter in global registry (idempotent for the same object). */
int bus_adapter_register(bus_adapter_t *adapter);

/** @brief Get the registered adapter for the configured logical interface. */
bus_adapter_t *bus_adapter_current(void);

/*
 * Thin wrappers that validate self/ops and dispatch to ops table.
 *
 * Return convention:
 * - BUS_OK on success
 * - BUS_ERR_INVALID when self/ops is invalid
 * - BUS_ERR_NOT_SUPPORTED when the specific op is not implemented
 * - or underlying adapter return code
 */

/** @brief Wrapper for init op. */
/* Single consumer. A timeout returns BUS_OK with length zero. Consume the
 * borrowed span before the DMA ring wraps; never retain it across stop. */
int bus_adapter_read_span(bus_adapter_t *self, const uint8_t **data, uint32_t *length);
int bus_adapter_init(bus_adapter_t *self);

/** @brief Apply generic adapter configuration before initialization. */
int bus_adapter_config(bus_adapter_t *self, const bus_adapter_config_t *config);

/** @brief Wrapper for deinit op. */
int bus_adapter_deinit(bus_adapter_t *self);

/** @brief Wrapper for start op. */
int bus_adapter_start(bus_adapter_t *self);

/** @brief Wrapper for stop op. */
int bus_adapter_stop(bus_adapter_t *self);

/** @brief Wrapper for frame callback registration op. */
int bus_adapter_set_frame_notify_callback(bus_adapter_t *self,
                                          bus_frame_notify_callback_t callback,
                                          void *user_data);

/** @brief Wrapper for start_capture op. */
int bus_adapter_start_capture(bus_adapter_t *self, void *buffer, uint32_t size);

/** @brief Receive frame_count >= 1 JPEG frames continuously; return only the last.
 * Unsupported backends return BUS_ERR_NOT_SUPPORTED without snapshot fallback. */
int bus_adapter_start_capture_frames(bus_adapter_t *self, void *buffer,
                                     uint32_t size, uint32_t frame_count);

/** @brief Wrapper for rearm_capture op. */
int bus_adapter_rearm_capture(bus_adapter_t *self, void *buffer, uint32_t size);

/** @brief Wrapper for abort_capture op. */
int bus_adapter_abort_capture(bus_adapter_t *self);

/** @brief Wrapper for set_pingpong_size op. */
int bus_adapter_set_pingpong_size(bus_adapter_t *self, uint32_t size);

/** @brief Wrapper for set_mode op. */
int bus_adapter_set_mode(bus_adapter_t *self, bus_capture_mode_t mode);

/** @brief Start optional native full-frame or half-frame continuous capture. */
int bus_adapter_start_stream(bus_adapter_t *self, const bus_stream_config_t *config);

/** @brief Return 1 for a currently readable generation; unsupported returns 0. */
int bus_adapter_stream_frame_valid(bus_adapter_t *self, const bus_stream_frame_t *frame);
int bus_adapter_release_stream_frame(bus_adapter_t *self, const bus_stream_frame_t *frame);

/** @brief Call optional adapter dump_state hook. */
void bus_adapter_dump_state(bus_adapter_t *self);

#ifdef __cplusplus
}
#endif

#endif /* __DATA_BUS_ADAPTER_H__ */
