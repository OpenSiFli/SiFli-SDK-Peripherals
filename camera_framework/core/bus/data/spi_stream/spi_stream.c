/* SPDX-License-Identifier: Apache-2.0 */
/* SPI slave byte transport. Framing belongs to the sensor decoder. */
#include "data_bus_adapter.h"
#include <bf0_hal.h>
#include "spi_device.h"

#define RX_SIZE 8192U
#define RX_READY 1U

static struct
{
    struct rt_spi_device *spi;
    SPI_HandleTypeDef *handle;
    rt_event_t event;
    uint8_t *ring;
    uint32_t cursor;
    rt_bool_t active;
} rx;

static rt_err_t rx_indicate(rt_device_t device, rt_size_t offset)
{
    (void)offset;
    if (device == (rt_device_t)rx.spi && rx.event)
        rt_event_send(rx.event, RX_READY);
    return RT_EOK;
}

static int stream_stop(bus_adapter_t *self)
{
    (void)self;
    if (!rx.active)
        return BUS_OK;
    if (rt_device_control((rt_device_t)rx.spi, RT_SPI_CTRL_STOP_DMA_CIRCULAR,
                          RT_NULL) != RT_EOK)
        return BUS_ERR_HW;
    rx.active = RT_FALSE;
    return BUS_OK;
}

static int stream_deinit(bus_adapter_t *self)
{
    if (stream_stop(self) != BUS_OK)
        return BUS_ERR_HW;
    if (rx.spi)
    {
        rt_device_set_rx_indicate((rt_device_t)rx.spi, RT_NULL);
        rt_device_close((rt_device_t)rx.spi);
    }
    if (rx.event)
        rt_event_delete(rx.event);
    if (rx.ring)
        rt_free_align(rx.ring);
    rt_memset(&rx, 0, sizeof(rx));
    return BUS_OK;
}

static int stream_init(bus_adapter_t *self)
{
    struct rt_spi_configuration config;
    struct rt_spi_dma_circular_config circular;
    struct rt_spi_device *spi;
    rt_err_t ret;

    if (rx.spi)
        return BUS_OK;
    if (camera_spi_attach(&spi) != RT_EOK ||
        rt_device_open((rt_device_t)spi, RT_DEVICE_FLAG_RDONLY | RT_DEVICE_FLAG_DMA_RX) != RT_EOK)
        return BUS_ERR_HW;
    rx.spi = spi;
    rx.ring = rt_malloc_align(RX_SIZE, 32);
    rx.event = rt_event_create("cam_rx", RT_IPC_FLAG_FIFO);
    if (!rx.ring || !rx.event)
        goto fail;

    rt_memset(&config, 0, sizeof(config));
    config.data_width = 8;
    config.max_hz = 24000000;
    config.frameMode = RT_SPI_MOTO;
    config.mode = RT_SPI_MODE_0 | RT_SPI_MSB | RT_SPI_SLAVE | RT_SPI_3WIRE;
    ret = rt_spi_configure(rx.spi, &config);
    if (ret != RT_EOK)
    {
        goto fail;
    }

    if (rt_device_set_rx_indicate((rt_device_t)rx.spi, rx_indicate) != RT_EOK)
        goto fail;
    rt_memset(&circular, 0, sizeof(circular));
    circular.enable = 1U;
    circular.direction = RT_SPI_DMA_CIRCULAR_DIR_RX;
    ret = rt_device_control((rt_device_t)rx.spi,
                            RT_SPI_CTRL_CONFIG_DMA_CIRCULAR,
                            &circular);
    if (ret != RT_EOK)
    {
        goto fail;
    }

    rx.handle = &rt_container_of(spi->bus, struct sifli_spi, spi_bus)->handle;
    return BUS_OK;
fail:
    stream_deinit(self);
    return BUS_ERR_HW;
}

static int stream_start(bus_adapter_t *self)
{
    if (!rx.spi || rx.active)
        return BUS_ERR_INVALID;
    rx.cursor = 0;
    mpu_dcache_invalidate(rx.ring, RX_SIZE);
    rx.active = RT_TRUE;
    if (rt_spi_transfer(rx.spi, RT_NULL, rx.ring, RX_SIZE) != RX_SIZE)
    {
        stream_stop(self);
        return BUS_ERR_HW;
    }
    return BUS_OK;
}

static int read_span(bus_adapter_t *self, const uint8_t **data, uint32_t *length)
{
    rt_uint32_t event;
    uint32_t remaining, pos;
    (void)self;
    if (!rx.active || !rx.handle->hdmarx)
        return BUS_ERR_HW;
    for (int pass = 0; pass < 2; ++pass)
    {
        remaining = rx.handle->hdmarx->Instance->CNDTR;
        if (remaining > RX_SIZE)
            return BUS_ERR_HW;
        /* Both zero and a reloaded counter represent the ring boundary. */
        pos = (RX_SIZE - remaining) % RX_SIZE;
        if (pos != rx.cursor)
        {
            *data = rx.ring + rx.cursor;
            *length = (pos > rx.cursor ? pos : RX_SIZE) - rx.cursor;
            mpu_dcache_invalidate(rx.ring + rx.cursor, *length);
            rx.cursor = (rx.cursor + *length) % RX_SIZE;
            break;
        }
        if (!pass)
            rt_event_recv(rx.event, RX_READY, RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, 50, &event);
    }
    return BUS_OK;
}

static const bus_adapter_ops_t ops = {
    .init = stream_init,
    .deinit = stream_deinit,
    .start = stream_start,
    .stop = stream_stop,
    .read_span = read_span,
};

static bus_adapter_t adapter = {
    .name = "spi_stream",
    .type = BUS_TYPE_SPI_STREAM,
    .ops = &ops,
};

static int spi_stream_register(void)
{
    return bus_adapter_register(&adapter);
}
INIT_BOARD_EXPORT(spi_stream_register);
