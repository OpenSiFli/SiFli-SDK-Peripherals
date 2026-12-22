/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CAMERA_DATA_SPI_DEVICE_H
#define CAMERA_DATA_SPI_DEVICE_H

#include <rtdevice.h>
#include <drv_spi.h>

/* Single camera slot. Pin muxing belongs to the board. */
#define CAMERA_SPI_DEVICE_NAME "camspi"

static inline rt_err_t camera_spi_attach(struct rt_spi_device **device)
{
    rt_err_t ret;
    rt_device_t bus, dev;

    *device = RT_NULL;
    if (!CAMERA_SPI_BUS_NAME[0])
    {
        rt_kprintf("camera: CAMERA_SPI_BUS_NAME is empty\n");
        return -RT_EINVAL;
    }
    bus = rt_device_find(CAMERA_SPI_BUS_NAME);
    dev = rt_device_find(CAMERA_SPI_DEVICE_NAME);
    if (!bus || bus->type != RT_Device_Class_SPIBUS)
        return -RT_ERROR;
    if (!dev)
    {
        ret = rt_hw_spi_device_attach(CAMERA_SPI_BUS_NAME, CAMERA_SPI_DEVICE_NAME);
        if (ret != RT_EOK)
            return ret;
        dev = rt_device_find(CAMERA_SPI_DEVICE_NAME);
    }
    if (!dev || dev->type != RT_Device_Class_SPIDevice ||
        (rt_device_t)((struct rt_spi_device *)dev)->bus != bus)
        return -RT_ERROR;
    *device = (struct rt_spi_device *)dev;
    return RT_EOK;
}

#endif
