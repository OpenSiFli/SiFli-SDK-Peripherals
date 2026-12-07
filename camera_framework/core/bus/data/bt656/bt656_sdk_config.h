/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CAMERA_BT656_SDK_CONFIG_H
#define CAMERA_BT656_SDK_CONFIG_H

#include <rtconfig.h>

#if defined(PKG_USING_CAMERA_FRAMEWORK) && defined(SENSOR_USING_ARK7128)
/* Included before every C/C++ translation unit, including the SDK decoder.
 * rtconfig.h is loaded first so its SDK choice cannot override this mapping. */
#if (defined(CAMERA_ARK7128_VIDEO_CVBS_NTSC) + \
     defined(CAMERA_ARK7128_VIDEO_CVBS_PAL) + \
     defined(CAMERA_ARK7128_VIDEO_AHD_720P_25) + \
     defined(CAMERA_ARK7128_VIDEO_AHD_720P_30)) != 1
#error "Select exactly one framework ARK7128 video input format"
#endif

#undef ARK7128_VIDEO_CVBS_NTSC
#undef ARK7128_VIDEO_CVBS_PAL
#undef ARK7128_VIDEO_AHD_720P_25
#undef ARK7128_VIDEO_AHD_720P_30

#if defined(CAMERA_ARK7128_VIDEO_CVBS_NTSC)
#define ARK7128_VIDEO_CVBS_NTSC 1
#elif defined(CAMERA_ARK7128_VIDEO_CVBS_PAL)
#define ARK7128_VIDEO_CVBS_PAL 1
#elif defined(CAMERA_ARK7128_VIDEO_AHD_720P_25)
#define ARK7128_VIDEO_AHD_720P_25 1
#elif defined(CAMERA_ARK7128_VIDEO_AHD_720P_30)
#define ARK7128_VIDEO_AHD_720P_30 1
#endif
#endif

#endif
