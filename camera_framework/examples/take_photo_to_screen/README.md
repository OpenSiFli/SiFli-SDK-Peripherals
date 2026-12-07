# take_photo_to_screen

SF32LB57x 上的摄像头示例：连续预览刷到 LCD，按 KEY1 或控制台 `camera_photo` 把一张
照片写到 SD 卡根目录。

本示例是 `camera_framework` **组件内部**的例程，直接复用本仓库的框架源码：

- 传感器驱动、数据总线、`camera_handle`：`camera_framework/core/`
- 软件 ISP 与 JPEG 编解码：`camera_framework/software/{isp,jpeg}`
- 本工程只保留应用层（`src/app`、`src/display`、`src/storage` 等）和
  HCPU/ACPU 胶水（`components/camera_software/example/acpu/`）

因此构建时**不需要** sf-pkg 拉取 `camera_framework`，`project/SConscript` 直接
`SConscript` 本仓库的 `camera_framework/SConscript`；接线方式与外部 `camera_57x`
工程一致，但省掉了组件拉取步骤。

## 显示

预览分辨率由所选图像源决定，常规摄像头使用 640×480，AHD 使用 1280×720。屏幕上怎么显示由面板尺寸决定：

- **所有面板**：帧宽和帧高都不超过面板时按 1:1 居中贴到整屏黑底上（640×480 在
  1024×600 时位置为 (192,60)）。任一边超过面板时，EPIC 将完整源帧横纵独立缩放到
  整屏，例如 AHD 1280×720 → 1024×600。横纵比不同时画面会拉伸。
- **双整屏缓冲**：两块面板大小的 RGB565 画布放在 PSRAM2 的 `frambuf` 段，CPU 写一块、
  LCDC 扫另一块，和 `ai_camera` 的 LVGL 双画布结构一致。
- RAMLESS 屏（DPI）必须整帧提交；有 GRAM 的屏也走同一套整屏提交，逻辑只有一条。
- 面板尺寸由 LCD 驱动在 `camera_display_open()` 里读取；EPIC 仅在源帧超出面板时缩放，
  `camera_preview` 保留字节序开关。

摄像头只通过 `camera_framework` 的 handle 层使用：传感器、通信形式、采集方式和
图像后处理全部在 menuconfig 里选择，工程本身不带传感器驱动。可选组合：

- `GC032A`：`8-bit DVP（并行）` 或 `2-bit SPI（串行）`
- `OV2640`：`8-bit DVP（并行）` 或 `SPI（ArduCam FIFO 模组）`；选后者还要挑 `SPI1`/`SPI2`
- `BF30A2`：固定 RGB565 / 240×320（SPI），菜单里挑 `SPI1`/`SPI2`

软件 ISP 与 JPEG 编解码由框架持有，可分别配置运行在 HCPU 或 ACPU 上。

```sh
source /path/to/SiFli-SDK/export.sh
scons -C camera_framework/examples/take_photo_to_screen/project \
      --board=dpi-hdk_lb57eybbn6_n16_qspi -j8
```

构建成功只说明固件能生成，采集、显示和写卡闭环仍需实板验收。

> 型号和通信形式菜单由本组件的 `Kconfig` 提供，位置是
> `Camera drivers -> Camera selection`。`BSP_USING_CAMERA1` 声明在 57x 板级
> `Kconfig.board`，用来让 `customer/peripherals/camera/sf-pkg.yaml` 决定是否拉取本组件；
> 组件没被拉取时，板级的 `choice SENSOR_MODEL default ... endchoice` stub 和
> `configdefault CAMERA_XCLK_*` 都不会生效，也不会因为符号未定义而报错（它们被
> `PKG_USING_CAMERA_FRAMEWORK` 条件包住）。
>
> 如果 menuconfig 里只有旧的 `Camera -> OV2640 / GC032A / SPI Camera` 勾选项，说明
> 当前 SDK 分支还是旧相机菜单；需要切到带 external `camera_framework` 适配的 SDK
> 分支（如 `004b1dab3` 之后）。

## 配置

`project/proj.conf` 只固定开发板相关的项；相机型号/接口由板级 `configdefault` 给默认值。

在工程目录执行 menuconfig：

```sh
scons --board=dpi-hdk_lb57eybbn6_n16_qspi --menuconfig
```

菜单路径是顶层 `Camera drivers -> Camera selection / Camera hardware / Camera software
ISP / Camera software JPEG`；型号和接口都是单选 choice。

- `Camera model` / `Camera interface` 对应 menuconfig 的
  `Camera drivers -> Camera selection`：型号是 choice，只能选一个；接口也是 choice，
  并且**按型号各有一个**，选中型号后只出现该型号支持的驱动方式：
  - OV2640：`CAMERA_OV2640_INTERFACE_DVP` / `_SPI1` / `_SPI2`（ArduCam）
  - GC032A：`CAMERA_GC032A_INTERFACE_DVP` / `_SERIAL2BIT`
  - BF30A2：`CAMERA_BF30A2_INTERFACE_SPI1` / `_SPI2`

  板级用 default-only 的 `choice SENSOR_MODEL default SENSOR_USING_OV2640 endchoice`
  指定型号默认值，用 `choice CAMERA_<MODEL>_INTERFACE default ... endchoice` 指定接口
  默认值；本板默认 OV2640 + 8-bit DVP。板级给的接口若该型号不支持，会自动退回该型号
  的默认接口。
- `Camera software ISP` / `Camera software JPEG`：是否使用软件 ISP / 编解码，以及
  各自运行在 HCPU 还是 ACPU（本机默认 JPEG 跑 ACPU）。
- `BSP_USING_CAMERA1` 只表示 Camera 1 座子有相机（57x 板级开关），它决定是否拉取
  `camera_framework` 组件；具体的驱动和 backend 由组件按型号/接口映射。
- DVP pinmap 和 MCLK 是**板级硬件**：新版 SDK 的 `BOARD_DVP_PINMAP_*` 没有
  prompt，不能在 `proj.conf` 里覆盖；当前 `dpi-hdk` 板默认 `BOARD_DVP_PINMAP_0`。
  如果载板把 DVP_VSYNC 接到 PA26，需要在板级 `Kconfig.board` 改默认值。引脚复用
  本身仍由开发板 `bsp_pinmux.c` 的 `BSP_USING_DCMI` 块完成。

### 回显开关与拍照存储

`project/proj.conf` 默认打开回显：

```conf
CONFIG_CAMERA_APP_PREVIEW=y
CONFIG_CAMERA_KEYS_USE_ADC_KEYS=y
```

- `CAMERA_APP_PREVIEW=n`：不打开 LCD，`src/display/*.c` 不参与编译，
  `camera_app_start()` 不会调用 `camera_display_open()`，因此不会重新 mux LCD 的
  DPI 引脚。拍照走 `camera_app_save_still_photo()`（OV2640 传感器 JPEG，UXGA
  1600×1200），或 `camera_app_save_photo()`（无传感器 JPEG 的型号，编码当前帧）。
  适合 LCD 与 DCMI 引脚冲突的载板。
- `CAMERA_APP_PREVIEW=y`：本示例的默认模式，`src/SConscript` 会把 `display/*.c`
  加入构建并打开 LCD。
- 面板在 `project/proj.conf` 里选择：当前是
  `CONFIG_LCD_USING_HTM_H070A20_RGB_A01=y`（1024×600 RGB DPI，与 `ai_camera` 相同），
  同时关闭 `CONFIG_LCD_USING_TFT_CO5300`。换回 390×450 的 CO5300 只需改这两行，
  显示代码不需要改；面板尺寸由 `camera_display_open()` 从 LCD 驱动读回。
- `CAMERA_KEYS_USE_ADC_KEYS=y`：KEY1..KEY3 走板级 ADC 电阻分压按键；设成 0 时使用
  普通 GPIO 按键（只适合按键直接接 GPIO 的载板）。
- TF 卡走 SDMMC2（`sd1`），所以打开 `CONFIG_BSP_USING_SDMMC2=y`；如果载板没有 TF 卡，
  `camera_app_start()` 会打印 `no sd card`，拍照请求会被拒绝。

## 接线

GC032A 2-bit SPI（DCMI SPI 包模式；引脚由开发板 `bsp_pinmux.c` 的 `BSP_USING_DCMI` 块复用）：

| GC032A 模块引脚 | 开发板 | 说明 |
| --- | --- | --- |
| IIC_SDA | PA20 | SCCB / I2C1 SDA |
| IIC_SCL | PA27 | SCCB / I2C1 SCL |
| MCLK | PA39 | 24 MHz XCLK（GPTIM2_CH1） |
| SPI_CLK | PA40 | DCMI_CLK，串行时钟 |
| SPI_D0 | PA41 | DCMI_DI0 |
| SPI_D1 | PA43 | DCMI_DI1 |

2-bit 串行的包格式（每行字节数、包标识、同步字、采样沿、数据线顺序）是传感器协议，
现在写在 `core/driver/gc032a/gc032a.c` 的 `s_serial_2bit` 常量里，运行时下发给 DCMI
后端；接线顺序不一致时改那个常量，不再有菜单项。

OV2640（DVP，硬件 DCMI）默认引脚：VSYNC=PA37、HSYNC=PA38、PCLK=PA40、
D0..D7=PA41/43/44/42/48/47/46/45、XCLK=PA39，SCCB 同上。OV2640 的 ArduCam FIFO 与
BF30A2 走 SPI，SPI 实例在 `Data bus settings` 里选，引脚由板级复用。

## 统计日志

```text
camera: captured=.. displayed=.. dropped=.. failed=.. fps=.. period=.. copy=.. display=.. ms
camera: isp n=.. acpu=.. hcpu=.. ipc=.. ms
camera: stage n=.. dclean=.. blend=.. wait=.. push=.. ms
```

`captured/displayed/dropped/failed` 每 5 秒统计一次；`period` 是采集周期上限，`copy`
是每帧复制耗时，`display` 是刷屏耗时（软件 ISP 下 `display == isp + write`，`write`
为画布拷贝加面板提交）。`stage` 行把刷屏拆成 dclean / blend / wait / push：
`blend` 是画布拷贝耗时，ARK7128 原生小端预览使用 EPIC，其余路径使用 CPU，`wait` 是等空闲画布的时间，`dclean` 是整屏缓存写回，
`push` 是异步提交本身；整屏交换在另一块画布上进行，不阻塞下一帧。`camera: isp n=..`
把一次 ISP 的 HCPU 墙钟、ACPU 侧耗时和 IPC 差值分开给出。

## 按键与命令

- KEY1（PA34）：拍照
- `camera_photo`：排队拍一张；相机未运行时打印 `camera: camera is not running`
- `camera_stats [window_ms]`：按窗口统计帧数、ISP/拍照耗时与双核占用
- `camera_preview [rotate 0|1] [background 0|1] [swap 0|1]`：仅在
  `CONFIG_CAMERA_APP_PREVIEW=y` 时可用；CPU 拷贝路径只保留第 4 个参数 `swap`，
  `rotate`/`background` 不再参与预览

### 关于 ADC 按键

`button_bind_adc_button()` 会把绑定按钮自己的 GPIO 回调替换成 ADC 组的回调，所以
一条按键不能同时走 GPIO 和 ADC 两条路。本示例默认 `CONFIG_CAMERA_KEYS_USE_ADC_KEYS=y`，
对应按键载板的 KEY1..KEY3 电阻分压。如果载板的 KEY1 是直接接 GPIO 的普通按键，把这个
选项关掉（或设成 n），`camera_keys.c` 就会走 GPIO 路径。不要把电池检测通道当成按键
分压的载板设成 y，否则会读到电池电压而不是按键。

## 拍照与文件

- 传感器自带 JPEG 编码器（OV2640）：拍照时把传感器切到它支持的最大 JPEG 分辨率
  （**UXGA 1600×1200**，全 2 MP），存的就是传感器自己压出来的那张 JPEG。
- 保留的那一帧来自**一次连续接收**：先收 9 帧预热丢掉，第 10 帧留下写卡，所以拍照缓冲
  要能放下 10 帧。DCMI 一置位就开始搬数据，缓冲区开头可能是置位前就在传的那一帧的尾巴，
  因此后端不是从 offset 0 数帧，而是在整段接收数据里找**最后一个完整的 JPEG**（SOI…EOI
  能完整解析的那一张），把它搬到缓冲区开头再返回。
- 因为拍照缓冲借用了预览的双 DMA 缓冲，**拍照前必须把 stream 和 capture 两条通道都停掉**
  （`camera_stop_stream()` + `camera_stop_capture()` 都返回成功），否则 DCMI 可能仍按上次
  预览的 DMA 目标写入：看起来收满了、字节数也正常，但缓冲里其实还是预览像素。
- 只有 RGB565 的传感器（GC032A、BF30A2）：编码当前预览帧，分辨率与预览相同。

照片写到 SD 卡根目录：`/IMG_0001.JPG`、`/IMG_0002.JPG`……（SDMMC2 枚举为 `sd1`，
挂载在 `/`），写卡前后校验 JPEG 的 SOI/EOI 标记。每张照片打印两行，软件编码路径的
格式为：

```text
camera: photo /IMG_0001.JPG <bytes> B <w>x<h> encode=<ms> write=<ms> ms
camera: photo cpu hcpu=<%> acpu=<%> codec=<hcpu|acpu|sensor>
```

传感器 JPEG 路径把中间的耗时项换成 `setup=` / `capture=` / `frames=` / `write=`，
`frames=` 是这次连续接收的帧数（预热 + 保留），`capture=` 是整段接收的时长。整条路径
失败时打印 `camera: still capture failed status=… bytes=…`。

框架自带的其它例程可从本仓库直接构建：

```sh
scons -C camera_framework/examples/isp/project \
      --board=spi-hdk_lb573ub7n6_hcpu
scons -C camera_framework/examples/jpeg/project \
      --board=spi-hdk_lb573ub7n6_hcpu
scons -C camera_framework/examples/acpu/project/hcpu \
      --board=spi-hdk_lb573ub7n6_hcpu
```

ISP 和 JPEG 例程烧录后分别输出 `status=PASS`；ACPU 例程需要双核板，并同时生成 HCPU
与 ACPU 镜像。详细 API、Kconfig 选项和内存约束见
`camera_framework/software/isp/README.md` 与
`camera_framework/software/jpeg/README.md`。

## 颜色与方向

`RGB565_BE` 和 `RGB565_LE` 分别标识大端与小端 16-bit 像素。ARK7128 硬件 ISP 预览使用 LE，软件 ISP 和 JPEG 编码使用 BE。每个摄像头的字节序与显示交换集中在
`src/camera/camera_profile.h`：OV2640 低字节在前（面板原生），GC032A 与 2-bit SPI
高字节在前（软件 ISP 的 gamma 曲线也按它标定）。预览路径已经改为 CPU 行拷贝，不再使用
EPIC 旋转/双层混合；换摄像头后先用 `camera_preview 0 0 1` 在实板上确认颜色，再把结论
记回该头文件。

## 屏幕尺寸

采集仍按"一帧 VGA"配置，显示缓冲由 `project/proj.conf` 选中的面板决定
（`LCD_HOR_RES_MAX` / `LCD_VER_RES_MAX`）。`camera_display_open()` 还会从 LCD 驱动
读回实际尺寸和格式。

| 项目 | 行为 |
| --- | --- |
| 几何 | 两边均不超过面板时原尺寸居中；任一边超过时，EPIC 横纵独立缩放铺满整屏 |
| 画布 | 2 块整屏 RGB565，位于 PSRAM2 的 `.bss.l2_non_ret_bss_frambuf` |
| 合成 | 原尺寸 RGB565 BE 使用 CPU 拷贝；RGB565 LE、UYVY 转换以及超屏缩放使用 EPIC |
| 提交 | `set_window()` 整屏 + `draw_rect_async()` |
| 换帧 | `tx_complete` 释放画布；CPU 可以同时写另一块画布 |

显示使用双整屏缓冲和异步整层提交。源帧能完整放入面板时保持原尺寸，超出时通过同一次
EPIC 作业完成格式转换和缩放，缩放耗时可通过运行时统计观察。

启动日志：

```text
camera: panel 1024x600 fmt=rgb888 align=1, buffer 1024x600 (1228800 bytes x 2)
camera: cfg 640x480 rgb565 ...
camera: preview started 640x480
```

预览画布和 LCD 层始终是 RGB565：即使面板本身是 RGB888，也只通过
`RTGRAPHIC_CTRL_SET_BUF_FORMAT` 告诉 LCDC 按 RGB565 读取这一层，由 LCDC 转换成面板
输出格式。

### 内存约束

- PSRAM1 的 `.RW_PSRAM_NON_RET`：2,457,600 B 相机帧（DCMI 双帧 + 稳定双帧）+
  393,216 B 图像处理 = 2,850,816 B（`0x2B8000`）。
- PSRAM2 的 `frambuf`：2 × 面板画布。CO5300 390×450 时为 2 × 351,000 B；
  HTM 1024×600 时为 2 × 1,228,800 B = `0x258000`。

原来 640×480 的 JPEG 解码缓冲已经移除：当前 OV2640 路径输出 RGB565，预览不经过
JPEG 解码。若以后要接 JPEG-only 传感器，需要单独增加解码缓冲；PSRAM1 现在还有空间，
但不要把解码缓冲再塞回 `camera_display.c` 的 `frambuf` 段。

## ARK7128 接入

### BT.656 分段耗时统计

预览稳定后执行 `camera_stats 5000`，采样约 5 秒。命令前后各输出一次 SDK 累计帧数和
`bt656 timing`，第二组耗时覆盖两次输出之间的窗口，每次输出后重新累计。
窗口包含第一组日志的打印时间，以日志中的实际 `window` 为准。可连续采样几次观察波动。

| 字段 | 统计范围 |
| --- | --- |
| `lock` | 获取适配层互斥锁的等待 |
| `get` | SDK `bt656_get` 等待和取出输入帧，包含超时调用 |
| `deliver` | 连续流准备 SDK 原始帧描述符，单次采集复制到调用方缓冲 |
| `release` | 单次采集完成或短帧被丢弃时归还 SDK 帧；连续流由消费者显式归还 |
| `notify` | 发布帧事件和执行框架回调 |
| `yield` | 工作线程调用 1 ms 延时后的实际唤醒间隔 |

各项输出样本数 `n`、平均值 `avg` 和最大值 `max`，单位为 ms。计时采用系统 tick，
当前板配置分辨率为 1 ms，平均值显示一位小数。测量包含线程调度等待。
窗口边界可能落在某次操作中间，各项样本数可能相差一次。

结合每 5 秒的应用日志一起观察。`camera: ... copy=` 在普通摄像头路径中统计复制到应用稳定帧池的耗时，BT.656 路径借用 SDK 原始帧。
`camera: stage` 中 `wait` 为等待空闲 LCD 画布，`blend` 包含画布写入耗时，BT.656 路径使用 EPIC 转色及按需缩放，
`dclean` 为整屏缓存写回，`push` 为 LCD 异步提交调用。`push` 不包含之后的异步扫描完成时间。
`deliver` 包含其内部子项，各线程又存在流水重叠，分析时应分别查看这些统计。
相邻两组 `sdk_frames/sdk_drop/published` 的差值可用于对照输入、SDK 丢帧与框架发布数量。

在 `project/proj.conf` 中选择 ARK7128 和输入制式。下面使用 NTSC 配置。

```ini
# CONFIG_BSP_USING_CAMERA1 is not set
CONFIG_PKG_USING_CAMERA_FRAMEWORK=y
# CONFIG_BSP_USING_GC032A is not set
CONFIG_SENSOR_USING_ARK7128=y
CONFIG_CAMERA_ARK7128_VIDEO_CVBS_NTSC=y
# CONFIG_BSP_USING_DCMI is not set
CONFIG_BSP_USING_BT656=y
CONFIG_BSP_USING_ARK7128=y
# CONFIG_BSP_USING_SDMMC2 is not set
```

DPI HDK 的旧版 `BSP_USING_CAMERA1` 会强制选择 SDK GC032A 和 DCMI，因此这里直接启用 `PKG_USING_CAMERA_FRAMEWORK`。该板 BT.656 与 SDMMC2 共用数据引脚，当前示例关闭 SDMMC2，SD 卡存储需配合板级接线重新配置。

PAL 选择 `CONFIG_CAMERA_ARK7128_VIDEO_CVBS_PAL=y`。AHD 选择 `CONFIG_CAMERA_ARK7128_VIDEO_AHD_720P_25=y` 或 `CONFIG_CAMERA_ARK7128_VIDEO_AHD_720P_30=y`，各制式单选。输入制式由框架的 `CAMERA_ARK7128_VIDEO_FORMAT` 菜单管理，构建时通过强制包含的 `bt656_sdk_config.h` 映射为 SDK `ARK7128_VIDEO_*` 宏，框架选择优先于 SDK 菜单保存值。控制寄存器由 SDK 驱动通过已注册的 RT-I2C 设备访问。ARK7128 自带采集时序。选择该图像源后，Kconfig 自动关闭 MCU XCLK，并隐藏 PWM 设备名和通道配置，`proj.conf` 可省略 `CAMERA_XCLK_*`。

```sh
scons --board=dpi-hdk_lb57eybbn6_n16_qspi -j8
```

CVBS 输出 720×240 或 720×288 单场，AHD 输出 1280×720 完整帧。ARK7128 框架接口始终返回 UYVY。BT.656 使用 SDK 内部 DMA 帧池，开流时应用传入空缓冲指针。例程借用原始帧，通过 `camera_blit.c` 调用 SDK EPIC，直接转换到 RGB565 LCD 画布，完成后归还源帧。任一边超过屏幕时在同一次 EPIC 作业中缩放铺满全屏，否则按原尺寸居中显示。

`src/camera/camera_blit.c` 是本示例的 EPIC helper，框架和 BT.656 驱动不依赖它。helper 使用普通 RGB565 输出、互斥串行提交和完成回调信号量。SDK 在完成回调前失效目标缓存。提交失败后示例禁止继续提交 EPIC 作业，需重启恢复。等待超过 100 ms 会打印错误，并继续保留源帧和目标缓冲直到完成回调到达。SDK 未提供单作业中止接口，若回调始终未到达，采集和停止操作将持续等待。

框架调用 SDK BT.656 接收器和 ARK7128 解码器 API，SDK 驱动负责 DCMI 中断、DMA 和 RT-I2C 控制。启用 `BSP_USING_BT656`，并确保 `BSP_USING_DCMI` 未启用。板级 pinmux 根据 SDK Kconfig 生成的 `BSP_USING_BT656` 配置数据线、PCLK 与 I2C。数据线、供电以及 LCD、SDMMC 引脚复用需按接线验证。

### BT.656 低 CPU 预览路径

硬件 ISP 配置使用如下数据流，每次 EPIC 操作均通过信号量休眠等待完成。

```text
SDK UYVY 帧池 -> 框架借用原始帧
             -> EPIC 转 RGB565（超屏时同步缩放）-> LCD 双画布 -> LCDC
             -> 完成后归还 SDK 源帧
```

采集线程在 EPIC 完成前保持 SDK 源帧的借用所有权。
初始化与画面尺寸变化时由 CPU 清黑并写回画布，其余预览帧直接提交硬件写入的画布。
默认预览逐帧由 EPIC 完成转换和画布写入。
`copy`、`blend` 包含硬件等待及线程调度时间，CPU 占用请结合 `camera_stats 5000` 的 HCPU 统计判断。
性能验收需重新烧录后对照 `fps`、`sdk_drop`、`failed` 和 HCPU 使用率。
