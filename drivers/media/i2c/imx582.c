// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the Sony IMX582 (48 MP quad-Bayer, 4-lane MIPI CSI-2) image sensor.
 *
 * Register tables were extracted from the vendor sensor module configuration of
 * the F(x)tec Pro1X (19.2 MHz external clock). Only the two binned modes are
 * supported; the 8000x6000 quad-Bayer/remosaic mode is not.
 * Structure follows imx582.c / gc08a3.c.
 */
#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/types.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define IMX582_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX582_CHIP_ID			0x0582

#define IMX582_STREAMING_REG		CCI_REG8(0x0100)

#define IMX582_EXP_REG			CCI_REG16(0x0202)
#define IMX582_EXP_MARGIN		48
#define IMX582_EXP_MIN			4
#define IMX582_EXP_STEP			1

/* Analogue gain = 1024 / (1024 - code) */
#define IMX582_AGAIN_REG		CCI_REG16(0x0204)
#define IMX582_AGAIN_MIN		0
#define IMX582_AGAIN_MAX		960
#define IMX582_AGAIN_STEP		1

#define IMX582_FRAME_LENGTH_REG		CCI_REG16(0x0340)
#define IMX582_VTS_MAX			0xffdc

#define IMX582_NATIVE_WIDTH		8000
#define IMX582_NATIVE_HEIGHT		6000

#define IMX582_DEFAULT_CLK_FREQ		(19200 * HZ_PER_KHZ)

static const s64 imx582_link_freq_menu_items[] = {
	456800000,	/* 4000x3000: 913.6 Mbps per lane */
	286400000,	/* 1920x1080: 572.8 Mbps per lane */
};

/* The two board rails behind the PCA9534 first, then the SoC PMIC rails. */
static const char *const imx582_supply_name[] = {
	"avdd18", "avdd28", "vio", "vana", "vdig",
};

struct imx582_reg_list {
	u32 num_of_regs;
	const struct cci_reg_sequence *regs;
};

struct imx582_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts_def;
	u64 pixel_rate;
	u8 link_freq_idx;
	struct v4l2_rect crop;
	struct imx582_reg_list reg_list;
};

/*
 * Global settings (vendor "init" table). The vendor table sets EXCK_FREQ to 24 MHz;
 * the board feeds 19.2 MHz, so 0x0136/0x0137 are written as 0x1333 here.
 */
static const struct cci_reg_sequence imx582_global_regs[] = {
	{ CCI_REG8(0x0136), 0x13 },
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x3c7e), 0x02 },
	{ CCI_REG8(0x3c7f), 0x05 },
	{ CCI_REG8(0x4ad9), 0x20 },
	{ CCI_REG8(0x4ada), 0x40 },
	{ CCI_REG8(0x4add), 0x20 },
	{ CCI_REG8(0x4ade), 0x48 },
	{ CCI_REG8(0x410b), 0x01 },
	{ CCI_REG8(0x4106), 0x78 },
	{ CCI_REG8(0x4107), 0x02 },
	{ CCI_REG8(0x5265), 0x13 },
	{ CCI_REG8(0x5268), 0x05 },
	{ CCI_REG8(0x526a), 0x27 },
	{ CCI_REG8(0x526b), 0x23 },
	{ CCI_REG8(0x5727), 0x77 },
	{ CCI_REG8(0x5729), 0x05 },
	{ CCI_REG8(0x572b), 0x0a },
	{ CCI_REG8(0x5737), 0x88 },
	{ CCI_REG8(0x5739), 0x0f },
	{ CCI_REG8(0x573b), 0x0a },
	{ CCI_REG8(0x574b), 0x4d },
	{ CCI_REG8(0x574f), 0x0a },
	{ CCI_REG8(0x5757), 0xa8 },
	{ CCI_REG8(0x5759), 0x14 },
	{ CCI_REG8(0x575b), 0x0a },
	{ CCI_REG8(0x5765), 0x8c },
	{ CCI_REG8(0x5768), 0x00 },
	{ CCI_REG8(0x5769), 0xe7 },
	{ CCI_REG8(0x577d), 0x5a },
	{ CCI_REG8(0x577f), 0x00 },
	{ CCI_REG8(0x5781), 0x0a },
	{ CCI_REG8(0x5783), 0x95 },
	{ CCI_REG8(0x5787), 0xc2 },
	{ CCI_REG8(0x5789), 0x06 },
	{ CCI_REG8(0x578b), 0x0a },
	{ CCI_REG8(0x579b), 0x8a },
	{ CCI_REG8(0x579d), 0x00 },
	{ CCI_REG8(0x579f), 0x0a },
	{ CCI_REG8(0x57a5), 0x95 },
	{ CCI_REG8(0x57a9), 0x99 },
	{ CCI_REG8(0x57ab), 0x01 },
	{ CCI_REG8(0x57af), 0xc9 },
	{ CCI_REG8(0x57b3), 0x95 },
	{ CCI_REG8(0x57bf), 0x00 },
	{ CCI_REG8(0x57c1), 0x0a },
	{ CCI_REG8(0x57c9), 0x00 },
	{ CCI_REG8(0x57cb), 0x0a },
	{ CCI_REG8(0x5801), 0x00 },
	{ CCI_REG8(0x5803), 0x0a },
	{ CCI_REG8(0x5811), 0x00 },
	{ CCI_REG8(0x5813), 0x0a },
	{ CCI_REG8(0x5b79), 0xb5 },
	{ CCI_REG8(0x5b7b), 0x51 },
	{ CCI_REG8(0x5c57), 0x54 },
	{ CCI_REG8(0x5c59), 0xd9 },
	{ CCI_REG8(0x5c5b), 0x90 },
	{ CCI_REG8(0x5c5d), 0x18 },
	{ CCI_REG8(0x5c5f), 0x2a },
	{ CCI_REG8(0x5c61), 0xaf },
	{ CCI_REG8(0x5c62), 0x01 },
	{ CCI_REG8(0x5c63), 0xba },
	{ CCI_REG8(0x5c65), 0x42 },
	{ CCI_REG8(0x5c67), 0xc8 },
	{ CCI_REG8(0x5c69), 0x4d },
	{ CCI_REG8(0x5c6b), 0xbc },
	{ CCI_REG8(0x5c6d), 0x44 },
	{ CCI_REG8(0x5c7f), 0x40 },
	{ CCI_REG8(0x5c81), 0xa7 },
	{ CCI_REG8(0x5c82), 0x01 },
	{ CCI_REG8(0x5c83), 0xd8 },
	{ CCI_REG8(0x5c85), 0xa6 },
	{ CCI_REG8(0x5c8b), 0x6f },
	{ CCI_REG8(0x5c8c), 0x01 },
	{ CCI_REG8(0x5c8d), 0xf7 },
	{ CCI_REG8(0x6024), 0x05 },
	{ CCI_REG8(0x6027), 0x05 },
	{ CCI_REG8(0x6030), 0x05 },
	{ CCI_REG8(0x6033), 0x05 },
	{ CCI_REG8(0x603c), 0x05 },
	{ CCI_REG8(0x603f), 0x05 },
	{ CCI_REG8(0x6048), 0x05 },
	{ CCI_REG8(0x604b), 0x05 },
	{ CCI_REG8(0x606a), 0x08 },
	{ CCI_REG8(0x606f), 0x08 },
	{ CCI_REG8(0x6071), 0x08 },
	{ CCI_REG8(0x6079), 0x06 },
	{ CCI_REG8(0x607a), 0x07 },
	{ CCI_REG8(0x607b), 0x07 },
	{ CCI_REG8(0x607c), 0x06 },
	{ CCI_REG8(0x607d), 0x0d },
	{ CCI_REG8(0x607e), 0x06 },
	{ CCI_REG8(0x607f), 0x06 },
	{ CCI_REG8(0x6080), 0x06 },
	{ CCI_REG8(0x6081), 0x0e },
	{ CCI_REG8(0x6082), 0x06 },
	{ CCI_REG8(0x6083), 0x06 },
	{ CCI_REG8(0x6084), 0x0e },
	{ CCI_REG8(0x6085), 0x0b },
	{ CCI_REG8(0x6086), 0x0e },
	{ CCI_REG8(0x6087), 0x0e },
	{ CCI_REG8(0x6088), 0x0e },
	{ CCI_REG8(0x6089), 0x0b },
	{ CCI_REG8(0x608b), 0x0e },
	{ CCI_REG8(0x608c), 0x0e },
	{ CCI_REG8(0x6091), 0x06 },
	{ CCI_REG8(0x6095), 0x06 },
	{ CCI_REG8(0x6098), 0x06 },
	{ CCI_REG8(0x6099), 0x06 },
	{ CCI_REG8(0x609a), 0x06 },
	{ CCI_REG8(0x609b), 0x06 },
	{ CCI_REG8(0x609c), 0x06 },
	{ CCI_REG8(0x609d), 0x06 },
	{ CCI_REG8(0x609e), 0x06 },
	{ CCI_REG8(0x609f), 0x06 },
	{ CCI_REG8(0x60a0), 0x06 },
	{ CCI_REG8(0x60b7), 0x32 },
	{ CCI_REG8(0x60c1), 0x32 },
	{ CCI_REG8(0x60c5), 0x32 },
	{ CCI_REG8(0x60d5), 0x99 },
	{ CCI_REG8(0x60df), 0x99 },
	{ CCI_REG8(0x60e3), 0x99 },
	{ CCI_REG8(0x60f3), 0x99 },
	{ CCI_REG8(0x60f7), 0xad },
	{ CCI_REG8(0x60fb), 0xce },
	{ CCI_REG8(0x60fd), 0x99 },
	{ CCI_REG8(0x60ff), 0xce },
	{ CCI_REG8(0x6103), 0xce },
	{ CCI_REG8(0x6147), 0x0d },
	{ CCI_REG8(0x6148), 0x0d },
	{ CCI_REG8(0x6149), 0x0d },
	{ CCI_REG8(0x614a), 0x0d },
	{ CCI_REG8(0x614b), 0x0d },
	{ CCI_REG8(0x614c), 0x0d },
	{ CCI_REG8(0x614d), 0x02 },
	{ CCI_REG8(0x614e), 0x0d },
	{ CCI_REG8(0x614f), 0x0d },
	{ CCI_REG8(0x6150), 0x02 },
	{ CCI_REG8(0x6151), 0x0d },
	{ CCI_REG8(0x6152), 0x02 },
	{ CCI_REG8(0x6153), 0x02 },
	{ CCI_REG8(0x6154), 0x02 },
	{ CCI_REG8(0x6155), 0x02 },
	{ CCI_REG8(0x621e), 0x50 },
	{ CCI_REG8(0x6223), 0x6e },
	{ CCI_REG8(0x621f), 0x3c },
	{ CCI_REG8(0x6224), 0x5e },
	{ CCI_REG8(0x6229), 0x64 },
	{ CCI_REG8(0x6220), 0x30 },
	{ CCI_REG8(0x6225), 0x5c },
	{ CCI_REG8(0x622a), 0x66 },
	{ CCI_REG8(0x6221), 0x30 },
	{ CCI_REG8(0x6226), 0x5c },
	{ CCI_REG8(0x622b), 0x66 },
	{ CCI_REG8(0x6106), 0x16 },
	{ CCI_REG8(0x610a), 0x17 },
	{ CCI_REG8(0x610e), 0x18 },
	{ CCI_REG8(0x6112), 0x18 },
	{ CCI_REG8(0x6116), 0x18 },
	{ CCI_REG8(0x6107), 0x15 },
	{ CCI_REG8(0x610b), 0x16 },
	{ CCI_REG8(0x610f), 0x16 },
	{ CCI_REG8(0x6113), 0x17 },
	{ CCI_REG8(0x6117), 0x18 },
	{ CCI_REG8(0x6108), 0x0e },
	{ CCI_REG8(0x610c), 0x0f },
	{ CCI_REG8(0x6110), 0x0f },
	{ CCI_REG8(0x6114), 0x10 },
	{ CCI_REG8(0x6118), 0x11 },
	{ CCI_REG8(0x5e2c), 0x03 },
	{ CCI_REG8(0x5e2d), 0x03 },
	{ CCI_REG8(0xa596), 0x06 },
	{ CCI_REG8(0xa779), 0x20 },
	{ CCI_REG8(0xa112), 0x68 },
	{ CCI_REG8(0xa113), 0x56 },
	{ CCI_REG8(0xa114), 0x2b },
	{ CCI_REG8(0xa115), 0x55 },
	{ CCI_REG8(0xa116), 0x55 },
	{ CCI_REG8(0xa117), 0x16 },
	{ CCI_REG8(0xa119), 0x51 },
	{ CCI_REG8(0xa11a), 0x34 },
	{ CCI_REG8(0xac12), 0x01 },
	{ CCI_REG8(0xac13), 0x26 },
	{ CCI_REG8(0xac14), 0x01 },
	{ CCI_REG8(0xac15), 0x26 },
	{ CCI_REG8(0xac17), 0xc4 },
	{ CCI_REG8(0xb069), 0x02 },
	{ CCI_REG8(0xa597), 0x13 },
	{ CCI_REG8(0xa598), 0x13 },
	{ CCI_REG8(0xea4b), 0x00 },
	{ CCI_REG8(0xea4c), 0x00 },
	{ CCI_REG8(0xea4d), 0x00 },
	{ CCI_REG8(0xea4e), 0x00 },
	{ CCI_REG8(0xa139), 0x4f },
	{ CCI_REG8(0xa13a), 0x48 },
	{ CCI_REG8(0xa13b), 0x45 },
	{ CCI_REG8(0xa13c), 0x02 },
	{ CCI_REG8(0xa13f), 0x23 },
	{ CCI_REG8(0xa140), 0x16 },
	{ CCI_REG8(0xa141), 0x12 },
	{ CCI_REG8(0xa142), 0x02 },
	{ CCI_REG8(0xf001), 0x10 },
	{ CCI_REG8(0xf00d), 0x40 },
	{ CCI_REG8(0xf031), 0x10 },
	{ CCI_REG8(0xf03d), 0x40 },
	{ CCI_REG8(0xf44b), 0x80 },
	{ CCI_REG8(0xf44d), 0x06 },
	{ CCI_REG8(0xf44e), 0x80 },
	{ CCI_REG8(0xf450), 0x06 },
	{ CCI_REG8(0xf451), 0x80 },
	{ CCI_REG8(0xf453), 0x06 },
	{ CCI_REG8(0xf454), 0x80 },
	{ CCI_REG8(0xf456), 0x06 },
	{ CCI_REG8(0xf457), 0x80 },
	{ CCI_REG8(0xf459), 0x06 },
	{ CCI_REG8(0xf478), 0x20 },
	{ CCI_REG8(0xf47b), 0x20 },
	{ CCI_REG8(0xf47e), 0x20 },
	{ CCI_REG8(0xf481), 0x20 },
	{ CCI_REG8(0xf484), 0x20 },
	{ CCI_REG8(0xaf05), 0x48 },
	{ CCI_REG8(0x3f89), 0x01 },
	{ CCI_REG8(0x5c6e), 0x01 },
	{ CCI_REG8(0x5c6f), 0xe5 },
	{ CCI_REG8(0x5c73), 0x34 },
	{ CCI_REG8(0x5c74), 0x02 },
	{ CCI_REG8(0x5c75), 0xbc },
	{ CCI_REG8(0x6157), 0x21 },
	{ CCI_REG8(0x6159), 0x0c },
	{ CCI_REG8(0x615b), 0x0c },
	{ CCI_REG8(0x615d), 0x0a },
	{ CCI_REG8(0x6161), 0x22 },
	{ CCI_REG8(0x6163), 0x20 },
	{ CCI_REG8(0x6165), 0x1f },
	{ CCI_REG8(0x6167), 0x1a },
	{ CCI_REG8(0x616b), 0x22 },
	{ CCI_REG8(0x616d), 0x21 },
	{ CCI_REG8(0x616f), 0x20 },
	{ CCI_REG8(0x6171), 0x1b },
	{ CCI_REG8(0x6175), 0x23 },
	{ CCI_REG8(0x6177), 0x22 },
	{ CCI_REG8(0x6179), 0x21 },
	{ CCI_REG8(0x617b), 0x1e },
	{ CCI_REG8(0x617f), 0x23 },
	{ CCI_REG8(0x6181), 0x23 },
	{ CCI_REG8(0x6183), 0x23 },
	{ CCI_REG8(0x6185), 0x1e },
	{ CCI_REG8(0x6188), 0xb4 },
	{ CCI_REG8(0x6189), 0x7e },
	{ CCI_REG8(0x618a), 0x96 },
	{ CCI_REG8(0x618b), 0x50 },
	{ CCI_REG8(0x618d), 0xd2 },
	{ CCI_REG8(0x618e), 0xc8 },
	{ CCI_REG8(0x618f), 0xb4 },
	{ CCI_REG8(0x6190), 0x78 },
	{ CCI_REG8(0x6192), 0xe6 },
	{ CCI_REG8(0x6193), 0xcc },
	{ CCI_REG8(0x6194), 0xb4 },
	{ CCI_REG8(0x6195), 0x82 },
	{ CCI_REG8(0x6197), 0xe6 },
	{ CCI_REG8(0x6198), 0xd2 },
	{ CCI_REG8(0x6199), 0xd2 },
	{ CCI_REG8(0x619a), 0xaa },
	{ CCI_REG8(0x619c), 0xe6 },
	{ CCI_REG8(0x619d), 0xe8 },
	{ CCI_REG8(0x619e), 0xdc },
	{ CCI_REG8(0x619f), 0xcd },
	{ CCI_REG8(0x61a1), 0x09 },
	{ CCI_REG8(0x61a2), 0x0a },
	{ CCI_REG8(0x61a3), 0x0b },
	{ CCI_REG8(0x61a4), 0x0a },
	{ CCI_REG8(0x61a6), 0x08 },
	{ CCI_REG8(0x61a7), 0x0a },
	{ CCI_REG8(0x61a8), 0x0b },
	{ CCI_REG8(0x61a9), 0x0a },
	{ CCI_REG8(0x61ab), 0x08 },
	{ CCI_REG8(0x61ac), 0x0a },
	{ CCI_REG8(0x61ad), 0x0b },
	{ CCI_REG8(0x61ae), 0x0a },
	{ CCI_REG8(0x61b0), 0x08 },
	{ CCI_REG8(0x61b1), 0x08 },
	{ CCI_REG8(0x61b2), 0x0a },
	{ CCI_REG8(0x61b3), 0x09 },
	{ CCI_REG8(0x61b5), 0x08 },
	{ CCI_REG8(0x61b6), 0x08 },
	{ CCI_REG8(0x61b7), 0x09 },
	{ CCI_REG8(0x61b8), 0x09 },
	{ CCI_REG8(0x61c4), 0x0f },
	{ CCI_REG8(0x61c5), 0x05 },
	{ CCI_REG8(0x61c9), 0x14 },
	{ CCI_REG8(0x61ca), 0x05 },
	{ CCI_REG8(0x61cc), 0x0a },
	{ CCI_REG8(0x61ce), 0x14 },
	{ CCI_REG8(0x61cf), 0x14 },
	{ CCI_REG8(0x61d1), 0x23 },
	{ CCI_REG8(0xc448), 0x01 },
	{ CCI_REG8(0xc44b), 0x07 },
	{ CCI_REG8(0xc44c), 0x0e },
	{ CCI_REG8(0xc44d), 0x50 },
	{ CCI_REG8(0xc451), 0x00 },
	{ CCI_REG8(0xc452), 0x01 },
	{ CCI_REG8(0xc455), 0x00 },
	{ CCI_REG8(0x4106), 0x71 },
	{ CCI_REG8(0x4107), 0x01 },
	{ CCI_REG8(0x5265), 0x13 },
	{ CCI_REG8(0x5268), 0x05 },
	{ CCI_REG8(0x526a), 0x27 },
	{ CCI_REG8(0x526b), 0x23 },
	{ CCI_REG8(0x5727), 0x77 },
	{ CCI_REG8(0x5729), 0x05 },
	{ CCI_REG8(0x572b), 0x0a },
	{ CCI_REG8(0x5737), 0x88 },
	{ CCI_REG8(0x5739), 0x0f },
	{ CCI_REG8(0x573b), 0x0a },
	{ CCI_REG8(0x574b), 0x4d },
	{ CCI_REG8(0x574f), 0x0a },
	{ CCI_REG8(0x5757), 0xa8 },
	{ CCI_REG8(0x5759), 0x14 },
	{ CCI_REG8(0x575b), 0x0a },
	{ CCI_REG8(0x5765), 0x8c },
	{ CCI_REG8(0x5768), 0x00 },
	{ CCI_REG8(0x5769), 0xe7 },
	{ CCI_REG8(0x577d), 0x5a },
	{ CCI_REG8(0x577f), 0x00 },
	{ CCI_REG8(0x5781), 0x0a },
	{ CCI_REG8(0x5783), 0x95 },
	{ CCI_REG8(0x5787), 0xc2 },
	{ CCI_REG8(0x5789), 0x06 },
	{ CCI_REG8(0x578b), 0x0a },
	{ CCI_REG8(0x579b), 0x8a },
	{ CCI_REG8(0x579d), 0x00 },
	{ CCI_REG8(0x579f), 0x0a },
	{ CCI_REG8(0x57a5), 0x95 },
	{ CCI_REG8(0x57a9), 0x99 },
	{ CCI_REG8(0x57ab), 0x01 },
	{ CCI_REG8(0x57af), 0xc9 },
	{ CCI_REG8(0x57b3), 0x95 },
	{ CCI_REG8(0x57bf), 0x00 },
	{ CCI_REG8(0x57c1), 0x0a },
	{ CCI_REG8(0x57c9), 0x00 },
	{ CCI_REG8(0x57cb), 0x0a },
	{ CCI_REG8(0x5801), 0x00 },
	{ CCI_REG8(0x5803), 0x0a },
	{ CCI_REG8(0x5811), 0x00 },
	{ CCI_REG8(0x5813), 0x0a },
	{ CCI_REG8(0x5b79), 0xb5 },
	{ CCI_REG8(0x5b7b), 0x51 },
	{ CCI_REG8(0x5c57), 0x54 },
	{ CCI_REG8(0x5c59), 0xd9 },
	{ CCI_REG8(0x5c5b), 0x90 },
	{ CCI_REG8(0x5c5d), 0x18 },
	{ CCI_REG8(0x5c5f), 0x2a },
	{ CCI_REG8(0x5c61), 0xaf },
	{ CCI_REG8(0x5c62), 0x01 },
	{ CCI_REG8(0x5c63), 0xba },
	{ CCI_REG8(0x5c65), 0x42 },
	{ CCI_REG8(0x5c67), 0xc8 },
	{ CCI_REG8(0x5c69), 0x4d },
	{ CCI_REG8(0x5c6b), 0xbc },
	{ CCI_REG8(0x5c6d), 0x44 },
	{ CCI_REG8(0x5c7f), 0x40 },
	{ CCI_REG8(0x5c81), 0xa7 },
	{ CCI_REG8(0x5c82), 0x01 },
	{ CCI_REG8(0x5c83), 0xd8 },
	{ CCI_REG8(0x5c85), 0xa6 },
	{ CCI_REG8(0x5c8b), 0x6f },
	{ CCI_REG8(0x5c8c), 0x01 },
	{ CCI_REG8(0x5c8d), 0xf7 },
	{ CCI_REG8(0x6024), 0x05 },
	{ CCI_REG8(0x6027), 0x05 },
	{ CCI_REG8(0x6030), 0x05 },
	{ CCI_REG8(0x6033), 0x05 },
	{ CCI_REG8(0x603c), 0x05 },
	{ CCI_REG8(0x603f), 0x05 },
	{ CCI_REG8(0x6048), 0x05 },
	{ CCI_REG8(0x604b), 0x05 },
	{ CCI_REG8(0x606a), 0x08 },
	{ CCI_REG8(0x606f), 0x08 },
	{ CCI_REG8(0x6071), 0x08 },
	{ CCI_REG8(0x6079), 0x06 },
	{ CCI_REG8(0x607a), 0x07 },
	{ CCI_REG8(0x607b), 0x07 },
	{ CCI_REG8(0x607c), 0x06 },
	{ CCI_REG8(0x607d), 0x0d },
	{ CCI_REG8(0x607e), 0x06 },
	{ CCI_REG8(0x607f), 0x06 },
	{ CCI_REG8(0x6080), 0x06 },
	{ CCI_REG8(0x6081), 0x0e },
	{ CCI_REG8(0x6082), 0x06 },
	{ CCI_REG8(0x6083), 0x06 },
	{ CCI_REG8(0x6084), 0x0e },
	{ CCI_REG8(0x6085), 0x0b },
	{ CCI_REG8(0x6086), 0x0e },
	{ CCI_REG8(0x6087), 0x0e },
	{ CCI_REG8(0x6088), 0x0e },
	{ CCI_REG8(0x6089), 0x0b },
	{ CCI_REG8(0x608b), 0x0e },
	{ CCI_REG8(0x608c), 0x0e },
	{ CCI_REG8(0x6091), 0x06 },
	{ CCI_REG8(0x6095), 0x06 },
	{ CCI_REG8(0x6098), 0x06 },
	{ CCI_REG8(0x6099), 0x06 },
	{ CCI_REG8(0x609a), 0x06 },
	{ CCI_REG8(0x609b), 0x06 },
	{ CCI_REG8(0x609c), 0x06 },
	{ CCI_REG8(0x609d), 0x06 },
	{ CCI_REG8(0x609e), 0x06 },
	{ CCI_REG8(0x609f), 0x06 },
	{ CCI_REG8(0x60a0), 0x06 },
	{ CCI_REG8(0x60b7), 0x32 },
	{ CCI_REG8(0x60c1), 0x32 },
	{ CCI_REG8(0x60c5), 0x32 },
	{ CCI_REG8(0x60d5), 0x99 },
	{ CCI_REG8(0x60df), 0x99 },
	{ CCI_REG8(0x60e3), 0x99 },
	{ CCI_REG8(0x60f3), 0x99 },
	{ CCI_REG8(0x60f7), 0xad },
	{ CCI_REG8(0x60fb), 0xce },
	{ CCI_REG8(0x60fd), 0x99 },
	{ CCI_REG8(0x60ff), 0xce },
	{ CCI_REG8(0x6103), 0xce },
	{ CCI_REG8(0x6147), 0x0d },
	{ CCI_REG8(0x6148), 0x0d },
	{ CCI_REG8(0x6149), 0x0d },
	{ CCI_REG8(0x614a), 0x0d },
	{ CCI_REG8(0x614b), 0x0d },
	{ CCI_REG8(0x614c), 0x0d },
	{ CCI_REG8(0x614d), 0x02 },
	{ CCI_REG8(0x614e), 0x0d },
	{ CCI_REG8(0x614f), 0x0d },
	{ CCI_REG8(0x6150), 0x02 },
	{ CCI_REG8(0x6151), 0x0d },
	{ CCI_REG8(0x6152), 0x02 },
	{ CCI_REG8(0x6153), 0x02 },
	{ CCI_REG8(0x6154), 0x02 },
	{ CCI_REG8(0x6155), 0x02 },
	{ CCI_REG8(0x621e), 0x50 },
	{ CCI_REG8(0x6223), 0x6e },
	{ CCI_REG8(0x621f), 0x3c },
	{ CCI_REG8(0x6224), 0x5e },
	{ CCI_REG8(0x6229), 0x64 },
	{ CCI_REG8(0x6220), 0x30 },
	{ CCI_REG8(0x6225), 0x5c },
	{ CCI_REG8(0x622a), 0x66 },
	{ CCI_REG8(0x6221), 0x30 },
	{ CCI_REG8(0x6226), 0x5c },
	{ CCI_REG8(0x622b), 0x66 },
	{ CCI_REG8(0x6106), 0x16 },
	{ CCI_REG8(0x610a), 0x17 },
	{ CCI_REG8(0x610e), 0x18 },
	{ CCI_REG8(0x6112), 0x18 },
	{ CCI_REG8(0x6116), 0x18 },
	{ CCI_REG8(0x6107), 0x15 },
	{ CCI_REG8(0x610b), 0x16 },
	{ CCI_REG8(0x610f), 0x16 },
	{ CCI_REG8(0x6113), 0x17 },
	{ CCI_REG8(0x6117), 0x18 },
	{ CCI_REG8(0x6108), 0x0e },
	{ CCI_REG8(0x610c), 0x0f },
	{ CCI_REG8(0x6110), 0x0f },
	{ CCI_REG8(0x6114), 0x10 },
	{ CCI_REG8(0x6118), 0x11 },
	{ CCI_REG8(0x5e2c), 0x03 },
	{ CCI_REG8(0x5e2d), 0x03 },
	{ CCI_REG8(0xa596), 0x06 },
	{ CCI_REG8(0xa779), 0x20 },
	{ CCI_REG8(0xa112), 0x68 },
	{ CCI_REG8(0xa113), 0x56 },
	{ CCI_REG8(0xa114), 0x2b },
	{ CCI_REG8(0xa115), 0x55 },
	{ CCI_REG8(0xa116), 0x55 },
	{ CCI_REG8(0xa117), 0x16 },
	{ CCI_REG8(0xa119), 0x51 },
	{ CCI_REG8(0xa11a), 0x34 },
	{ CCI_REG8(0xac12), 0x01 },
	{ CCI_REG8(0xac13), 0x26 },
	{ CCI_REG8(0xac14), 0x01 },
	{ CCI_REG8(0xac15), 0x26 },
	{ CCI_REG8(0xac17), 0xc4 },
	{ CCI_REG8(0xb069), 0x02 },
	{ CCI_REG8(0xa597), 0x13 },
	{ CCI_REG8(0xa598), 0x13 },
	{ CCI_REG8(0xea4b), 0x00 },
	{ CCI_REG8(0xea4c), 0x00 },
	{ CCI_REG8(0xea4d), 0x00 },
	{ CCI_REG8(0xea4e), 0x00 },
	{ CCI_REG8(0xa139), 0x4f },
	{ CCI_REG8(0xa13a), 0x48 },
	{ CCI_REG8(0xa13b), 0x45 },
	{ CCI_REG8(0xa13c), 0x02 },
	{ CCI_REG8(0xa13f), 0x23 },
	{ CCI_REG8(0xa140), 0x16 },
	{ CCI_REG8(0xa141), 0x12 },
	{ CCI_REG8(0xa142), 0x02 },
	{ CCI_REG8(0xf001), 0x10 },
	{ CCI_REG8(0xf00d), 0x40 },
	{ CCI_REG8(0xf031), 0x10 },
	{ CCI_REG8(0xf03d), 0x40 },
	{ CCI_REG8(0xf44b), 0x80 },
	{ CCI_REG8(0xf44d), 0x06 },
	{ CCI_REG8(0xf44e), 0x80 },
	{ CCI_REG8(0xf450), 0x06 },
	{ CCI_REG8(0xf451), 0x80 },
	{ CCI_REG8(0xf453), 0x06 },
	{ CCI_REG8(0xf454), 0x80 },
	{ CCI_REG8(0xf456), 0x06 },
	{ CCI_REG8(0xf457), 0x80 },
	{ CCI_REG8(0xf459), 0x06 },
	{ CCI_REG8(0xf478), 0x20 },
	{ CCI_REG8(0xf47b), 0x20 },
	{ CCI_REG8(0xf47e), 0x20 },
	{ CCI_REG8(0xf481), 0x20 },
	{ CCI_REG8(0xf484), 0x20 },
	{ CCI_REG8(0xaf05), 0x48 },
	{ CCI_REG8(0x3f89), 0x01 },
	{ CCI_REG8(0x5c6e), 0x01 },
	{ CCI_REG8(0x5c6f), 0xe5 },
	{ CCI_REG8(0x5c73), 0x34 },
	{ CCI_REG8(0x5c74), 0x02 },
	{ CCI_REG8(0x5c75), 0xbc },
	{ CCI_REG8(0x6157), 0x21 },
	{ CCI_REG8(0x6159), 0x0c },
	{ CCI_REG8(0x615b), 0x0c },
	{ CCI_REG8(0x615d), 0x0a },
	{ CCI_REG8(0x6161), 0x22 },
	{ CCI_REG8(0x6163), 0x20 },
	{ CCI_REG8(0x6165), 0x1f },
	{ CCI_REG8(0x6167), 0x1a },
	{ CCI_REG8(0x616b), 0x22 },
	{ CCI_REG8(0x616d), 0x21 },
	{ CCI_REG8(0x616f), 0x20 },
	{ CCI_REG8(0x6171), 0x1b },
	{ CCI_REG8(0x6175), 0x23 },
	{ CCI_REG8(0x6177), 0x22 },
	{ CCI_REG8(0x6179), 0x21 },
	{ CCI_REG8(0x617b), 0x1e },
	{ CCI_REG8(0x617f), 0x23 },
	{ CCI_REG8(0x6181), 0x23 },
	{ CCI_REG8(0x6183), 0x23 },
	{ CCI_REG8(0x6185), 0x1e },
	{ CCI_REG8(0x6188), 0xb4 },
	{ CCI_REG8(0x6189), 0x7e },
	{ CCI_REG8(0x618a), 0x96 },
	{ CCI_REG8(0x618b), 0x50 },
	{ CCI_REG8(0x618d), 0xd2 },
	{ CCI_REG8(0x618e), 0xc8 },
	{ CCI_REG8(0x618f), 0xb4 },
	{ CCI_REG8(0x6190), 0x78 },
	{ CCI_REG8(0x6192), 0xe6 },
	{ CCI_REG8(0x6193), 0xcc },
	{ CCI_REG8(0x6194), 0xb4 },
	{ CCI_REG8(0x6195), 0x82 },
	{ CCI_REG8(0x6197), 0xe6 },
	{ CCI_REG8(0x6198), 0xd2 },
	{ CCI_REG8(0x6199), 0xd2 },
	{ CCI_REG8(0x619a), 0xaa },
	{ CCI_REG8(0x619c), 0xe6 },
	{ CCI_REG8(0x619d), 0xe8 },
	{ CCI_REG8(0x619e), 0xdc },
	{ CCI_REG8(0x619f), 0xcd },
	{ CCI_REG8(0x61a1), 0x09 },
	{ CCI_REG8(0x61a2), 0x0a },
	{ CCI_REG8(0x61a3), 0x0b },
	{ CCI_REG8(0x61a4), 0x0a },
	{ CCI_REG8(0x61a6), 0x08 },
	{ CCI_REG8(0x61a7), 0x0a },
	{ CCI_REG8(0x61a8), 0x0b },
	{ CCI_REG8(0x61a9), 0x0a },
	{ CCI_REG8(0x61ab), 0x08 },
	{ CCI_REG8(0x61ac), 0x0a },
	{ CCI_REG8(0x61ad), 0x0b },
	{ CCI_REG8(0x61ae), 0x0a },
	{ CCI_REG8(0x61b0), 0x08 },
	{ CCI_REG8(0x61b1), 0x08 },
	{ CCI_REG8(0x61b2), 0x0a },
	{ CCI_REG8(0x61b3), 0x09 },
	{ CCI_REG8(0x61b5), 0x08 },
	{ CCI_REG8(0x61b6), 0x08 },
	{ CCI_REG8(0x61b7), 0x09 },
	{ CCI_REG8(0x61b8), 0x09 },
	{ CCI_REG8(0x61c4), 0x0f },
	{ CCI_REG8(0x61c5), 0x05 },
	{ CCI_REG8(0x61c9), 0x14 },
	{ CCI_REG8(0x61ca), 0x05 },
	{ CCI_REG8(0x61cc), 0x0a },
	{ CCI_REG8(0x61ce), 0x14 },
	{ CCI_REG8(0x61cf), 0x14 },
	{ CCI_REG8(0x61d1), 0x23 },
	{ CCI_REG8(0xc448), 0x01 },
	{ CCI_REG8(0xc44b), 0x07 },
	{ CCI_REG8(0xc44c), 0x0e },
	{ CCI_REG8(0xc44d), 0x50 },
	{ CCI_REG8(0xc451), 0x00 },
	{ CCI_REG8(0xc452), 0x01 },
	{ CCI_REG8(0xc455), 0x00 },
	{ CCI_REG8(0x410b), 0x00 },
	{ CCI_REG8(0x4ad9), 0x20 },
	{ CCI_REG8(0x4ada), 0xd8 },
	{ CCI_REG8(0x4add), 0x20 },
	{ CCI_REG8(0x4ade), 0xe0 },
	{ CCI_REG8(0x6e28), 0x00 },
	{ CCI_REG8(0x3c00), 0x10 },
	{ CCI_REG8(0x3c01), 0x10 },
	{ CCI_REG8(0x3c02), 0x10 },
	{ CCI_REG8(0x3c03), 0x10 },
	{ CCI_REG8(0x3c04), 0x10 },
	{ CCI_REG8(0x3c05), 0x01 },
	{ CCI_REG8(0x3c06), 0x00 },
	{ CCI_REG8(0x3c07), 0x00 },
	{ CCI_REG8(0x3c08), 0x03 },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c0a), 0x01 },
	{ CCI_REG8(0x3c0b), 0x00 },
	{ CCI_REG8(0x3c0c), 0x00 },
	{ CCI_REG8(0x3c0d), 0x03 },
	{ CCI_REG8(0x3c0e), 0xff },
	{ CCI_REG8(0x3c0f), 0x20 },
	{ CCI_REG8(0x6e1d), 0x00 },
	{ CCI_REG8(0x6e25), 0x00 },
	{ CCI_REG8(0x6e38), 0x03 },
	{ CCI_REG8(0x6e3b), 0x01 },
	{ CCI_REG8(0x9004), 0x2c },
	{ CCI_REG8(0x9200), 0xf4 },
	{ CCI_REG8(0x9201), 0xa7 },
	{ CCI_REG8(0x9202), 0xf4 },
	{ CCI_REG8(0x9203), 0xaa },
	{ CCI_REG8(0x9204), 0xf4 },
	{ CCI_REG8(0x9205), 0xad },
	{ CCI_REG8(0x9206), 0xf4 },
	{ CCI_REG8(0x9207), 0xb0 },
	{ CCI_REG8(0x9208), 0xf4 },
	{ CCI_REG8(0x9209), 0xb3 },
	{ CCI_REG8(0x920a), 0xb7 },
	{ CCI_REG8(0x920b), 0x34 },
	{ CCI_REG8(0x920c), 0xb7 },
	{ CCI_REG8(0x920d), 0x36 },
	{ CCI_REG8(0x920e), 0xb7 },
	{ CCI_REG8(0x920f), 0x37 },
	{ CCI_REG8(0x9210), 0xb7 },
	{ CCI_REG8(0x9211), 0x38 },
	{ CCI_REG8(0x9212), 0xb7 },
	{ CCI_REG8(0x9213), 0x39 },
	{ CCI_REG8(0x9214), 0xb7 },
	{ CCI_REG8(0x9215), 0x3a },
	{ CCI_REG8(0x9216), 0xb7 },
	{ CCI_REG8(0x9217), 0x3c },
	{ CCI_REG8(0x9218), 0xb7 },
	{ CCI_REG8(0x9219), 0x3d },
	{ CCI_REG8(0x921a), 0xb7 },
	{ CCI_REG8(0x921b), 0x3e },
	{ CCI_REG8(0x921c), 0xb7 },
	{ CCI_REG8(0x921d), 0x3f },
	{ CCI_REG8(0x921e), 0x85 },
	{ CCI_REG8(0x921f), 0x77 },
	{ CCI_REG8(0x9226), 0x42 },
	{ CCI_REG8(0x9227), 0x52 },
	{ CCI_REG8(0x9228), 0x60 },
	{ CCI_REG8(0x9229), 0xb9 },
	{ CCI_REG8(0x922a), 0x60 },
	{ CCI_REG8(0x922b), 0xbf },
	{ CCI_REG8(0x922c), 0x60 },
	{ CCI_REG8(0x922d), 0xc5 },
	{ CCI_REG8(0x922e), 0x60 },
	{ CCI_REG8(0x922f), 0xcb },
	{ CCI_REG8(0x9230), 0x60 },
	{ CCI_REG8(0x9231), 0xd1 },
	{ CCI_REG8(0x9232), 0x60 },
	{ CCI_REG8(0x9233), 0xd7 },
	{ CCI_REG8(0x9234), 0x60 },
	{ CCI_REG8(0x9235), 0xdd },
	{ CCI_REG8(0x9236), 0x60 },
	{ CCI_REG8(0x9237), 0xe3 },
	{ CCI_REG8(0x9238), 0x60 },
	{ CCI_REG8(0x9239), 0xe9 },
	{ CCI_REG8(0x923a), 0x60 },
	{ CCI_REG8(0x923b), 0xef },
	{ CCI_REG8(0x923c), 0x60 },
	{ CCI_REG8(0x923d), 0xf5 },
	{ CCI_REG8(0x923e), 0x60 },
	{ CCI_REG8(0x923f), 0xf9 },
	{ CCI_REG8(0x9240), 0x60 },
	{ CCI_REG8(0x9241), 0xfd },
	{ CCI_REG8(0x9242), 0x61 },
	{ CCI_REG8(0x9243), 0x01 },
	{ CCI_REG8(0x9244), 0x61 },
	{ CCI_REG8(0x9245), 0x05 },
	{ CCI_REG8(0x924a), 0x61 },
	{ CCI_REG8(0x924b), 0x6b },
	{ CCI_REG8(0x924c), 0x61 },
	{ CCI_REG8(0x924d), 0x7f },
	{ CCI_REG8(0x924e), 0x61 },
	{ CCI_REG8(0x924f), 0x92 },
	{ CCI_REG8(0x9250), 0x61 },
	{ CCI_REG8(0x9251), 0x9c },
	{ CCI_REG8(0x9252), 0x61 },
	{ CCI_REG8(0x9253), 0xab },
	{ CCI_REG8(0x9254), 0x61 },
	{ CCI_REG8(0x9255), 0xc4 },
	{ CCI_REG8(0x9256), 0x61 },
	{ CCI_REG8(0x9257), 0xce },
	{ CCI_REG8(0x9810), 0x14 },
	{ CCI_REG8(0x9814), 0x14 },
	{ CCI_REG8(0xc449), 0x04 },
	{ CCI_REG8(0xc44a), 0x01 },
	{ CCI_REG8(0xe286), 0x31 },
	{ CCI_REG8(0xe2a6), 0x32 },
	{ CCI_REG8(0xe2c6), 0x33 },
};

/* 4000x3000, 2x2 binned, 4 lanes */
static const struct cci_reg_sequence imx582_mode_4000x3000_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x1e },
	{ CCI_REG8(0x0343), 0xc0 },
	{ CCI_REG8(0x0340), 0x0b },
	{ CCI_REG8(0x0341), 0xe8 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x1f },
	{ CCI_REG8(0x0349), 0x3f },
	{ CCI_REG8(0x034a), 0x17 },
	{ CCI_REG8(0x034b), 0x6f },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3246), 0x81 },
	{ CCI_REG8(0x3247), 0x81 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0xa0 },
	{ CCI_REG8(0x040e), 0x0b },
	{ CCI_REG8(0x040f), 0xb8 },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xa0 },
	{ CCI_REG8(0x034e), 0x0b },
	{ CCI_REG8(0x034f), 0xb8 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x2c },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x0c },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x030f), 0x3b },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 },
	{ CCI_REG8(0x3621), 0x00 },
	{ CCI_REG8(0x380c), 0x80 },
	{ CCI_REG8(0x3c13), 0x00 },
	{ CCI_REG8(0x3c14), 0x28 },
	{ CCI_REG8(0x3c15), 0x28 },
	{ CCI_REG8(0x3c16), 0x32 },
	{ CCI_REG8(0x3c17), 0x46 },
	{ CCI_REG8(0x3c18), 0x67 },
	{ CCI_REG8(0x3c19), 0x8f },
	{ CCI_REG8(0x3c1a), 0x8f },
	{ CCI_REG8(0x3c1b), 0x99 },
	{ CCI_REG8(0x3c1c), 0xad },
	{ CCI_REG8(0x3c1d), 0xce },
	{ CCI_REG8(0x3c1e), 0x8f },
	{ CCI_REG8(0x3c1f), 0x8f },
	{ CCI_REG8(0x3c20), 0x99 },
	{ CCI_REG8(0x3c21), 0xad },
	{ CCI_REG8(0x3c22), 0xce },
	{ CCI_REG8(0x3c25), 0x22 },
	{ CCI_REG8(0x3c26), 0x23 },
	{ CCI_REG8(0x3c27), 0xe6 },
	{ CCI_REG8(0x3c28), 0xe6 },
	{ CCI_REG8(0x3c29), 0x08 },
	{ CCI_REG8(0x3c2a), 0x0f },
	{ CCI_REG8(0x3c2b), 0x14 },
	{ CCI_REG8(0x3f0c), 0x01 },
	{ CCI_REG8(0x3f14), 0x00 },
	{ CCI_REG8(0x3f80), 0x00 },
	{ CCI_REG8(0x3f81), 0x00 },
	{ CCI_REG8(0x3f82), 0x00 },
	{ CCI_REG8(0x3f83), 0x00 },
	{ CCI_REG8(0x3f8c), 0x07 },
	{ CCI_REG8(0x3f8d), 0xd0 },
	{ CCI_REG8(0x3ff4), 0x00 },
	{ CCI_REG8(0x3ff5), 0x00 },
	{ CCI_REG8(0x3ffc), 0x04 },
	{ CCI_REG8(0x3ffd), 0xb0 },
	{ CCI_REG8(0x0202), 0x0b },
	{ CCI_REG8(0x0203), 0xb8 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3fe0), 0x01 },
	{ CCI_REG8(0x3fe1), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x70 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x3fe2), 0x00 },
	{ CCI_REG8(0x3fe3), 0x70 },
	{ CCI_REG8(0x3fe4), 0x01 },
	{ CCI_REG8(0x3fe5), 0x00 },
	{ CCI_REG8(0x3e20), 0x02 },
	{ CCI_REG8(0x3e3b), 0x01 },
	{ CCI_REG8(0x4034), 0x01 },
	{ CCI_REG8(0x4035), 0xf0 },
};

/* 1920x1080, 4x4 binned and cropped, 4 lanes */
static const struct cci_reg_sequence imx582_mode_1920x1080_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x0b },
	{ CCI_REG8(0x0343), 0xe0 },
	{ CCI_REG8(0x0340), 0x04 },
	{ CCI_REG8(0x0341), 0x7e },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x03 },
	{ CCI_REG8(0x0347), 0x40 },
	{ CCI_REG8(0x0348), 0x1f },
	{ CCI_REG8(0x0349), 0x3f },
	{ CCI_REG8(0x034a), 0x14 },
	{ CCI_REG8(0x034b), 0x1f },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x44 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3246), 0x89 },
	{ CCI_REG8(0x3247), 0x89 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x08 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0x38 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0x38 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x4f },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x0c },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x030f), 0xcc },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 },
	{ CCI_REG8(0x3621), 0x00 },
	{ CCI_REG8(0x380c), 0x80 },
	{ CCI_REG8(0x3c13), 0x00 },
	{ CCI_REG8(0x3c14), 0x28 },
	{ CCI_REG8(0x3c15), 0x28 },
	{ CCI_REG8(0x3c16), 0x32 },
	{ CCI_REG8(0x3c17), 0x46 },
	{ CCI_REG8(0x3c18), 0x67 },
	{ CCI_REG8(0x3c19), 0x8f },
	{ CCI_REG8(0x3c1a), 0x8f },
	{ CCI_REG8(0x3c1b), 0x99 },
	{ CCI_REG8(0x3c1c), 0xad },
	{ CCI_REG8(0x3c1d), 0xce },
	{ CCI_REG8(0x3c1e), 0x8f },
	{ CCI_REG8(0x3c1f), 0x8f },
	{ CCI_REG8(0x3c20), 0x99 },
	{ CCI_REG8(0x3c21), 0xad },
	{ CCI_REG8(0x3c22), 0xce },
	{ CCI_REG8(0x3c25), 0x22 },
	{ CCI_REG8(0x3c26), 0x23 },
	{ CCI_REG8(0x3c27), 0xe6 },
	{ CCI_REG8(0x3c28), 0xe6 },
	{ CCI_REG8(0x3c29), 0x08 },
	{ CCI_REG8(0x3c2a), 0x0f },
	{ CCI_REG8(0x3c2b), 0x14 },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x00 },
	{ CCI_REG8(0x3f80), 0x00 },
	{ CCI_REG8(0x3f81), 0x00 },
	{ CCI_REG8(0x3f82), 0x00 },
	{ CCI_REG8(0x3f83), 0x00 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ff4), 0x00 },
	{ CCI_REG8(0x3ff5), 0x4c },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x00 },
	{ CCI_REG8(0x0202), 0x04 },
	{ CCI_REG8(0x0203), 0x4e },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3fe0), 0x01 },
	{ CCI_REG8(0x3fe1), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x70 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x3fe2), 0x00 },
	{ CCI_REG8(0x3fe3), 0x70 },
	{ CCI_REG8(0x3fe4), 0x01 },
	{ CCI_REG8(0x3fe5), 0x00 },
	{ CCI_REG8(0x3e20), 0x01 },
	{ CCI_REG8(0x3e3b), 0x00 },
	{ CCI_REG8(0x4034), 0x01 },
	{ CCI_REG8(0x4035), 0xf0 },
};

/*
 * 1984x1488, 4x4 binned, the whole array: the 1080p mode with every row
 * read (Y 0-5999), 1488 of the 1500 binned rows kept (digital crop, 6 off
 * the top) and a frame of 1570 lines (67 fps).  A fast 4:3 viewfinder that
 * shows all of a 4000x3000 photo.
 */
static const struct cci_reg_sequence imx582_mode_1984x1488_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x0b },
	{ CCI_REG8(0x0343), 0xe0 },
	{ CCI_REG8(0x0340), 0x06 },
	{ CCI_REG8(0x0341), 0x22 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x1f },
	{ CCI_REG8(0x0349), 0x3f },
	{ CCI_REG8(0x034a), 0x17 },
	{ CCI_REG8(0x034b), 0x6f },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x44 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3246), 0x89 },
	{ CCI_REG8(0x3247), 0x89 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x08 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x06 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x05 },
	{ CCI_REG8(0x040f), 0xd0 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x05 },
	{ CCI_REG8(0x034f), 0xd0 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x4f },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x0c },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x030f), 0xcc },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 },
	{ CCI_REG8(0x3621), 0x00 },
	{ CCI_REG8(0x380c), 0x80 },
	{ CCI_REG8(0x3c13), 0x00 },
	{ CCI_REG8(0x3c14), 0x28 },
	{ CCI_REG8(0x3c15), 0x28 },
	{ CCI_REG8(0x3c16), 0x32 },
	{ CCI_REG8(0x3c17), 0x46 },
	{ CCI_REG8(0x3c18), 0x67 },
	{ CCI_REG8(0x3c19), 0x8f },
	{ CCI_REG8(0x3c1a), 0x8f },
	{ CCI_REG8(0x3c1b), 0x99 },
	{ CCI_REG8(0x3c1c), 0xad },
	{ CCI_REG8(0x3c1d), 0xce },
	{ CCI_REG8(0x3c1e), 0x8f },
	{ CCI_REG8(0x3c1f), 0x8f },
	{ CCI_REG8(0x3c20), 0x99 },
	{ CCI_REG8(0x3c21), 0xad },
	{ CCI_REG8(0x3c22), 0xce },
	{ CCI_REG8(0x3c25), 0x22 },
	{ CCI_REG8(0x3c26), 0x23 },
	{ CCI_REG8(0x3c27), 0xe6 },
	{ CCI_REG8(0x3c28), 0xe6 },
	{ CCI_REG8(0x3c29), 0x08 },
	{ CCI_REG8(0x3c2a), 0x0f },
	{ CCI_REG8(0x3c2b), 0x14 },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x00 },
	{ CCI_REG8(0x3f80), 0x00 },
	{ CCI_REG8(0x3f81), 0x00 },
	{ CCI_REG8(0x3f82), 0x00 },
	{ CCI_REG8(0x3f83), 0x00 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ff4), 0x00 },
	{ CCI_REG8(0x3ff5), 0x4c },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x00 },
	{ CCI_REG8(0x0202), 0x04 },
	{ CCI_REG8(0x0203), 0x4e },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3fe0), 0x01 },
	{ CCI_REG8(0x3fe1), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x70 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x3fe2), 0x00 },
	{ CCI_REG8(0x3fe3), 0x70 },
	{ CCI_REG8(0x3fe4), 0x01 },
	{ CCI_REG8(0x3fe5), 0x00 },
	{ CCI_REG8(0x3e20), 0x01 },
	{ CCI_REG8(0x3e3b), 0x00 },
	{ CCI_REG8(0x4034), 0x01 },
	{ CCI_REG8(0x4035), 0xf0 },
};

/*
 * pixel_rate is the CSI-2 output rate, link frequency * 2 * 4 lanes / 10 bits,
 * as V4L2 defines it; CAMSS sizes its VFE and CSID clocks from it. hts is the
 * line length in units of that rate, so hts / pixel_rate gives the sensor's
 * real line time (7872 / 576 MHz and 3040 / 321.6 MHz in the sensor's internal
 * clock) and the frame rates stay as they were. The line length registers in
 * the mode tables are not affected.
 */
static const struct imx582_mode imx582_modes[] = {
	{
		.width = 4000,
		.height = 3000,
		.hts = 4994,
		.vts_def = 3048,
		.pixel_rate = 365440000,
		.link_freq_idx = 0,
		.crop = { .left = 0, .top = 0, .width = 8000, .height = 6000 },
		.reg_list = { .num_of_regs = ARRAY_SIZE(imx582_mode_4000x3000_regs), .regs = imx582_mode_4000x3000_regs },
	},
	{
		.width = 1984,
		.height = 1488,
		.hts = 2166,
		.vts_def = 1570,
		.pixel_rate = 229120000,
		.link_freq_idx = 1,
		.crop = { .left = 32, .top = 24, .width = 7936, .height = 5952 },
		.reg_list = { .num_of_regs = ARRAY_SIZE(imx582_mode_1984x1488_regs), .regs = imx582_mode_1984x1488_regs },
	},
	{
		.width = 1984,
		.height = 1080,
		.hts = 2166,
		.vts_def = 1150,
		.pixel_rate = 229120000,
		.link_freq_idx = 1,
		.crop = { .left = 32, .top = 832, .width = 7936, .height = 4320 },
		.reg_list = { .num_of_regs = ARRAY_SIZE(imx582_mode_1920x1080_regs), .regs = imx582_mode_1920x1080_regs },
	},
};

struct imx582 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct clk *xclk;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx582_supply_name)];
	struct gpio_desc *reset_gpio;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;

	struct regmap *regmap;
	const struct imx582_mode *cur_mode;
};

static inline struct imx582 *to_imx582(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx582, sd);
}

static int imx582_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx582 *s = to_imx582(sd);
	int i, ret;

	/* IO first, then analogue, then digital (matches the vendor sequence) */
	for (i = 0; i < ARRAY_SIZE(imx582_supply_name); i++) {
		ret = regulator_enable(s->supplies[i].consumer);
		if (ret) {
			dev_err(dev, "failed to enable %s: %d\n",
				imx582_supply_name[i], ret);
			goto err_regs;
		}
		usleep_range(1000, 2000);
	}

	ret = clk_prepare_enable(s->xclk);
	if (ret) {
		dev_err(dev, "clk prepare enable failed\n");
		goto err_regs;
	}

	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(s->reset_gpio, 0);
	msleep(20);

	return 0;

err_regs:
	while (--i >= 0)
		regulator_disable(s->supplies[i].consumer);
	return ret;
}

static int imx582_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx582 *s = to_imx582(sd);
	int i;

	gpiod_set_value_cansleep(s->reset_gpio, 1);
	clk_disable_unprepare(s->xclk);
	for (i = ARRAY_SIZE(imx582_supply_name) - 1; i >= 0; i--)
		regulator_disable(s->supplies[i].consumer);

	return 0;
}

static int imx582_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;

	return 0;
}

static int imx582_enum_frame_size(struct v4l2_subdev *subdev,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;

	if (fse->index >= ARRAY_SIZE(imx582_modes))
		return -EINVAL;

	fse->min_width = imx582_modes[fse->index].width;
	fse->max_width = imx582_modes[fse->index].width;
	fse->min_height = imx582_modes[fse->index].height;
	fse->max_height = imx582_modes[fse->index].height;

	return 0;
}

static int imx582_update_cur_mode_controls(struct imx582 *s,
					   const struct imx582_mode *mode)
{
	s64 exposure_max, h_blank;
	int ret;

	ret = __v4l2_ctrl_s_ctrl(s->link_freq, mode->link_freq_idx);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(s->pixel_rate, mode->pixel_rate,
				       mode->pixel_rate, 1, mode->pixel_rate);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(s->vblank,
				       mode->vts_def - mode->height,
				       IMX582_VTS_MAX - mode->height, 1,
				       mode->vts_def - mode->height);
	if (ret)
		return ret;

	h_blank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(s->hblank, h_blank, h_blank, 1, h_blank);
	if (ret)
		return ret;

	exposure_max = mode->vts_def - IMX582_EXP_MARGIN;
	return __v4l2_ctrl_modify_range(s->exposure, IMX582_EXP_MIN,
					exposure_max, IMX582_EXP_STEP,
					exposure_max);
}

static void imx582_update_pad_format(const struct imx582_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(fmt->colorspace);
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx582_set_format(struct v4l2_subdev *sd,
			     const struct v4l2_subdev_client_info *ci,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_format *fmt)
{
	struct imx582 *s = to_imx582(sd);
	struct v4l2_mbus_framefmt *mbus_fmt;
	struct v4l2_rect *crop;
	const struct imx582_mode *mode;

	mode = v4l2_find_nearest_size(imx582_modes, ARRAY_SIZE(imx582_modes),
				      width, height, fmt->format.width,
				      fmt->format.height);

	crop = v4l2_subdev_state_get_crop(state, 0);
	*crop = mode->crop;

	imx582_update_pad_format(mode, &fmt->format);
	mbus_fmt = v4l2_subdev_state_get_format(state, 0);
	*mbus_fmt = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	s->cur_mode = mode;
	imx582_update_cur_mode_controls(s, mode);

	return 0;
}

static int imx582_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		break;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = IMX582_NATIVE_WIDTH;
		sel->r.height = IMX582_NATIVE_HEIGHT;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int imx582_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.code = MEDIA_BUS_FMT_SRGGB10_1X10,
			.width = imx582_modes[0].width,
			.height = imx582_modes[0].height,
		},
	};

	imx582_set_format(sd, NULL, state, &fmt);

	return 0;
}

static int imx582_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx582 *s = container_of(ctrl->handler, struct imx582, ctrls);
	struct v4l2_subdev_state *state;
	const struct v4l2_mbus_framefmt *format;
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&s->sd);
	format = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exposure_max = format->height + ctrl->val - IMX582_EXP_MARGIN;

		__v4l2_ctrl_modify_range(s->exposure, s->exposure->minimum,
					 exposure_max, s->exposure->step,
					 exposure_max);
	}

	/* Controls are only written to the sensor while it is powered. */
	if (!pm_runtime_get_if_active(s->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s->regmap, IMX582_EXP_REG, ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s->regmap, IMX582_AGAIN_REG, ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s->regmap, IMX582_FRAME_LENGTH_REG,
				s->cur_mode->height + ctrl->val, NULL);
		break;
	default:
		break;
	}

	pm_runtime_put(s->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx582_ctrl_ops = {
	.s_ctrl = imx582_set_ctrl,
};

static int imx582_start_streaming(struct imx582 *s)
{
	const struct imx582_reg_list *reg_list = &s->cur_mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(s->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(s->regmap, imx582_global_regs,
				  ARRAY_SIZE(imx582_global_regs), NULL);
	if (ret)
		goto err_rpm_put;

	ret = cci_multi_reg_write(s->regmap, reg_list->regs,
				  reg_list->num_of_regs, NULL);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	if (ret < 0) {
		dev_err(s->dev, "could not sync v4l2 controls\n");
		goto err_rpm_put;
	}

	ret = cci_write(s->regmap, IMX582_STREAMING_REG, 1, NULL);
	if (ret < 0) {
		dev_err(s->dev, "write STREAMING_REG failed: %d\n", ret);
		goto err_rpm_put;
	}

	return 0;

err_rpm_put:
	pm_runtime_put(s->dev);
	return ret;
}

static int imx582_stop_streaming(struct imx582 *s)
{
	int ret;

	ret = cci_write(s->regmap, IMX582_STREAMING_REG, 0, NULL);
	if (ret < 0)
		dev_err(s->dev, "could not send stop streaming %d\n", ret);

	pm_runtime_put(s->dev);
	return ret;
}

static int imx582_s_stream(struct v4l2_subdev *subdev, int enable)
{
	struct imx582 *s = to_imx582(subdev);
	struct v4l2_subdev_state *state;
	int ret;

	state = v4l2_subdev_lock_and_get_active_state(subdev);

	if (enable)
		ret = imx582_start_streaming(s);
	else
		ret = imx582_stop_streaming(s);

	v4l2_subdev_unlock_state(state);

	return ret;
}

static const struct v4l2_subdev_video_ops imx582_video_ops = {
	.s_stream = imx582_s_stream,
};

static const struct v4l2_subdev_pad_ops imx582_subdev_pad_ops = {
	.enum_mbus_code = imx582_enum_mbus_code,
	.enum_frame_size = imx582_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx582_set_format,
	.get_selection = imx582_get_selection,
};

static const struct v4l2_subdev_ops imx582_subdev_ops = {
	.video = &imx582_video_ops,
	.pad = &imx582_subdev_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx582_internal_ops = {
	.init_state = imx582_init_state,
};

static int imx582_parse_fwnode(struct imx582 *s)
{
	struct fwnode_handle *endpoint;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long bitmap;
	struct device *dev = s->dev;
	int ret;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), 0, 0,
						   FWNODE_GRAPH_ENDPOINT_NEXT);
	if (!endpoint)
		return dev_err_probe(dev, -EINVAL, "endpoint node not found\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &bus_cfg);
	if (ret) {
		dev_err(dev, "parsing endpoint node failed\n");
		goto done;
	}

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 4) {
		ret = dev_err_probe(dev, -EINVAL, "only 4 data lanes supported\n");
		goto free;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       imx582_link_freq_menu_items,
				       ARRAY_SIZE(imx582_link_freq_menu_items),
				       &bitmap);
free:
	v4l2_fwnode_endpoint_free(&bus_cfg);
done:
	fwnode_handle_put(endpoint);
	return ret;
}

static int imx582_init_controls(struct imx582 *s)
{
	struct i2c_client *client = v4l2_get_subdevdata(&s->sd);
	const struct imx582_mode *mode = &imx582_modes[0];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &s->ctrls;
	s64 exposure_max, h_blank;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 8);
	if (ret)
		return ret;

	s->link_freq = v4l2_ctrl_new_int_menu(hdl, &imx582_ctrl_ops,
					      V4L2_CID_LINK_FREQ,
					      ARRAY_SIZE(imx582_link_freq_menu_items) - 1,
					      0, imx582_link_freq_menu_items);
	if (s->link_freq)
		s->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s->pixel_rate = v4l2_ctrl_new_std(hdl, &imx582_ctrl_ops,
					  V4L2_CID_PIXEL_RATE, mode->pixel_rate,
					  mode->pixel_rate, 1, mode->pixel_rate);
	if (s->pixel_rate)
		s->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s->vblank = v4l2_ctrl_new_std(hdl, &imx582_ctrl_ops, V4L2_CID_VBLANK,
				      mode->vts_def - mode->height,
				      IMX582_VTS_MAX - mode->height, 1,
				      mode->vts_def - mode->height);

	h_blank = mode->hts - mode->width;
	s->hblank = v4l2_ctrl_new_std(hdl, &imx582_ctrl_ops, V4L2_CID_HBLANK,
				      h_blank, h_blank, 1, h_blank);
	if (s->hblank)
		s->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &imx582_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX582_AGAIN_MIN, IMX582_AGAIN_MAX, IMX582_AGAIN_STEP,
			  IMX582_AGAIN_MIN);

	exposure_max = mode->vts_def - IMX582_EXP_MARGIN;
	s->exposure = v4l2_ctrl_new_std(hdl, &imx582_ctrl_ops, V4L2_CID_EXPOSURE,
					IMX582_EXP_MIN, exposure_max,
					IMX582_EXP_STEP, exposure_max);

	ret = v4l2_fwnode_device_parse(&client->dev, &props);
	if (ret)
		goto error_ctrls;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &imx582_ctrl_ops, &props);
	if (ret)
		goto error_ctrls;

	if (hdl->error) {
		ret = hdl->error;
		goto error_ctrls;
	}

	s->sd.ctrl_handler = hdl;

	return 0;

error_ctrls:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int imx582_identify_module(struct imx582 *s)
{
	u64 val;
	int ret;

	/*
	 * The first access after power-up times out now and then (CCI queue
	 * timeout, -110): the sensor shares vio (L7P) and its other supplies
	 * with the other camera parts on the PM8008 and is not always ready
	 * when they all power up together at boot. Retry a few times.
	 */
	for (int i = 0; i < 3; i++) {
		ret = cci_read(s->regmap, IMX582_REG_CHIP_ID, &val, NULL);
		if (!ret)
			break;
		msleep(10);
	}
	if (ret) {
		dev_err(s->dev, "failed to read chip id\n");
		return ret;
	}

	if (val != IMX582_CHIP_ID) {
		dev_err(s->dev, "chip id mismatch: 0x%x != 0x%llx\n",
			IMX582_CHIP_ID, val);
		return -ENXIO;
	}

	return 0;
}

static int imx582_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx582 *s;
	int i, ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	s->dev = dev;

	ret = imx582_parse_fwnode(s);
	if (ret)
		return ret;

	s->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s->regmap))
		return dev_err_probe(dev, PTR_ERR(s->regmap), "failed to init CCI\n");

	s->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						  IMX582_DEFAULT_CLK_FREQ);
	if (IS_ERR(s->xclk))
		return dev_err_probe(dev, PTR_ERR(s->xclk), "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(imx582_supply_name); i++)
		s->supplies[i].supply = imx582_supply_name[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(imx582_supply_name),
				      s->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	s->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s->reset_gpio), "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&s->sd, client, &imx582_subdev_ops);
	s->sd.internal_ops = &imx582_internal_ops;
	s->cur_mode = &imx582_modes[0];

	ret = imx582_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = imx582_identify_module(s);
	if (ret)
		goto err_power_off;

	ret = imx582_init_controls(s);
	if (ret) {
		dev_err(dev, "failed to init controls: %d\n", ret);
		goto err_power_off;
	}

	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	s->sd.dev = dev;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret < 0) {
		dev_err(dev, "could not register media entity\n");
		goto err_ctrl_free;
	}

	s->sd.state_lock = s->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&s->sd);
	if (ret < 0) {
		dev_err(dev, "v4l2 subdev init error: %d\n", ret);
		goto err_media_cleanup;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (ret < 0) {
		dev_err(dev, "could not register v4l2 device\n");
		goto err_rpm;
	}

	dev_info(dev, "Sony IMX582 registered\n");

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&s->sd);
err_media_cleanup:
	media_entity_cleanup(&s->sd.entity);
err_ctrl_free:
	v4l2_ctrl_handler_free(s->sd.ctrl_handler);
err_power_off:
	imx582_power_off(dev);

	return ret;
}

static void imx582_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx582 *s = to_imx582(sd);

	v4l2_async_unregister_subdev(&s->sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&s->sd.entity);
	v4l2_ctrl_handler_free(&s->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx582_power_off(s->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id imx582_of_match[] = {
	{ .compatible = "sony,imx582" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx582_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(imx582_pm_ops, imx582_power_off,
				 imx582_power_on, NULL);

static struct i2c_driver imx582_i2c_driver = {
	.driver = {
		.of_match_table = imx582_of_match,
		.pm = pm_ptr(&imx582_pm_ops),
		.name = "imx582",
	},
	.probe = imx582_probe,
	.remove = imx582_remove,
};
module_i2c_driver(imx582_i2c_driver);

MODULE_DESCRIPTION("Sony IMX582 camera sensor driver");
MODULE_LICENSE("GPL");
