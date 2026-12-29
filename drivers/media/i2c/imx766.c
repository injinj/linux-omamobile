// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony IMX766 image sensor driver
 *
 * 50 MP quad Bayer sensor, driven here in its binned modes: 4096x2304 and
 * 1920x1080 RAW10 over 3 C-PHY trios. The register tables come from the
 * Solana Saga rear main camera module (LuxVisions) CamX configuration, at a
 * 19.2 MHz INCK.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "imx766-regs.h"

#define IMX766_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX766_CHIP_ID			0x0766
#define IMX766_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX766_MODE_STANDBY		0x00
#define IMX766_MODE_STREAMING		0x01
#define IMX766_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX766_REG_HOLD			CCI_REG8(0x0104)
#define IMX766_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX766_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX766_REG_DIGITAL_GAIN		CCI_REG16(0x020e)
#define IMX766_REG_FLL			CCI_REG16(0x0340)
#define IMX766_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define IMX766_IDENTIFY_TRIES		3
#define IMX766_INCLK_RATE		(19200 * HZ_PER_KHZ)
#define IMX766_NATIVE_WIDTH		8192
#define IMX766_NATIVE_HEIGHT		6144

#define IMX766_EXPOSURE_MIN		1
#define IMX766_EXPOSURE_MARGIN		48
#define IMX766_FLL_MAX			0xffff
#define IMX766_AGAIN_MIN		0
#define IMX766_AGAIN_MAX		960	/* 16x: gain = 1024 / (1024 - code) */
#define IMX766_DGAIN_MIN		0x0100
#define IMX766_DGAIN_MAX		0x0fff
#define IMX766_DGAIN_DEFAULT		0x0100

static const char * const imx766_supply_names[] = {
	"vio",	/* 1.8 V interface */
	"vana",	/* 2.8 V analog */
	"vdig",	/* 1.1 V digital core */
	"vaux",	/* 1.8 V, stock cam_v_custom1; the pixel array saturates without it */
};

/*
 * C-PHY: CAMSS takes link_freq as half the symbol rate. The symbol rate is
 * the OP PLL output (INCK / prepllck_op * pll_mpy_op / opsys_div) / 1.25.
 */
static const s64 imx766_link_freqs[] = {
	654080000,	/* 4096x2304: 19.2 / 3 * 511 / 2 / 2.5 */
	701440000,	/* 1920x1080: 19.2 / 3 * 274 / 1 / 2.5 */
};

struct imx766_mode {
	u32 width;
	u32 height;
	struct v4l2_rect crop;
	u32 llp;
	u32 fll;
	u64 pixel_rate;
	unsigned int link_freq_index;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

static const struct imx766_mode imx766_modes[] = {
	{
		/* CamX mode 3, 2x2 binned, 60 fps */
		.width = 4096, .height = 2304,
		.crop = { 0, 768, 8192, 4608 },
		.llp = 9216, .fll = 2404,
		/* VT PLL: 19.2 / 4 * 277 */
		.pixel_rate = 1329600000,
		.link_freq_index = 0,
		.regs = imx766_mode0_regs,
		.num_regs = ARRAY_SIZE(imx766_mode0_regs),
	}, {
		/* CamX mode 7, 4x4 binned, 240 fps */
		.width = 1920, .height = 1080,
		.crop = { 256, 912, 7680, 4320 },
		.llp = 5568, .fll = 1164,
		/* 19.2 / 4 * 325 */
		.pixel_rate = 1560000000,
		.link_freq_index = 1,
		.regs = imx766_mode1_regs,
		.num_regs = ARRAY_SIZE(imx766_mode1_regs),
	},
};

static const char * const imx766_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Colour Bars",
	"Fade to Grey Colour Bars",
	"PN9",
};

struct imx766 {
	struct device *dev;
	struct regmap *cci;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct clk *clk;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx766_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct imx766_mode *mode;
	unsigned long link_freq_bitmap;
};

static inline struct imx766 *to_imx766(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx766, sd);
}

static int imx766_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx766 *imx = container_of(ctrl->handler, struct imx766, ctrls);
	const struct imx766_mode *mode = imx->mode;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int max = mode->height + ctrl->val - IMX766_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(imx->exposure, IMX766_EXPOSURE_MIN,
					 max, 1, min(imx->exposure->val, max));
	}

	if (!pm_runtime_get_if_in_use(imx->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(imx->cci, IMX766_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(imx->cci, IMX766_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(imx->cci, IMX766_REG_DIGITAL_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(imx->cci, IMX766_REG_FLL, mode->height + ctrl->val,
			  &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(imx->cci, IMX766_REG_TEST_PATTERN, ctrl->val, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(imx->dev);
	return ret;
}

static const struct v4l2_ctrl_ops imx766_ctrl_ops = {
	.s_ctrl = imx766_set_ctrl,
};

static void imx766_update_mode_ctrls(struct imx766 *imx)
{
	const struct imx766_mode *mode = imx->mode;
	u32 hblank = mode->llp - mode->width;
	u32 vblank = mode->fll - mode->height;

	__v4l2_ctrl_s_ctrl(imx->link_freq, mode->link_freq_index);
	__v4l2_ctrl_modify_range(imx->pixel_rate, mode->pixel_rate,
				 mode->pixel_rate, 1, mode->pixel_rate);
	__v4l2_ctrl_modify_range(imx->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(imx->vblank, vblank,
				 IMX766_FLL_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(imx->vblank, vblank);
}

static int imx766_init_ctrls(struct imx766 *imx)
{
	const struct imx766_mode *mode = imx->mode;
	struct v4l2_ctrl_handler *hdl = &imx->ctrls;
	struct v4l2_fwnode_device_properties props;
	u32 hblank = mode->llp - mode->width;
	u32 vblank = mode->fll - mode->height;
	int ret;

	ret = v4l2_fwnode_device_parse(imx->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 12);

	imx->link_freq = v4l2_ctrl_new_int_menu(hdl, &imx766_ctrl_ops,
						V4L2_CID_LINK_FREQ,
						ARRAY_SIZE(imx766_link_freqs) - 1,
						mode->link_freq_index,
						imx766_link_freqs);
	if (imx->link_freq)
		imx->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx->pixel_rate = v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops,
					    V4L2_CID_PIXEL_RATE,
					    mode->pixel_rate, mode->pixel_rate,
					    1, mode->pixel_rate);

	imx->hblank = v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops, V4L2_CID_HBLANK,
					hblank, hblank, 1, hblank);
	if (imx->hblank)
		imx->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx->vblank = v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops, V4L2_CID_VBLANK,
					vblank, IMX766_FLL_MAX - mode->height,
					1, vblank);

	imx->exposure = v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops,
					  V4L2_CID_EXPOSURE,
					  IMX766_EXPOSURE_MIN,
					  mode->fll - IMX766_EXPOSURE_MARGIN, 1,
					  mode->fll - IMX766_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX766_AGAIN_MIN, IMX766_AGAIN_MAX, 1,
			  IMX766_AGAIN_MIN);

	v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX766_DGAIN_MIN, IMX766_DGAIN_MAX, 1,
			  IMX766_DGAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &imx766_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx766_test_pattern_menu) - 1,
				     0, 0, imx766_test_pattern_menu);

	v4l2_ctrl_new_fwnode_properties(hdl, &imx766_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	imx->sd.ctrl_handler = hdl;
	return 0;
}

static int imx766_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx766 *imx = to_imx766(sd);
	const struct imx766_mode *mode = imx->mode;
	int ret;

	ret = pm_runtime_resume_and_get(imx->dev);
	if (ret)
		return ret;

	ret = cci_multi_reg_write(imx->cci, imx766_init_regs,
				  ARRAY_SIZE(imx766_init_regs), NULL);
	if (!ret)
		ret = cci_multi_reg_write(imx->cci, mode->regs, mode->num_regs,
					  NULL);
	if (ret) {
		dev_err(imx->dev, "failed to write the mode tables: %d\n", ret);
		goto err;
	}

	ret = __v4l2_ctrl_handler_setup(&imx->ctrls);
	if (ret)
		goto err;

	ret = cci_write(imx->cci, IMX766_REG_MODE_SELECT,
			IMX766_MODE_STREAMING, NULL);
	if (ret)
		goto err;

	return 0;

err:
	pm_runtime_put_autosuspend(imx->dev);
	return ret;
}

static int imx766_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx766 *imx = to_imx766(sd);
	int ret;

	ret = cci_write(imx->cci, IMX766_REG_MODE_SELECT, IMX766_MODE_STANDBY,
			NULL);
	pm_runtime_put_autosuspend(imx->dev);
	return ret;
}

static void imx766_fill_fmt(const struct imx766_mode *mode,
			    struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx766_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	return 0;
}

static int imx766_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(imx766_modes) ||
	    fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;
	fse->min_width = fse->max_width = imx766_modes[fse->index].width;
	fse->min_height = fse->max_height = imx766_modes[fse->index].height;
	return 0;
}

static int imx766_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct imx766 *imx = to_imx766(sd);
	const struct imx766_mode *mode;

	mode = v4l2_find_nearest_size(imx766_modes, ARRAY_SIZE(imx766_modes),
				      width, height, fmt->format.width,
				      fmt->format.height);
	imx766_fill_fmt(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		imx->mode = mode;
		imx766_update_mode_ctrls(imx);
	}
	return 0;
}

static int imx766_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX766_NATIVE_WIDTH;
		sel->r.height = IMX766_NATIVE_HEIGHT;
		return 0;
	}
	return -EINVAL;
}

static int imx766_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = imx766_modes[0].width,
			.height = imx766_modes[0].height,
		},
	};

	return imx766_set_fmt(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops imx766_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx766_pad_ops = {
	.enum_mbus_code = imx766_enum_mbus_code,
	.enum_frame_size = imx766_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx766_set_fmt,
	.get_selection = imx766_get_selection,
	.enable_streams = imx766_enable_streams,
	.disable_streams = imx766_disable_streams,
};

static const struct v4l2_subdev_ops imx766_subdev_ops = {
	.video = &imx766_video_ops,
	.pad = &imx766_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx766_internal_ops = {
	.init_state = imx766_init_state,
};

/* Stock order: vio, vana, vdig, MCLK, then reset released. */
static int imx766_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx766 *imx = to_imx766(sd);
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(imx->supplies); i++) {
		ret = regulator_enable(imx->supplies[i].consumer);
		if (ret)
			goto err_supplies;
		usleep_range(1000, 2000);
	}

	ret = clk_prepare_enable(imx->clk);
	if (ret)
		goto err_supplies;
	usleep_range(2000, 3000);

	gpiod_set_value_cansleep(imx->reset, 0);
	usleep_range(12000, 13000);
	return 0;

err_supplies:
	while (--i >= 0)
		regulator_disable(imx->supplies[i].consumer);
	return ret;
}

static int imx766_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx766 *imx = to_imx766(sd);

	gpiod_set_value_cansleep(imx->reset, 1);
	clk_disable_unprepare(imx->clk);
	regulator_bulk_disable(ARRAY_SIZE(imx->supplies), imx->supplies);
	return 0;
}

static int imx766_parse_endpoint(struct imx766 *imx)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_CPHY,
	};
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(imx->dev), NULL);
	if (!ep)
		return dev_err_probe(imx->dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(imx->dev, ret, "endpoint parse\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 3) {
		ret = dev_err_probe(imx->dev, -EINVAL, "need 3 C-PHY trios\n");
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(imx->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       imx766_link_freqs,
				       ARRAY_SIZE(imx766_link_freqs),
				       &imx->link_freq_bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

/*
 * On rare boots the sensor does not acknowledge the first chip ID read
 * after power-up; a power cycle brings it back. Power the sensor on and
 * retry I/O errors after a power cycle, but fail at once on a wrong ID.
 * The sensor is left powered on success and off on failure.
 */
static int imx766_identify(struct imx766 *imx)
{
	u64 id = 0;
	int ret, i;

	for (i = 0; i < IMX766_IDENTIFY_TRIES; i++) {
		if (i) {
			dev_warn(imx->dev,
				 "chip id read failed (%d), power cycling\n", ret);
			msleep(20);
		}
		ret = imx766_power_on(imx->dev);
		if (ret)
			return ret;
		ret = cci_read(imx->cci, IMX766_REG_CHIP_ID, &id, NULL);
		if (!ret)
			break;
		imx766_power_off(imx->dev);
	}
	if (ret)
		return dev_err_probe(imx->dev, ret, "chip id read\n");

	if (id != IMX766_CHIP_ID) {
		imx766_power_off(imx->dev);
		return dev_err_probe(imx->dev, -ENODEV,
				     "chip id 0x%llx, expected 0x%x\n", id,
				     IMX766_CHIP_ID);
	}

	if (i)
		dev_info(imx->dev, "chip id read after %d power cycle(s)\n", i);

	return 0;
}

static int imx766_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx766 *imx;
	unsigned int i;
	int ret;

	imx = devm_kzalloc(dev, sizeof(*imx), GFP_KERNEL);
	if (!imx)
		return -ENOMEM;
	imx->dev = dev;

	v4l2_i2c_subdev_init(&imx->sd, client, &imx766_subdev_ops);
	imx->sd.internal_ops = &imx766_internal_ops;

	imx->cci = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx->cci))
		return dev_err_probe(dev, PTR_ERR(imx->cci), "regmap\n");

	ret = imx766_parse_endpoint(imx);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(imx766_supply_names); i++)
		imx->supplies[i].supply = imx766_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(imx->supplies),
				      imx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");

	imx->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(imx->clk))
		return dev_err_probe(dev, PTR_ERR(imx->clk), "clock\n");
	ret = clk_set_rate(imx->clk, IMX766_INCLK_RATE);
	if (ret)
		return dev_err_probe(dev, ret, "set the 19.2 MHz clock\n");

	imx->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(imx->reset))
		return dev_err_probe(dev, PTR_ERR(imx->reset), "reset\n");

	ret = imx766_identify(imx);
	if (ret)
		return ret;

	imx->mode = &imx766_modes[0];
	ret = imx766_init_ctrls(imx);
	if (ret)
		goto err_power;

	imx->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&imx->sd.entity, 1, &imx->pad);
	if (ret)
		goto err_ctrls;

	imx->sd.state_lock = imx->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&imx->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&imx->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	dev_info(dev, "IMX766 (0x%04x) probed\n", IMX766_CHIP_ID);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&imx->sd);
err_entity:
	media_entity_cleanup(&imx->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&imx->ctrls);
err_power:
	imx766_power_off(dev);
	return ret;
}

static void imx766_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx766 *imx = to_imx766(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx->ctrls);

	pm_runtime_disable(imx->dev);
	if (!pm_runtime_status_suspended(imx->dev))
		imx766_power_off(imx->dev);
	pm_runtime_set_suspended(imx->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx766_pm_ops, imx766_power_off,
				 imx766_power_on, NULL);

static const struct of_device_id imx766_of_match[] = {
	{ .compatible = "sony,imx766" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx766_of_match);

static struct i2c_driver imx766_driver = {
	.driver = {
		.name = "imx766",
		.of_match_table = imx766_of_match,
		.pm = pm_ptr(&imx766_pm_ops),
	},
	.probe = imx766_probe,
	.remove = imx766_remove,
};
module_i2c_driver(imx766_driver);

MODULE_DESCRIPTION("Sony IMX766 image sensor driver");
MODULE_LICENSE("GPL");
