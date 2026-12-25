// SPDX-License-Identifier: GPL-2.0
/*
 * Dongwoon DW9784 lens focus driver
 *
 * The DW9784 drives the focus (open loop) and the optical image
 * stabilisation of a camera module from its own DSP, over a 16-bit
 * register I2C interface. Only the focus is driven here, with the
 * stabiliser left off. The start-up sequence is the stock CamX one of the
 * Solana Saga rear main camera module (registerParam, then the focus-only
 * oisfwinitSettings); the structure follows dw9785.c.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

#define DW9784_REG_CHIP_ID		CCI_REG16(0x7000)
#define DW9784_CHIP_ID			0x9784
#define DW9784_REG_FW_VERSION		CCI_REG16(0x7001)

#define DW9784_REG_OIS_CTRL		CCI_REG16(0x7010)
#define DW9784_REG_OIS_MODE		CCI_REG16(0x7011)
#define DW9784_REG_CTRL_MODE		CCI_REG16(0x7012)

/* Open-loop AF target, 11 bits; the stock module tuning parks it at 1023 */
#define DW9784_REG_AF_TARGET		CCI_REG16(0xd013)
#define DW9784_REG_DSP_CTRL		CCI_REG16(0xd001)
#define DW9784_REG_LOGIC_RESET		CCI_REG16(0xd002)
#define DW9784_REG_UNLOCK		CCI_REG16(0xebf1)
#define DW9784_UNLOCK			0x56fa

#define DW9784_FOCUS_MAX		2047
#define DW9784_FOCUS_DEFAULT		1023

/* Stock power-up order; they go down in reverse */
static const char * const dw9784_supply_names[] = {
	"vio",
	"vaf",
	"oisvdd",
};

#define DW9784_NUM_SUPPLIES	ARRAY_SIZE(dw9784_supply_names)

struct dw9784 {
	struct device *dev;
	struct regmap *regmap;
	struct regulator_bulk_data supplies[DW9784_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
};

#define to_dw9784(_sd)	container_of(_sd, struct dw9784, sd)

static void dw9784_power_off(struct dw9784 *dw9784)
{
	int i;

	for (i = DW9784_NUM_SUPPLIES - 1; i >= 0; i--)
		regulator_disable(dw9784->supplies[i].consumer);
}

static int dw9784_power_on(struct dw9784 *dw9784)
{
	int ret = 0;
	int i;

	for (i = 0; i < DW9784_NUM_SUPPLIES; i++) {
		ret = regulator_enable(dw9784->supplies[i].consumer);
		if (ret)
			goto err_disable;
	}
	fsleep(4000);

	/* registerParam */
	cci_write(dw9784->regmap, DW9784_REG_LOGIC_RESET, 1, &ret);
	fsleep(4000);
	cci_write(dw9784->regmap, DW9784_REG_DSP_CTRL, 1, &ret);
	fsleep(25000);
	cci_write(dw9784->regmap, DW9784_REG_UNLOCK, DW9784_UNLOCK, &ret);

	/* oisfwinitSettings, focus only: stabiliser off */
	cci_write(dw9784->regmap, DW9784_REG_CTRL_MODE, 1, &ret);
	fsleep(1000);
	cci_write(dw9784->regmap, DW9784_REG_OIS_MODE, 0, &ret);
	fsleep(30000);
	cci_write(dw9784->regmap, DW9784_REG_OIS_CTRL, 0x1000, &ret);
	fsleep(90000);
	if (ret) {
		dev_err(dw9784->dev, "failed to start: %d\n", ret);
		dw9784_power_off(dw9784);
	}

	return ret;

err_disable:
	while (--i >= 0)
		regulator_disable(dw9784->supplies[i].consumer);
	return ret;
}

static int dw9784_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct dw9784 *dw9784 = container_of(ctrl->handler, struct dw9784,
					     ctrls);
	int ret;

	/* Only apply changes to the controls if the device is powered up */
	if (!pm_runtime_get_if_in_use(dw9784->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_FOCUS_ABSOLUTE:
		ret = cci_write(dw9784->regmap, DW9784_REG_AF_TARGET, ctrl->val,
				NULL);
		break;
	default:
		ret = -EINVAL;
	}

	pm_runtime_put(dw9784->dev);

	return ret;
}

static const struct v4l2_ctrl_ops dw9784_ctrl_ops = {
	.s_ctrl = dw9784_set_ctrl,
};

static int dw9784_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	dw9784_power_off(to_dw9784(sd));

	return 0;
}

static int dw9784_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct dw9784 *dw9784 = to_dw9784(sd);
	int ret;

	ret = dw9784_power_on(dw9784);
	if (ret)
		return ret;

	ret = cci_write(dw9784->regmap, DW9784_REG_AF_TARGET,
			dw9784->focus->val, NULL);
	if (ret)
		dw9784_power_off(dw9784);

	return ret;
}

static int dw9784_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int dw9784_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops dw9784_internal_ops = {
	.open = dw9784_open,
	.close = dw9784_close,
};

static const struct v4l2_subdev_ops dw9784_ops = { };

static int dw9784_identify(struct dw9784 *dw9784)
{
	u64 id, version;
	int ret = 0;

	cci_read(dw9784->regmap, DW9784_REG_CHIP_ID, &id, &ret);
	cci_read(dw9784->regmap, DW9784_REG_FW_VERSION, &version, &ret);
	if (ret)
		return dev_err_probe(dw9784->dev, ret, "failed to read the chip ID\n");

	if (id != DW9784_CHIP_ID)
		return dev_err_probe(dw9784->dev, -ENODEV,
				     "unexpected chip ID 0x%04llx\n", id);

	dev_info(dw9784->dev, "DW9784, firmware 0x%04llx\n", version);

	return 0;
}

static int dw9784_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct dw9784 *dw9784;
	int ret;
	int i;

	dw9784 = devm_kzalloc(dev, sizeof(*dw9784), GFP_KERNEL);
	if (!dw9784)
		return -ENOMEM;

	dw9784->dev = dev;

	dw9784->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(dw9784->regmap))
		return PTR_ERR(dw9784->regmap);

	for (i = 0; i < DW9784_NUM_SUPPLIES; i++)
		dw9784->supplies[i].supply = dw9784_supply_names[i];

	ret = devm_regulator_bulk_get(dev, DW9784_NUM_SUPPLIES,
				      dw9784->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	v4l2_i2c_subdev_init(&dw9784->sd, client, &dw9784_ops);
	dw9784->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	dw9784->sd.internal_ops = &dw9784_internal_ops;

	v4l2_ctrl_handler_init(&dw9784->ctrls, 1);
	dw9784->focus = v4l2_ctrl_new_std(&dw9784->ctrls, &dw9784_ctrl_ops,
					  V4L2_CID_FOCUS_ABSOLUTE, 0,
					  DW9784_FOCUS_MAX, 1,
					  DW9784_FOCUS_DEFAULT);
	if (dw9784->ctrls.error) {
		ret = dw9784->ctrls.error;
		goto err_free_ctrls;
	}
	dw9784->sd.ctrl_handler = &dw9784->ctrls;

	ret = media_entity_pads_init(&dw9784->sd.entity, 0, NULL);
	if (ret)
		goto err_free_ctrls;

	dw9784->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = dw9784_power_on(dw9784);
	if (ret)
		goto err_cleanup_media;

	ret = dw9784_identify(dw9784);
	if (ret)
		goto err_power_off;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&dw9784->sd);
	if (ret)
		goto err_pm_runtime;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm_runtime:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power_off:
	dw9784_power_off(dw9784);
err_cleanup_media:
	media_entity_cleanup(&dw9784->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&dw9784->ctrls);

	return ret;
}

static void dw9784_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9784 *dw9784 = to_dw9784(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&dw9784->ctrls);
	media_entity_cleanup(&dw9784->sd.entity);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		dw9784_power_off(dw9784);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id dw9784_of_match[] = {
	{ .compatible = "dongwoon,dw9784" },
	{ }
};
MODULE_DEVICE_TABLE(of, dw9784_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(dw9784_pm_ops, dw9784_suspend, dw9784_resume,
				 NULL);

static struct i2c_driver dw9784_i2c_driver = {
	.driver = {
		.name = "dw9784",
		.pm = pm_ptr(&dw9784_pm_ops),
		.of_match_table = dw9784_of_match,
	},
	.probe = dw9784_probe,
	.remove = dw9784_remove,
};
module_i2c_driver(dw9784_i2c_driver);

MODULE_DESCRIPTION("Dongwoon DW9784 lens focus driver");
MODULE_LICENSE("GPL");
