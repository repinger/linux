// SPDX-License-Identifier: GPL-2.0-only
/*
 * it5571-fan.c - Fan monitoring and PWM control for ITE IT5571 EC laptops
 *
 * Accesses the ITE IT5571 Embedded Controller's internal PWM duty (DCR) and
 * tachometer registers through the Super I/O I2EC indirect window. Because
 * IT5571 is programmable firmware whose channel wiring, duty ceiling, and
 * tachometer clock vary per board, supported systems are matched via DMI and
 * described by struct it5571_fan_config.
 *
 * Boards whose EC firmware periodically overwrites DCR registers in automatic
 * mode set refresh_ms > 0 so manual mode refreshes active channels. Unloading
 * or suspending cancels refreshes and returns control to the EC.
 */

#include <linux/cleanup.h>
#include <linux/devm-helpers.h>
#include <linux/dmi.h>
#include <linux/err.h>
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/workqueue.h>

#define DRVNAME			"it5571_fan"
#define MAX_FANS		4

#define SIO_REG_CHIP_ID_HI	0x20
#define SIO_REG_CHIP_ID_LO	0x21
#define SIO_REG_I2EC_ADDR	0x2e
#define SIO_REG_I2EC_DATA	0x2f

#define IT5571_CHIP_ID		0x5571

#define I2EC_REG_ADDR_LO	0x10
#define I2EC_REG_ADDR_HI	0x11
#define I2EC_REG_DATA		0x12

#define PWM_MAX			255

struct it5571_fan_config {
	u16 sio_port;
	u8 fan_count;
	u16 dcr_reg[MAX_FANS];
	u16 tach_reg[MAX_FANS];
	u8 dcr_max;
	u32 tach_num;
	u16 refresh_ms;
};

struct it5571_fan_data {
	const struct it5571_fan_config *cfg;
	struct mutex lock; /* protects manual, pwm, pwm_valid */
	struct delayed_work refresh_work;
	u8 pwm[MAX_FANS];
	bool pwm_valid[MAX_FANS];
	bool manual[MAX_FANS];
};

static bool force;
module_param(force, bool, 0444);
MODULE_PARM_DESC(force, "Force load without a DMI match (uses default 0x4e register map; test with caution)");

static const struct it5571_fan_config ideapad_pro_5_14irh8_cfg = {
	.sio_port = 0x4e,
	.fan_count = 2,
	.dcr_reg = { 0x1804, 0x1805 },		/* DCR2, DCR3 */
	.tach_reg = { 0x181e, 0x1820 },		/* F1TLRR/MR, F2TLRR/MR */
	.dcr_max = 0x7f,			/* >0x7f wraps modulo 128 */
	.tach_num = 2156250,
	.refresh_ms = 10,			/* EC overwrites DCR every ~50 ms */
};

static const struct dmi_system_id it5571_fan_dmi_table[] = {
	{
		.ident = "Lenovo IdeaPad Pro 5 14IRH8",
		.matches = {
			DMI_MATCH(DMI_SYS_VENDOR, "LENOVO"),
			DMI_MATCH(DMI_PRODUCT_NAME, "83AL"),
			DMI_MATCH(DMI_BOARD_NAME, "LNVNB161216"),
		},
		.driver_data = (void *)&ideapad_pro_5_14irh8_cfg,
	},
	{ }
};
MODULE_DEVICE_TABLE(dmi, it5571_fan_dmi_table);

static inline u8 sio_read(u16 port, u8 reg)
{
	outb(reg, port);
	return inb(port + 1);
}

static inline void sio_write(u16 port, u8 reg, u8 val)
{
	outb(reg, port);
	outb(val, port + 1);
}

static inline u8 __i2ec_read(u16 port, u16 addr)
{
	sio_write(port, SIO_REG_I2EC_ADDR, I2EC_REG_ADDR_HI);
	sio_write(port, SIO_REG_I2EC_DATA, addr >> 8);
	sio_write(port, SIO_REG_I2EC_ADDR, I2EC_REG_ADDR_LO);
	sio_write(port, SIO_REG_I2EC_DATA, addr & 0xff);
	sio_write(port, SIO_REG_I2EC_ADDR, I2EC_REG_DATA);
	return sio_read(port, SIO_REG_I2EC_DATA);
}

static inline void __i2ec_write(u16 port, u16 addr, u8 val)
{
	sio_write(port, SIO_REG_I2EC_ADDR, I2EC_REG_ADDR_HI);
	sio_write(port, SIO_REG_I2EC_DATA, addr >> 8);
	sio_write(port, SIO_REG_I2EC_ADDR, I2EC_REG_ADDR_LO);
	sio_write(port, SIO_REG_I2EC_DATA, addr & 0xff);
	sio_write(port, SIO_REG_I2EC_ADDR, I2EC_REG_DATA);
	sio_write(port, SIO_REG_I2EC_DATA, val);
}

static int i2ec_read_u8(u16 port, u16 addr, u8 *val)
{
	if (!request_muxed_region(port, 2, DRVNAME))
		return -EBUSY;
	*val = __i2ec_read(port, addr);
	release_region(port, 2);
	return 0;
}

static int i2ec_write_u8(u16 port, u16 addr, u8 val)
{
	if (!request_muxed_region(port, 2, DRVNAME))
		return -EBUSY;
	__i2ec_write(port, addr, val);
	release_region(port, 2);
	return 0;
}

static int i2ec_read_tach(u16 port, u16 lsb_addr, u16 *raw)
{
	u8 msb1, lsb, msb2;

	if (!request_muxed_region(port, 2, DRVNAME))
		return -EBUSY;

	msb1 = __i2ec_read(port, lsb_addr + 1);
	lsb = __i2ec_read(port, lsb_addr);
	msb2 = __i2ec_read(port, lsb_addr + 1);
	if (msb1 != msb2)
		lsb = __i2ec_read(port, lsb_addr);

	release_region(port, 2);
	*raw = ((u16)msb2 << 8) | lsb;
	return 0;
}

static u8 pwm_to_dcr(const struct it5571_fan_config *cfg, u8 pwm)
{
	return DIV_ROUND_CLOSEST((unsigned int)pwm * cfg->dcr_max, PWM_MAX);
}

static u8 dcr_to_pwm(const struct it5571_fan_config *cfg, u8 dcr)
{
	return DIV_ROUND_CLOSEST((unsigned int)min(dcr, cfg->dcr_max) * PWM_MAX,
				 cfg->dcr_max);
}

static bool any_manual_locked(struct it5571_fan_data *data)
{
	int i;

	for (i = 0; i < data->cfg->fan_count; i++) {
		if (data->manual[i])
			return true;
	}
	return false;
}

static void it5571_fan_refresh(struct work_struct *work)
{
	struct it5571_fan_data *data =
		container_of(work, struct it5571_fan_data, refresh_work.work);
	const struct it5571_fan_config *cfg = data->cfg;
	int i;

	guard(mutex)(&data->lock);

	if (!any_manual_locked(data))
		return;

	if (request_muxed_region(cfg->sio_port, 2, DRVNAME)) {
		for (i = 0; i < cfg->fan_count; i++) {
			if (data->manual[i])
				__i2ec_write(cfg->sio_port, cfg->dcr_reg[i],
					     pwm_to_dcr(cfg, data->pwm[i]));
		}
		release_region(cfg->sio_port, 2);
	}

	schedule_delayed_work(&data->refresh_work, msecs_to_jiffies(cfg->refresh_ms));
}

static int it5571_fan_read(struct device *dev, enum hwmon_sensor_types type,
			   u32 attr, int channel, long *val)
{
	struct it5571_fan_data *data = dev_get_drvdata(dev);
	const struct it5571_fan_config *cfg = data->cfg;
	int ret;

	switch (type) {
	case hwmon_fan: {
		u16 raw;

		if (attr != hwmon_fan_input)
			return -EOPNOTSUPP;
		ret = i2ec_read_tach(cfg->sio_port, cfg->tach_reg[channel], &raw);
		if (ret)
			return ret;
		*val = (raw == 0 || raw == 0xffff) ? 0 : cfg->tach_num / raw;
		return 0;
	}
	case hwmon_pwm:
		if (attr == hwmon_pwm_enable) {
			guard(mutex)(&data->lock);
			*val = data->manual[channel] ? 1 : 2;
			return 0;
		}
		if (attr == hwmon_pwm_input) {
			u8 dcr;

			guard(mutex)(&data->lock);
			if (data->manual[channel]) {
				*val = data->pwm[channel];
				return 0;
			}
			ret = i2ec_read_u8(cfg->sio_port, cfg->dcr_reg[channel], &dcr);
			if (ret)
				return ret;
			*val = dcr_to_pwm(cfg, dcr);
			return 0;
		}
		return -EOPNOTSUPP;
	default:
		return -EOPNOTSUPP;
	}
}

static int it5571_fan_write(struct device *dev, enum hwmon_sensor_types type,
			    u32 attr, int channel, long val)
{
	struct it5571_fan_data *data = dev_get_drvdata(dev);
	const struct it5571_fan_config *cfg = data->cfg;
	int ret;

	if (type != hwmon_pwm)
		return -EOPNOTSUPP;

	if (attr == hwmon_pwm_input) {
		if (val < 0 || val > PWM_MAX)
			return -EINVAL;
		guard(mutex)(&data->lock);
		if (data->manual[channel]) {
			ret = i2ec_write_u8(cfg->sio_port, cfg->dcr_reg[channel],
					    pwm_to_dcr(cfg, val));
			if (ret)
				return ret;
		}
		data->pwm[channel] = val;
		data->pwm_valid[channel] = true;
		return 0;
	}

	if (attr == hwmon_pwm_enable) {
		bool was_any;
		u8 pwm;

		if (val != 1 && val != 2)
			return -EINVAL;

		guard(mutex)(&data->lock);
		if (val == 2) {
			data->manual[channel] = false;
			if (cfg->refresh_ms && !any_manual_locked(data))
				cancel_delayed_work(&data->refresh_work);
			return 0;
		}

		if (!data->pwm_valid[channel]) {
			u8 cur_dcr;

			ret = i2ec_read_u8(cfg->sio_port, cfg->dcr_reg[channel], &cur_dcr);
			if (ret)
				return ret;
			pwm = dcr_to_pwm(cfg, cur_dcr);
		} else {
			pwm = data->pwm[channel];
		}

		ret = i2ec_write_u8(cfg->sio_port, cfg->dcr_reg[channel],
				    pwm_to_dcr(cfg, pwm));
		if (ret)
			return ret;

		was_any = any_manual_locked(data);
		data->pwm[channel] = pwm;
		data->pwm_valid[channel] = true;
		data->manual[channel] = true;
		if (cfg->refresh_ms && !was_any)
			schedule_delayed_work(&data->refresh_work,
					      msecs_to_jiffies(cfg->refresh_ms));
		return 0;
	}

	return -EOPNOTSUPP;
}

static umode_t it5571_fan_is_visible(const void *drvdata,
				     enum hwmon_sensor_types type,
				     u32 attr, int channel)
{
	const struct it5571_fan_data *data = drvdata;

	if (channel >= data->cfg->fan_count)
		return 0;

	switch (type) {
	case hwmon_fan:
		return attr == hwmon_fan_input ? 0444 : 0;
	case hwmon_pwm:
		if (attr == hwmon_pwm_input || attr == hwmon_pwm_enable)
			return 0644;
		return 0;
	default:
		return 0;
	}
}

static const struct hwmon_ops it5571_fan_hwmon_ops = {
	.is_visible = it5571_fan_is_visible,
	.read = it5571_fan_read,
	.write = it5571_fan_write,
};

static const struct hwmon_channel_info * const it5571_fan_info[] = {
	HWMON_CHANNEL_INFO(fan,
			   HWMON_F_INPUT, HWMON_F_INPUT,
			   HWMON_F_INPUT, HWMON_F_INPUT),
	HWMON_CHANNEL_INFO(pwm,
			   HWMON_PWM_INPUT | HWMON_PWM_ENABLE,
			   HWMON_PWM_INPUT | HWMON_PWM_ENABLE,
			   HWMON_PWM_INPUT | HWMON_PWM_ENABLE,
			   HWMON_PWM_INPUT | HWMON_PWM_ENABLE),
	NULL
};

static const struct hwmon_chip_info it5571_fan_chip_info = {
	.ops = &it5571_fan_hwmon_ops,
	.info = it5571_fan_info,
};

static int it5571_fan_check_chip(u16 port)
{
	u16 id;

	if (!request_muxed_region(port, 2, DRVNAME))
		return -EBUSY;
	id = ((u16)sio_read(port, SIO_REG_CHIP_ID_HI) << 8) |
	     sio_read(port, SIO_REG_CHIP_ID_LO);
	release_region(port, 2);

	return id == IT5571_CHIP_ID ? 0 : -ENODEV;
}

static const struct it5571_fan_config *it5571_fan_cfg;

static int it5571_fan_probe(struct platform_device *pdev)
{
	struct it5571_fan_data *data;
	struct device *hwmon_dev;
	int ret;

	data = devm_kzalloc(&pdev->dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->cfg = it5571_fan_cfg;
	ret = devm_mutex_init(&pdev->dev, &data->lock);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(&pdev->dev, &data->refresh_work,
					   it5571_fan_refresh);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, data);

	hwmon_dev = devm_hwmon_device_register_with_info(&pdev->dev, DRVNAME,
							 data,
							 &it5571_fan_chip_info,
							 NULL);
	return PTR_ERR_OR_ZERO(hwmon_dev);
}

static int it5571_fan_suspend(struct device *dev)
{
	struct it5571_fan_data *data = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&data->refresh_work);
	return 0;
}

static int it5571_fan_resume(struct device *dev)
{
	struct it5571_fan_data *data = dev_get_drvdata(dev);
	bool any_manual;

	scoped_guard(mutex, &data->lock)
		any_manual = any_manual_locked(data);

	if (data->cfg->refresh_ms && any_manual)
		schedule_delayed_work(&data->refresh_work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(it5571_fan_pm_ops,
				it5571_fan_suspend,
				it5571_fan_resume);

static struct platform_driver it5571_fan_driver = {
	.driver = {
		.name = DRVNAME,
		.pm = pm_sleep_ptr(&it5571_fan_pm_ops),
	},
	.probe = it5571_fan_probe,
};

static struct platform_device *it5571_fan_pdev;

static int __init it5571_fan_init(void)
{
	const struct dmi_system_id *dmi_id;
	int ret;

	dmi_id = dmi_first_match(it5571_fan_dmi_table);
	if (dmi_id) {
		it5571_fan_cfg = dmi_id->driver_data;
	} else if (force) {
		pr_warn(DRVNAME ": No DMI match; forcing default IT5571 register map\n");
		it5571_fan_cfg = &ideapad_pro_5_14irh8_cfg;
	} else {
		return -ENODEV;
	}

	ret = it5571_fan_check_chip(it5571_fan_cfg->sio_port);
	if (ret)
		return ret;

	ret = platform_driver_register(&it5571_fan_driver);
	if (ret)
		return ret;

	it5571_fan_pdev = platform_device_register_simple(DRVNAME, -1, NULL, 0);
	if (IS_ERR(it5571_fan_pdev)) {
		platform_driver_unregister(&it5571_fan_driver);
		return PTR_ERR(it5571_fan_pdev);
	}

	return 0;
}

static void __exit it5571_fan_exit(void)
{
	platform_device_unregister(it5571_fan_pdev);
	platform_driver_unregister(&it5571_fan_driver);
}

module_init(it5571_fan_init);
module_exit(it5571_fan_exit);

MODULE_DESCRIPTION("ITE IT5571 EC fan monitor and PWM control driver");
MODULE_LICENSE("GPL");
