// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5703 PMIC core driver
 *
 * The SM5703 combines a charger, LDO and buck regulators, a flash LED
 * driver, a MUIC USB switch and a fuel gauge.  The charger, the
 * regulators and the LED driver share the I2C address this driver binds
 * to; the MUIC and the fuel gauge have addresses of their own, often on
 * a different bus, and are handled by separate drivers.
 *
 * Copyright (C) 2022 Markuss Broks <markuss.broks@gmail.com>
 *
 * SPDX-FileCopyrightText: The LineageOS Project
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/ioport.h>
#include <linux/mfd/core.h>
#include <linux/mfd/sm5703.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>

/*
 * The charger, USB OTG and the flash LED share one operation mode field and
 * one boost converter. What each of them wants is kept here, and the mode
 * and the boost voltage follow from the three together.
 */
struct sm5703 {
	struct regmap *regmap;
	struct mutex lock;	/* the fields below and the mode registers */
	enum sm5703_led_mode led;
	bool charging;
	bool otg;
};

/* Call with sm5703->lock held. The combinations are the vendor driver's. */
static int sm5703_update_mode(struct sm5703 *sm5703)
{
	unsigned int bstout = SM5703_FLEDCNTL6_BSTOUT_4P5V;
	unsigned int mode, status5;
	int ret;

	if (sm5703->otg)
		bstout = sm5703->led == SM5703_LED_OFF ?
			 SM5703_FLEDCNTL6_BSTOUT_5P0V :
			 SM5703_FLEDCNTL6_BSTOUT_5P1V;

	if (sm5703->led == SM5703_LED_FLASH) {
		mode = SM5703_CNTL_OPERATION_MODE_FLASH_BOOST;
	} else if (sm5703->otg) {
		mode = SM5703_CNTL_OPERATION_MODE_USB_OTG;
	} else if (sm5703->led == SM5703_LED_TORCH) {
		/* The torch runs from VBUS when there is one. */
		ret = regmap_read(sm5703->regmap, SM5703_REG_STATUS5, &status5);
		if (ret)
			return ret;

		mode = status5 & SM5703_STATUS5_VBUSOK ?
		       SM5703_CNTL_OPERATION_MODE_CHARGING_ON :
		       SM5703_CNTL_OPERATION_MODE_FLASH_BOOST;
	} else {
		mode = sm5703->charging ?
		       SM5703_CNTL_OPERATION_MODE_CHARGING_ON :
		       SM5703_CNTL_OPERATION_MODE_CHARGING_OFF;
	}

	ret = regmap_update_bits(sm5703->regmap, SM5703_REG_FLEDCNTL6,
				 SM5703_FLEDCNTL6_BSTOUT, bstout);
	if (ret)
		return ret;

	return regmap_update_bits(sm5703->regmap, SM5703_REG_CNTL,
				  SM5703_CNTL_OPERATION_MODE_MASK, mode);
}

int sm5703_set_charging(struct device *dev, bool on)
{
	struct sm5703 *sm5703 = dev_get_drvdata(dev);

	guard(mutex)(&sm5703->lock);
	sm5703->charging = on;

	return sm5703_update_mode(sm5703);
}
EXPORT_SYMBOL_GPL(sm5703_set_charging);

/* Feed VBUS from the battery, up to 1.2 A as the vendor driver allows. */
int sm5703_set_otg(struct device *dev, bool on)
{
	struct sm5703 *sm5703 = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&sm5703->lock);

	if (on) {
		ret = regmap_update_bits(sm5703->regmap,
					 SM5703_REG_OTGCURRENTCNTL,
					 SM5703_OTGCURRENTCNTL_OTGCURRENT,
					 SM5703_OTGCURRENTCNTL_1200MA);
		if (ret)
			return ret;

		ret = regmap_clear_bits(sm5703->regmap, SM5703_REG_Q3LIMITCNTL,
					SM5703_Q3LIMITCNTL_BST_IQ3LIMIT);
		if (ret)
			return ret;
	}

	sm5703->otg = on;

	return sm5703_update_mode(sm5703);
}
EXPORT_SYMBOL_GPL(sm5703_set_otg);

int sm5703_set_led_mode(struct device *dev, enum sm5703_led_mode led)
{
	struct sm5703 *sm5703 = dev_get_drvdata(dev);

	guard(mutex)(&sm5703->lock);
	sm5703->led = led;

	return sm5703_update_mode(sm5703);
}
EXPORT_SYMBOL_GPL(sm5703_set_led_mode);

/*
 * The charger watches the interrupts that tell it charging has started
 * or finished, or that the OTG supply has failed.  mfd_add_devices()
 * turns these into real interrupt numbers against the regmap-irq domain
 * passed to it, so the values here are indices into sm5703_irqs below,
 * not virqs.
 */
static const struct resource sm5703_charger_resources[] = {
	DEFINE_RES_IRQ_NAMED(SM5703_IRQ_CHGON, "CHGON"),
	DEFINE_RES_IRQ_NAMED(SM5703_IRQ_TOPOFF, "TOPOFF"),
	DEFINE_RES_IRQ_NAMED(SM5703_IRQ_DONE, "DONE"),
	DEFINE_RES_IRQ_NAMED(SM5703_IRQ_OTGFAIL, "OTGFAIL"),
};

static const struct mfd_cell sm5703_cells[] = {
	MFD_CELL_OF("sm5703-charger", sm5703_charger_resources, NULL, 0, 0,
		    "siliconmitus,sm5703-charger"),
	MFD_CELL_OF("sm5703-flash", NULL, NULL, 0, 0,
		    "siliconmitus,sm5703-flash"),
};

static const struct regmap_irq sm5703_irqs[] = {
	REGMAP_IRQ_REG(SM5703_IRQ_AICL, 0, BIT(0)),
	REGMAP_IRQ_REG(SM5703_IRQ_BATOVP, 0, BIT(1)),
	REGMAP_IRQ_REG(SM5703_IRQ_LOWBATT, 0, BIT(2)),
	REGMAP_IRQ_REG(SM5703_IRQ_VBUSLIMIT, 0, BIT(3)),
	REGMAP_IRQ_REG(SM5703_IRQ_DISLIMIT, 0, BIT(4)),
	REGMAP_IRQ_REG(SM5703_IRQ_VSYSOLP, 0, BIT(5)),
	REGMAP_IRQ_REG(SM5703_IRQ_OTGFAIL, 0, BIT(6)),

	REGMAP_IRQ_REG(SM5703_IRQ_THEMREG, 1, BIT(0)),
	REGMAP_IRQ_REG(SM5703_IRQ_THEMSHDN, 1, BIT(1)),
	REGMAP_IRQ_REG(SM5703_IRQ_VSYSNG, 1, BIT(2)),
	REGMAP_IRQ_REG(SM5703_IRQ_VSYSOK, 1, BIT(3)),
	REGMAP_IRQ_REG(SM5703_IRQ_NOBAT, 1, BIT(4)),
	REGMAP_IRQ_REG(SM5703_IRQ_PRETMROFF, 1, BIT(5)),
	REGMAP_IRQ_REG(SM5703_IRQ_FASTTMROFF, 1, BIT(6)),

	REGMAP_IRQ_REG(SM5703_IRQ_CHGON, 2, BIT(0)),
	REGMAP_IRQ_REG(SM5703_IRQ_Q4FULLON, 2, BIT(1)),
	REGMAP_IRQ_REG(SM5703_IRQ_TOPOFF, 2, BIT(2)),
	REGMAP_IRQ_REG(SM5703_IRQ_DONE, 2, BIT(3)),
	REGMAP_IRQ_REG(SM5703_IRQ_CHGRSTF, 2, BIT(4)),

	REGMAP_IRQ_REG(SM5703_IRQ_FLEDSHORT, 3, BIT(0)),
	REGMAP_IRQ_REG(SM5703_IRQ_FLEDOPEN, 3, BIT(1)),
	REGMAP_IRQ_REG(SM5703_IRQ_BOOSTPOK_NG, 3, BIT(2)),
	REGMAP_IRQ_REG(SM5703_IRQ_BOOSTPOK, 3, BIT(3)),
	REGMAP_IRQ_REG(SM5703_IRQ_ABSTMRON, 3, BIT(4)),
};

static const struct regmap_irq_chip sm5703_irq_chip = {
	.name		= "sm5703",
	.status_base	= SM5703_REG_INT1,
	.mask_base	= SM5703_REG_INTMSK1,
	.num_regs	= 4,
	.irqs		= sm5703_irqs,
	.num_irqs	= ARRAY_SIZE(sm5703_irqs),
};

static const struct regmap_config sm5703_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= SM5703_REG_MAX,
};

static int sm5703_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct regmap_irq_chip_data *irq_data;
	struct gpio_desc *reset_gpio;
	struct sm5703 *sm5703;
	struct regmap *regmap;
	unsigned int dev_id;
	int ret;

	regmap = devm_regmap_init_i2c(i2c, &sm5703_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap),
				     "Failed to allocate the register map\n");

	sm5703 = devm_kzalloc(dev, sizeof(*sm5703), GFP_KERNEL);
	if (!sm5703)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &sm5703->lock);
	if (ret)
		return ret;

	/* The charger is on out of reset, and stays so without its driver. */
	sm5703->regmap = regmap;
	sm5703->charging = true;
	i2c_set_clientdata(i2c, sm5703);

	/*
	 * The reset line is wired to the chip's MRSTB pin.  Deasserting it
	 * is all that is needed here: the chip keeps its configuration
	 * across a warm boot, and the charger driver reprograms what it
	 * cares about anyway.
	 */
	reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset_gpio))
		return dev_err_probe(dev, PTR_ERR(reset_gpio),
				     "Cannot get reset GPIO\n");

	if (reset_gpio)
		msleep(20);

	ret = regmap_read(regmap, SM5703_REG_DEVICE_ID, &dev_id);
	if (ret)
		return dev_err_probe(dev, ret, "Device not found\n");

	dev_dbg(dev, "SM5703 revision 0x%02x\n", dev_id);

	/*
	 * The trigger comes from the firmware. With a falling edge, an event
	 * latched while the status registers are being read keeps the line
	 * low and no interrupt is seen again: the board asks for a low level.
	 */
	ret = devm_regmap_add_irq_chip(dev, regmap, i2c->irq, IRQF_ONESHOT,
				       0, &sm5703_irq_chip, &irq_data);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add IRQ chip\n");

	ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO, sm5703_cells,
				   ARRAY_SIZE(sm5703_cells), NULL, 0,
				   regmap_irq_get_domain(irq_data));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add child devices\n");

	return 0;
}

static const struct of_device_id sm5703_of_match[] = {
	{ .compatible = "siliconmitus,sm5703" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5703_of_match);

static struct i2c_driver sm5703_driver = {
	.driver = {
		.name		= "sm5703",
		.of_match_table	= sm5703_of_match,
	},
	.probe = sm5703_i2c_probe,
};
module_i2c_driver(sm5703_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5703 PMIC core driver");
MODULE_AUTHOR("Markuss Broks <markuss.broks@gmail.com>");
MODULE_LICENSE("GPL");
