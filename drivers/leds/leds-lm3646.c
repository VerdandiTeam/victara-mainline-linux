// SPDX-License-Identifier: GPL-2.0-only

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define LM3646_REG_ENABLE	0x01
#define LM3646_REG_FLAGS	0x08
#define LM3646_REG_MAX		0x09

struct lm3646 {
	struct led_classdev cdev;
	struct regmap *regmap;
	struct regulator *vio;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *torch_gpio;
	struct mutex lock;
	bool on;
};

static const struct reg_sequence lm3646_torch_seq[] = {
	{ LM3646_REG_ENABLE, 0xa8 },
	{ 0x02, 0x24 },
	{ 0x03, 0x20 },
	{ 0x04, 0x03 },
	{ 0x05, 0x5f },
	{ 0x06, 0xbf },
	{ 0x07, 0xaf },
	{ LM3646_REG_FLAGS, 0x00 },
	{ 0x09, 0x30 },
};

static const struct regmap_config lm3646_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = LM3646_REG_MAX,
};

static int lm3646_brightness_set(struct led_classdev *cdev, enum led_brightness brightness)
{
	struct lm3646 *led = container_of(cdev, struct lm3646, cdev);
	bool on = brightness != LED_OFF;
	int ret;

	guard(mutex)(&led->lock);

	if (on == led->on)
		return 0;

	if (!on) {
		gpiod_set_value_cansleep(led->torch_gpio, 0);
		gpiod_set_value_cansleep(led->enable_gpio, 0);
		regulator_disable(led->vio);

		led->on = false;
		return 0;
	}

	ret = regulator_enable(led->vio);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(led->enable_gpio, 1);
	usleep_range(2000, 3000);

	ret = regmap_multi_reg_write(led->regmap, lm3646_torch_seq, ARRAY_SIZE(lm3646_torch_seq));
	if (ret) {
		dev_err(cdev->dev, "failed to program torch registers: %d\n", ret);

		gpiod_set_value_cansleep(led->enable_gpio, 0);
		regulator_disable(led->vio);
		return ret;
	}

	gpiod_set_value_cansleep(led->torch_gpio, 1);

	led->on = true;
	return 0;
}

static int lm3646_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct led_init_data init_data = {};
	struct lm3646 *led;
	int ret;

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &led->lock);
	if (ret)
		return ret;

	led->regmap = devm_regmap_init_i2c(client, &lm3646_regmap_config);
	if (IS_ERR(led->regmap))
		return dev_err_probe(dev, PTR_ERR(led->regmap), "failed to init regmap\n");

	led->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(led->vio))
		return dev_err_probe(dev, PTR_ERR(led->vio), "failed to get vio supply\n");

	led->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(led->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(led->enable_gpio), "failed to get enable gpio\n");

	led->torch_gpio = devm_gpiod_get(dev, "torch", GPIOD_OUT_LOW);
	if (IS_ERR(led->torch_gpio))
		return dev_err_probe(dev, PTR_ERR(led->torch_gpio), "failed to get torch gpio\n");

	struct fwnode_handle *child __free(fwnode_handle) = device_get_next_child_node(dev, NULL);
	if (!child)
		return dev_err_probe(dev, -EINVAL, "missing led child node\n");

	init_data.fwnode = child;

	led->cdev.max_brightness = 1;
	led->cdev.brightness_set_blocking = lm3646_brightness_set;

	return devm_led_classdev_register_ext(dev, &led->cdev, &init_data);
}

static const struct of_device_id lm3646_of_match[] = {
	{ .compatible = "ti,lm3646" },
	{ }
};
MODULE_DEVICE_TABLE(of, lm3646_of_match);

static struct i2c_driver lm3646_driver = {
	.driver = {
		.name = "leds-lm3646",
		.of_match_table = lm3646_of_match,
	},
	.probe = lm3646_probe,
};
module_i2c_driver(lm3646_driver);

MODULE_DESCRIPTION("TI LM3646 torch LED driver");
MODULE_LICENSE("GPL");
