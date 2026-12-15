// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxy J3 2017 (j3y17lte): rear camera LED in the S2MPU06 PMIC flash block (SPEEDY address 0x06).
 * Torch mode only, as an LED class device. Register sequence from Samsung's 3.18 fimc-is2 flash-i2c driver:
 * init = AUTO_BST on, timeout max, torch timer mode; on = CTRL1 torch current code, CTRL0 TORCH_EN.
 * With a charger/USB attached Samsung switches the LED supply from the boost to CHGVIN (MUIC notifier).
 * Capture flash (flash-gpio gpa0-0) is not used.
 */
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/workqueue.h>
#if IS_ENABLED(CONFIG_MUIC_NOTIFIER)
#include <linux/muic/common/muic.h>
#include <linux/muic/common/muic_notifier.h>
#endif

#define REG_FLED_CTRL0		0x03
#define REG_FLED_CTRL1		0x04
#define REG_FLED_CTRL4		0x07
#define AUTO_BST_EN		0x02
#define CHGVIN_EN		0x04
#define TORCH_EN		0x20
#define TORCH_TMR_MODE		0x80
#define TIMEOUT_MASK		0x0f

/* brightness n = (n * 20) mA, code n - 1 (stock torch levels 20..140 mA, default torch 80 mA) */
#define TORCH_MAX_BRIGHTNESS	4

struct s2mpu06_torch {
	struct i2c_client *client;
	struct led_classdev cdev;
	struct mutex lock;
	enum led_brightness level;
	bool ta;
#if IS_ENABLED(CONFIG_MUIC_NOTIFIER)
	struct notifier_block nb;
	struct work_struct ta_work;
#endif
};

static int torch_update(struct i2c_client *c, u8 reg, u8 val, u8 mask)
{
	int r = i2c_smbus_read_byte_data(c, reg);

	if (r < 0)
		return r;
	return i2c_smbus_write_byte_data(c, reg, (val & mask) | (r & ~mask));
}

/* lock held */
static int torch_apply(struct s2mpu06_torch *t)
{
	struct i2c_client *c = t->client;
	int ret;

	/* supply: boost on battery, CHGVIN with a cable (as stock) */
	ret = torch_update(c, REG_FLED_CTRL0, t->ta ? CHGVIN_EN : AUTO_BST_EN, CHGVIN_EN | AUTO_BST_EN);
	if (ret)
		return ret;
	if (!t->level)
		return torch_update(c, REG_FLED_CTRL0, 0, TORCH_EN);
	ret = i2c_smbus_write_byte_data(c, REG_FLED_CTRL1, (t->level - 1) & 0x0f);
	if (ret)
		return ret;
	return torch_update(c, REG_FLED_CTRL0, TORCH_EN, TORCH_EN);
}

static int torch_set(struct led_classdev *cdev, enum led_brightness b)
{
	struct s2mpu06_torch *t = container_of(cdev, struct s2mpu06_torch, cdev);
	int ret;

	mutex_lock(&t->lock);
	t->level = min_t(int, b, TORCH_MAX_BRIGHTNESS);
	ret = torch_apply(t);
	mutex_unlock(&t->lock);
	if (ret)
		dev_err(&t->client->dev, "torch %d: %d\n", b, ret);
	return ret;
}

#if IS_ENABLED(CONFIG_MUIC_NOTIFIER)
static void torch_ta_work(struct work_struct *w)
{
	struct s2mpu06_torch *t = container_of(w, struct s2mpu06_torch, ta_work);

	mutex_lock(&t->lock);
	if (torch_apply(t))
		dev_err(&t->client->dev, "supply switch failed\n");
	/* stock: a torch running across a detach is toggled off/on to restart on the boost */
	if (!t->ta && t->level) {
		torch_update(t->client, REG_FLED_CTRL0, 0, TORCH_EN);
		torch_update(t->client, REG_FLED_CTRL0, TORCH_EN, TORCH_EN);
	}
	mutex_unlock(&t->lock);
}

static int torch_muic_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct s2mpu06_torch *t = container_of(nb, struct s2mpu06_torch, nb);
	muic_attached_dev_t dev = data ? *(muic_attached_dev_t *)data : ATTACHED_DEV_NONE_MUIC;
	bool ta = t->ta;

	switch (action) {
	case MUIC_NOTIFY_CMD_DETACH:
	case MUIC_NOTIFY_CMD_LOGICALLY_DETACH:
		ta = false;
		break;
	case MUIC_NOTIFY_CMD_ATTACH:
	case MUIC_NOTIFY_CMD_LOGICALLY_ATTACH:
		switch (dev) {
		case ATTACHED_DEV_TA_MUIC:
		case ATTACHED_DEV_SMARTDOCK_TA_MUIC:
		case ATTACHED_DEV_UNOFFICIAL_TA_MUIC:
		case ATTACHED_DEV_UNOFFICIAL_ID_TA_MUIC:
		case ATTACHED_DEV_CDP_MUIC:
		case ATTACHED_DEV_USB_MUIC:
		case ATTACHED_DEV_UNOFFICIAL_ID_CDP_MUIC:
			ta = true;
			break;
		default:
			ta = false;
		}
		break;
	default:
		return NOTIFY_DONE;
	}
	if (ta != t->ta) {
		t->ta = ta;
		schedule_work(&t->ta_work);
	}
	return NOTIFY_DONE;
}
#endif

static int s2mpu06_torch_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct s2mpu06_torch *t;
	int ret;

	t = devm_kzalloc(&client->dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->client = client;
	mutex_init(&t->lock);
	i2c_set_clientdata(client, t);

	/* stock init: timeout max + torch timer mode, boost, torch off */
	ret = torch_update(client, REG_FLED_CTRL4, TORCH_TMR_MODE | TIMEOUT_MASK, TORCH_TMR_MODE | TIMEOUT_MASK);
	if (!ret)
		ret = torch_update(client, REG_FLED_CTRL0, AUTO_BST_EN, AUTO_BST_EN | TORCH_EN);
	if (ret) {
		dev_err(&client->dev, "init failed: %d\n", ret);
		return ret;
	}

	t->cdev.name = "flash";
	of_property_read_string(client->dev.of_node, "label", &t->cdev.name);
	t->cdev.max_brightness = TORCH_MAX_BRIGHTNESS;
	t->cdev.brightness_set_blocking = torch_set;
	ret = devm_led_classdev_register(&client->dev, &t->cdev);
	if (ret)
		return ret;

#if IS_ENABLED(CONFIG_MUIC_NOTIFIER)
	INIT_WORK(&t->ta_work, torch_ta_work);
	muic_notifier_register(&t->nb, torch_muic_notify, MUIC_NOTIFY_DEV_CHARGER);
#endif
	dev_info(&client->dev, "rear torch LED '%s' (max %d mA)\n", t->cdev.name, TORCH_MAX_BRIGHTNESS * 20);
	return 0;
}

static int s2mpu06_torch_remove(struct i2c_client *client)
{
	struct s2mpu06_torch *t = i2c_get_clientdata(client);

#if IS_ENABLED(CONFIG_MUIC_NOTIFIER)
	muic_notifier_unregister(&t->nb);
	cancel_work_sync(&t->ta_work);
#endif
	mutex_lock(&t->lock);
	t->level = 0;
	torch_apply(t);
	mutex_unlock(&t->lock);
	return 0;
}

static void s2mpu06_torch_shutdown(struct i2c_client *client)
{
	torch_update(client, REG_FLED_CTRL0, 0, TORCH_EN);
}

static const struct of_device_id s2mpu06_torch_of_match[] = {
	{ .compatible = "samsung,s2mpu06-torch" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpu06_torch_of_match);

static const struct i2c_device_id s2mpu06_torch_id[] = {
	{ "s2mpu06-torch", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s2mpu06_torch_id);

static struct i2c_driver s2mpu06_torch_driver = {
	.driver = {
		.name = "s2mpu06-torch",
		.of_match_table = s2mpu06_torch_of_match,
	},
	.probe = s2mpu06_torch_probe,
	.remove = s2mpu06_torch_remove,
	.shutdown = s2mpu06_torch_shutdown,
	.id_table = s2mpu06_torch_id,
};
module_i2c_driver(s2mpu06_torch_driver);

MODULE_DESCRIPTION("S2MPU06 rear torch LED (Galaxy J3 2017)");
MODULE_LICENSE("GPL");
