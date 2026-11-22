// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxy J3 2017 (j3y17lte): Coreriver TC305K capacitive touchkeys (recents, back).
 *
 * Minimal driver for the protocol of Samsung's 3.18 tc300k.c with use_bitmap = 1: on each falling edge of the
 * irq line, register 0x00 holds a bitmap of key events (bit 0/1 = recents/back pressed, bit 4/5 = released).
 * The chip keeps its firmware in flash and is powered by LDO19 (always on), so there is no firmware update or
 * power sequencing here. Commands are written to register 0x00 (0x10/0x20 = key backlight on/off).
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>

#define TC305K_KEYCODE		0x00
#define TC305K_FWVER		0x01
#define TC305K_MDVER		0x02
#define TC305K_CMD_LED_ON	0x10
#define TC305K_CMD_LED_OFF	0x20

struct tc305k {
	struct i2c_client *client;
	struct input_dev *input;
};

static const struct {
	u8 bit;
	unsigned short code;
	int value;
} tc305k_events[] = {
	{ BIT(0), KEY_APPSELECT, 1 },	/* stock: KEY_RECENT (254, Samsung) */
	{ BIT(1), KEY_BACK, 1 },
	{ BIT(4), KEY_APPSELECT, 0 },
	{ BIT(5), KEY_BACK, 0 },
};

static irqreturn_t tc305k_irq(int irq, void *dev_id)
{
	struct tc305k *tk = dev_id;
	int ret, i, retry = 3;

	do {
		ret = i2c_smbus_read_byte_data(tk->client, TC305K_KEYCODE);
		if (ret >= 0)
			break;
		usleep_range(10000, 11000);
	} while (--retry);
	if (ret < 0) {
		dev_err(&tk->client->dev, "key read failed: %d\n", ret);
		return IRQ_HANDLED;
	}

	for (i = 0; i < ARRAY_SIZE(tc305k_events); i++)
		if (ret & tc305k_events[i].bit)
			input_report_key(tk->input, tc305k_events[i].code, tc305k_events[i].value);
	input_sync(tk->input);
	return IRQ_HANDLED;
}

static int tc305k_input_open(struct input_dev *input)
{
	struct tc305k *tk = input_get_drvdata(input);

	i2c_smbus_write_byte_data(tk->client, TC305K_KEYCODE, TC305K_CMD_LED_ON);
	return 0;
}

static void tc305k_input_close(struct input_dev *input)
{
	struct tc305k *tk = input_get_drvdata(input);

	i2c_smbus_write_byte_data(tk->client, TC305K_KEYCODE, TC305K_CMD_LED_OFF);
}

static int tc305k_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct tc305k *tk;
	int fw, md, ret, i;

	if (!client->irq) {
		dev_err(&client->dev, "no irq\n");
		return -EINVAL;
	}

	fw = i2c_smbus_read_byte_data(client, TC305K_FWVER);
	md = i2c_smbus_read_byte_data(client, TC305K_MDVER);
	if (fw < 0) {
		dev_err(&client->dev, "not responding: %d\n", fw);
		return -ENODEV;
	}
	dev_info(&client->dev, "TC305K firmware 0x%02x, module 0x%02x\n", fw, md);

	tk = devm_kzalloc(&client->dev, sizeof(*tk), GFP_KERNEL);
	if (!tk)
		return -ENOMEM;
	tk->client = client;

	tk->input = devm_input_allocate_device(&client->dev);
	if (!tk->input)
		return -ENOMEM;
	tk->input->name = "sec_touchkey";
	tk->input->id.bustype = BUS_I2C;
	tk->input->open = tc305k_input_open;
	tk->input->close = tc305k_input_close;
	for (i = 0; i < ARRAY_SIZE(tc305k_events); i++)
		input_set_capability(tk->input, EV_KEY, tc305k_events[i].code);
	input_set_drvdata(tk->input, tk);

	ret = input_register_device(tk->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(&client->dev, client->irq, NULL, tc305k_irq,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT, "tc305k", tk);
	if (ret)
		dev_err(&client->dev, "irq %d: %d\n", client->irq, ret);
	return ret;
}

static const struct of_device_id tc305k_of_match[] = {
	{ .compatible = "coreriver,tc305k" },
	{ }
};
MODULE_DEVICE_TABLE(of, tc305k_of_match);

static const struct i2c_device_id tc305k_id[] = {
	{ "tc305k", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tc305k_id);

static struct i2c_driver tc305k_driver = {
	.driver = {
		.name = "j3-tc305k",
		.of_match_table = tc305k_of_match,
	},
	.probe = tc305k_probe,
	.id_table = tc305k_id,
};
module_i2c_driver(tc305k_driver);

MODULE_DESCRIPTION("Coreriver TC305K touchkeys (Galaxy J3 2017)");
MODULE_LICENSE("GPL v2");
