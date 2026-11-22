// SPDX-License-Identifier: GPL-2.0
/*
 * J3 (Galaxy J3 2017) vibrator: a plain DC motor on the S2MPU06 LDO16 (VDD_MOTOR_3P3), switched on/off
 * (stock 3.18 drivers/motor/sec_vib.c does the same through timed_output). Exposed as LED "vibrator" with the
 * "transient" trigger so Android's default vibrator module drives it (/sys/class/leds/vibrator/{state,duration,
 * activate}). 4.19's leds-regulator has no DT binding, hence this.
 */
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

struct j3_vib {
	struct led_classdev cdev;
	struct regulator *vdd;
	struct mutex lock;
	bool on;
};

static int j3_vib_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct j3_vib *vib = container_of(cdev, struct j3_vib, cdev);
	bool on = value != LED_OFF;
	int ret = 0;

	mutex_lock(&vib->lock);
	if (on != vib->on) {
		ret = on ? regulator_enable(vib->vdd) : regulator_disable(vib->vdd);
		if (!ret)
			vib->on = on;
	}
	mutex_unlock(&vib->lock);
	return ret;
}

static int j3_vib_probe(struct platform_device *pdev)
{
	struct j3_vib *vib;
	int ret;

	vib = devm_kzalloc(&pdev->dev, sizeof(*vib), GFP_KERNEL);
	if (!vib)
		return -ENOMEM;

	vib->vdd = devm_regulator_get(&pdev->dev, "vdd");
	if (IS_ERR(vib->vdd))
		return PTR_ERR(vib->vdd);

	mutex_init(&vib->lock);
	vib->cdev.name = "vibrator";
	vib->cdev.max_brightness = 1;
	vib->cdev.brightness_set_blocking = j3_vib_set;
	vib->cdev.default_trigger = "transient";
	vib->cdev.flags = LED_CORE_SUSPENDRESUME;
	platform_set_drvdata(pdev, vib);

	ret = devm_led_classdev_register(&pdev->dev, &vib->cdev);
	if (ret)
		return ret;
	dev_info(&pdev->dev, "J3 vibrator on %s\n", "vdd-supply");
	return 0;
}

static int j3_vib_remove(struct platform_device *pdev)
{
	struct j3_vib *vib = platform_get_drvdata(pdev);

	j3_vib_set(&vib->cdev, LED_OFF);
	return 0;
}

static void j3_vib_shutdown(struct platform_device *pdev)
{
	j3_vib_remove(pdev);
}

static const struct of_device_id j3_vib_of_match[] = {
	{ .compatible = "samsung,j3-vibrator" },
	{ }
};
MODULE_DEVICE_TABLE(of, j3_vib_of_match);

static struct platform_driver j3_vib_driver = {
	.probe = j3_vib_probe,
	.remove = j3_vib_remove,
	.shutdown = j3_vib_shutdown,
	.driver = {
		.name = "j3-vibrator",
		.of_match_table = j3_vib_of_match,
	},
};
module_platform_driver(j3_vib_driver);

MODULE_DESCRIPTION("Galaxy J3 2017 LDO-switched vibrator motor");
MODULE_LICENSE("GPL v2");
