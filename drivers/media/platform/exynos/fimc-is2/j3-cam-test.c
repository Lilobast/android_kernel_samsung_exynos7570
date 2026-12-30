// SPDX-License-Identifier: GPL-2.0
/*
 * First hardware test of the cameras without a camera HAL: power one sensor module up with the stock sequence, read
 * its identification registers over i2c, power it down.
 *
 *   echo 0 > /sys/module/fimc_is/parameters/sensor_test	(0 rear, 1 front)
 *   cat /sys/module/fimc_is/parameters/sensor_test
 *
 * It switches the camera LDOs, the reset line, the sensor clock (MIF) and i2c. The ISP power domain, its clocks, its
 * MMU and the DDK library are not used.
 */
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>

#include "fimc-is-core.h"
#include "fimc-is-device-sensor.h"
#include "fimc-is-device-csi.h"
#include "j3-is-iommu.h"
#include <exynos-fimc-is-module.h>

extern struct device *fimc_is_dev;

static DEFINE_MUTEX(j3_test_lock);
static char j3_test_result[256] = "not run\n";

/* 16-bit register address, big endian data */
static int j3_test_read(struct i2c_client *client, u16 addr, u16 reg, u8 *data, u16 len)
{
	u8 buf[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{ .addr = addr, .len = sizeof(buf), .buf = buf },
		{ .addr = addr, .flags = I2C_M_RD, .len = len, .buf = data },
	};
	int ret = i2c_transfer(client->adapter, msgs, 2);

	return ret == 2 ? 0 : (ret < 0 ? ret : -EIO);
}

static struct fimc_is_module_enum *j3_test_module(struct fimc_is_core *core, struct fimc_is_device_sensor *device,
						  u32 position)
{
	int i, n = atomic_read(&core->resourcemgr.rsccount_module);

	for (i = 0; i < n && i < SENSOR_MAX_ENUM; i++)
		if (device->module_enum[i].pdata && device->module_enum[i].position == position)
			return &device->module_enum[i];
	return NULL;
}

static int j3_sensor_test_set(const char *val, const struct kernel_param *kp)
{
	struct fimc_is_core *core = fimc_is_dev ? dev_get_drvdata(fimc_is_dev) : NULL;
	struct exynos_platform_fimc_is_module *pdata;
	struct fimc_is_device_sensor *device;
	struct fimc_is_module_enum *module;
	int ret, len, off_ret;
	u32 position;
	u8 id[4];

	ret = kstrtou32(val, 0, &position);
	if (ret)
		return ret;
	if (position > 1)
		return -EINVAL;
	if (!j3_camera_enabled || !core)
		return -ENODEV;

	mutex_lock(&j3_test_lock);
	if (atomic_read(&core->rsccount)) {
		ret = -EBUSY;
		goto out;
	}
	device = &core->sensor[position];
	module = test_bit(FIMC_IS_SENSOR_PROBE, &device->state) ? j3_test_module(core, device, position) : NULL;
	if (!module || !module->client) {
		len = scnprintf(j3_test_result, sizeof(j3_test_result), "sensor %u: no %s\n", position,
				module ? "i2c client" : "module");
		ret = -ENODEV;
		goto out;
	}
	pdata = module->pdata;
	len = scnprintf(j3_test_result, sizeof(j3_test_result), "sensor %u at %s 0x%02x:", position,
			dev_name(&module->client->adapter->dev), module->client->addr);

	pr_info("j3_camera: test %u: sensor clock on\n", position);
	ret = device->pdata->mclk_on(&device->pdev->dev, SENSOR_SCENARIO_NORMAL, pdata->mclk_ch);
	if (ret)
		goto out;
	pr_info("j3_camera: test %u: power on\n", position);
	ret = pdata->gpio_cfg(module, SENSOR_SCENARIO_NORMAL, GPIO_SCENARIO_ON);
	if (!ret) {
		usleep_range(5000, 6000);
		pr_info("j3_camera: test %u: read\n", position);
		ret = j3_test_read(module->client, module->client->addr, 0x0000, id, 4);
		if (ret)
			len += scnprintf(j3_test_result + len, sizeof(j3_test_result) - len, " no answer (%d)", ret);
		else
			len += scnprintf(j3_test_result + len, sizeof(j3_test_result) - len,
					 " model %02x%02x revision %02x", id[0], id[1], id[2]);
	} else {
		len += scnprintf(j3_test_result + len, sizeof(j3_test_result) - len, " power on failed (%d)", ret);
	}
	pr_info("j3_camera: test %u: power off\n", position);
	/* also after a failed power on: supplies that are off already are skipped */
	off_ret = pdata->gpio_cfg(module, SENSOR_SCENARIO_NORMAL, GPIO_SCENARIO_OFF);
	device->pdata->mclk_off(&device->pdev->dev, SENSOR_SCENARIO_NORMAL, pdata->mclk_ch);
	len += scnprintf(j3_test_result + len, sizeof(j3_test_result) - len, ", power off %d\n", off_ret);
	pr_info("j3_camera: %s", j3_test_result);
out:
	mutex_unlock(&j3_test_lock);
	return ret;
}

/* J3 raw: state of an open camera: cat /sys/module/fimc_is/parameters/stream_status */
static int j3_stream_status_get(char *buffer, const struct kernel_param *kp)
{
	struct fimc_is_core *core = fimc_is_dev ? dev_get_drvdata(fimc_is_dev) : NULL;
	int i, len = 0;

	if (!j3_camera_enabled || !core)
		return scnprintf(buffer, PAGE_SIZE, "camera off\n");

	len += scnprintf(buffer + len, PAGE_SIZE - len, "users %d, nolib %d, mmu faults %u\n",
			 atomic_read(&core->rsccount), j3is_nolib_now, j3is_iommu_fault_count());
	for (i = 0; i < 2; i++) {
		struct fimc_is_device_sensor *device = &core->sensor[i];
		struct fimc_is_module_enum *module;
		struct fimc_is_device_csi *csi;
		u8 id[4] = {}, frame[2] = {}, mode[2] = {};
		int ret = -ENODEV;

		if (!test_bit(FIMC_IS_SENSOR_PROBE, &device->state) || !test_bit(FIMC_IS_SENSOR_OPEN, &device->state))
			continue;
		if (!mutex_trylock(&device->video.lock)) {
			len += scnprintf(buffer + len, PAGE_SIZE - len, "sensor %d busy\n", i);
			continue;
		}
		csi = v4l2_get_subdevdata(device->subdev_csi);
		module = device->subdev_module ? v4l2_get_subdevdata(device->subdev_module) : NULL;
		if (module && module->client && test_bit(FIMC_IS_SENSOR_GPIO_ON, &device->state)) {
			ret = j3_test_read(module->client, module->client->addr, 0x0000, id, 4);
			if (!ret)
				ret = j3_test_read(module->client, module->client->addr, 0x0005, frame, 1);
			if (!ret)
				ret = j3_test_read(module->client, module->client->addr, 0x0100, mode, 1);
		}
		len += scnprintf(buffer + len, PAGE_SIZE - len,
				 "sensor %d: state %lx, i2c %d, model %02x%02x, sensor frame %02x, streaming %02x; "
				 "csis frames %d, irqs %u, errors %u, error id %x%s\n",
				 i, device->state, ret, id[0], id[1], frame[0], mode[0], atomic_read(&csi->fcount),
				 csi->j3_irqs, csi->j3_errs, csi->error_id, csi->j3_storm ? ", STORM" : "");
		mutex_unlock(&device->video.lock);
	}
	return len;
}

static const struct kernel_param_ops j3_stream_status_ops = {
	.get	= j3_stream_status_get,
};
module_param_cb(stream_status, &j3_stream_status_ops, NULL, 0400);

static int j3_sensor_test_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE, "%s", j3_test_result);
}

static const struct kernel_param_ops j3_sensor_test_ops = {
	.set	= j3_sensor_test_set,
	.get	= j3_sensor_test_get,
};
module_param_cb(sensor_test, &j3_sensor_test_ops, NULL, 0600);
MODULE_PARM_DESC(sensor_test, "write 0 (rear) or 1 (front): power the sensor up, read its ID, power it down");
