// SPDX-License-Identifier: GPL-2.0-only

#include <linux/interrupt.h>
#include <linux/i2c.h>
#include <linux/pm_runtime.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>

#include "aos_mpu6050.h"

static int mpu6050_set_enable(struct iio_dev *indio_dev, bool enable)
{
	struct mpu6050_state *st = iio_priv(indio_dev);
	int ret;

	if (enable) {
		if (!indio_dev->active_scan_mask)
			return -EINVAL;

		st->config.accel_fifo_enable = !!(
			(*indio_dev->active_scan_mask) & SCAN_MASK_3AXIS_ACCEL);
		st->config.temp_fifo_enable =
			test_bit(SCAN_TEMP, indio_dev->active_scan_mask);
		st->config.gyro_fifo_enable = !!(
			(*indio_dev->active_scan_mask) & SCAN_MASK_3AXIS_GYRO);

		ret = pm_runtime_get_sync(&st->client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&st->client->dev);
			st->config.accel_fifo_enable = 0;
			st->config.temp_fifo_enable = 0;
			st->config.gyro_fifo_enable = 0;
			return ret;
		}
	} else {
		st->config.accel_fifo_enable = 0;
		st->config.temp_fifo_enable = 0;
		st->config.gyro_fifo_enable = 0;
	}
	ret = mpu6050_sync_power_config(st);
	if (ret)
		goto err_put;
	ret = mpu6050_sync_fifo_config(st);
	if (ret)
		goto err_put;
	ret = mpu6050_prepare_fifo(st, enable);
	if (ret)
		goto err_put;
	if (!enable)
		pm_runtime_put_autosuspend(&st->client->dev);
	return 0;
err_put:
	if (enable) {
		st->config.accel_fifo_enable = 0;
		st->config.temp_fifo_enable = 0;
		st->config.gyro_fifo_enable = 0;
	}
	pm_runtime_put_autosuspend(&st->client->dev);
	return ret;
}

static int mpu6050_trigger_set_state(struct iio_trigger *trig, bool state)
{
	struct iio_dev *indio_dev = iio_trigger_get_drvdata(trig);
	struct mpu6050_state *st = iio_priv(indio_dev);
	int ret;
	mutex_lock(&st->lock);
	ret = mpu6050_set_enable(indio_dev, state);
	mutex_unlock(&st->lock);
	return ret;
}

static const struct iio_trigger_ops mpu6050_trigger_ops = {
	.set_trigger_state = mpu6050_trigger_set_state,
};

static irqreturn_t mpu6050_irq_timestamp(int irq, void *dev_id)
{
	struct iio_dev *indio_dev = dev_id;
	struct mpu6050_state *st = iio_priv(indio_dev);

	WRITE_ONCE(st->it_timestamp, iio_get_time_ns(indio_dev));
	return IRQ_WAKE_THREAD;
}

static irqreturn_t mpu6050_irq_handler(int irq, void *dev_id)
{
	struct iio_dev *indio_dev = dev_id;
	struct mpu6050_state *st = iio_priv(indio_dev);
	u8 int_status;
	int ret;

	ret = mpu6050_read_reg(st, REG_INT_STATUS, &int_status);
	if (ret) {
		dev_err(&st->client->dev, "failed to read INT_STATUS: %d\n",
			ret);
		return IRQ_HANDLED;
	}

	if (int_status & BIT_FIFO_OFLOW) {
		dev_warn(&st->client->dev, "FIFO overflow, resetting FIFO\n");
		mutex_lock(&st->lock);
		mpu6050_reset_fifo(st);
		mpu6050_sync_fifo_config(st);
		mutex_unlock(&st->lock);
		return IRQ_HANDLED;
	}

	if (int_status & BIT_DATA_RDY)
		iio_trigger_poll_nested(st->trig);

	return IRQ_HANDLED;
}

int mpu6050_probe_trigger(struct iio_dev *indio_dev, int irq_type)
{
	struct mpu6050_state *st = iio_priv(indio_dev);
	int ret;

	st->trig = devm_iio_trigger_alloc(&indio_dev->dev, "%s-dev%d",
					  indio_dev->name,
					  iio_device_id(indio_dev));
	if (!st->trig)
		return -ENOMEM;

	st->trig->dev.parent = &st->client->dev;
	st->trig->ops = &mpu6050_trigger_ops;
	iio_trigger_set_drvdata(st->trig, indio_dev);

	ret = devm_iio_trigger_register(&indio_dev->dev, st->trig);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(&indio_dev->dev, st->irq,
					mpu6050_irq_timestamp,
					mpu6050_irq_handler,
					irq_type | IRQF_ONESHOT, MODULE_NAME,
					indio_dev);
	if (ret) {
		dev_err(&indio_dev->dev, "IRQ request failed: %d\n", ret);
		return ret;
	}
	indio_dev->trig = iio_trigger_get(st->trig);
	return 0;
}
