// SPDX-License-Identifier: GPL-2.0-only

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/trigger.h>
#include <linux/iio/triggered_buffer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>

#include "aos_mpu6050.h"

int mpu6050_sync_power_config(struct mpu6050_state *st)
{
	u8 pwr1, pwr2;
	int ret;

	pwr1 = st->config.clksel & CLKSEL_MASK;
	if (!st->config.temp_enable && !st->config.temp_fifo_enable)
		pwr1 |= BIT_TEMP_DIS;

	ret = mpu6050_write_reg(st, REG_PWR_MGMT_1, pwr1);
	if (ret)
		return ret;

	pwr2 = 0;
	if (!st->config.accel_fifo_enable && st->config.gyro_fifo_enable)
		pwr2 |= BIT_STBY_ACCEL;
	if (!st->config.gyro_fifo_enable && st->config.accel_fifo_enable)
		pwr2 |= BIT_STBY_GYRO;

	return mpu6050_write_reg(st, REG_PWR_MGMT_2, pwr2);
}

int mpu6050_sync_sensor_config(struct mpu6050_state *st)
{
	int ret;

	ret = mpu6050_write_reg(st, REG_GYRO_CONFIG,
				st->config.gyro_fs << FS_SEL_SHIFT);
	if (ret)
		return ret;

	return mpu6050_write_reg(st, REG_ACCEL_CONFIG,
				 st->config.accel_fs << FS_SEL_SHIFT);
}

int mpu6050_sync_timing_config(struct mpu6050_state *st)
{
	int ret;

	ret = mpu6050_write_reg(st, REG_SMPLRT_DIV, st->config.sample_rate_div);
	if (ret)
		return ret;

	return mpu6050_write_reg(st, REG_CONFIG, st->config.dlpf);
}

int mpu6050_sync_fifo_config(struct mpu6050_state *st)
{
	u8 fifo_en, int_enable;
	int ret;

	fifo_en = 0;
	if (st->config.accel_fifo_enable)
		fifo_en |= BIT_ACCEL_FIFO_EN;
	if (st->config.temp_fifo_enable)
		fifo_en |= BIT_TEMP_FIFO_EN;
	if (st->config.gyro_fifo_enable)
		fifo_en |= BIT_XG_FIFO_EN | BIT_YG_FIFO_EN | BIT_ZG_FIFO_EN;

	ret = mpu6050_write_reg(st, REG_FIFO_EN, fifo_en);
	if (ret)
		return ret;

	int_enable = 0;
	if (st->config.accel_fifo_enable || st->config.gyro_fifo_enable ||
	    st->config.temp_fifo_enable)
		int_enable = BIT_DATA_RDY | BIT_FIFO_OFLOW;

	return mpu6050_write_reg(st, REG_INT_ENABLE, int_enable);
}

int mpu6050_sync_interrupt_config(struct mpu6050_state *st)
{
	return mpu6050_write_reg(st, REG_INT_PIN_CFG, BIT_INT_RD_CLEAR);
}

static const int accel_scale[][2] = {
	{ 0, 598 },
	{ 0, 1197 },
	{ 0, 2394 },
	{ 0, 4788 },
};
static const int gyro_scale[][2] = {
	{ 0, 133 },
	{ 0, 266 },
	{ 0, 533 },
	{ 0, 1065 },
};

/* fallback config in case of DTO parsing failure */
static const struct mpu6050_chip_config chip_config = {
	.sample_rate_div = 9,
	.accel_fs = 0,
	.gyro_fs = 0,
	.dlpf = 1,
	.clksel = 1,
	.temp_enable = 1,
	.temp_fifo_enable = 0,
	.accel_fifo_enable = 0,
	.gyro_fifo_enable = 0,
};

static struct mpu6050_chip_config mpu6050_parse_dt_config(struct device *dev)
{
	struct mpu6050_chip_config config = chip_config;
	struct device_node *np = dev->of_node;

	if (!np)
		return config;

	of_property_read_u8(np, "sample-rate-divisor", &config.sample_rate_div);
	of_property_read_u8(np, "accel-range", &config.accel_fs);
	of_property_read_u8(np, "gyro-range", &config.gyro_fs);
	of_property_read_u8(np, "lowpass-filter", &config.dlpf);
	of_property_read_u8(np, "clock-source", &config.clksel);
	of_property_read_u8(np, "enable-temperature", &config.temp_enable);

	return config;
}

static const unsigned long scan_masks[] = {
	SCAN_MASK_3AXIS_ACCEL,
	SCAN_MASK_3AXIS_GYRO,
	SCAN_MASK_3AXIS_ACCEL | SCAN_MASK_TEMP,
	SCAN_MASK_3AXIS_GYRO | SCAN_MASK_TEMP,
	SCAN_MASK_3AXIS_ACCEL | SCAN_MASK_3AXIS_GYRO | SCAN_MASK_TEMP,
	0,
};

int mpu6050_read_reg(struct mpu6050_state *st, u8 reg, u8 *val)
{
	int ret;

	ret = i2c_smbus_read_byte_data(st->client, reg);
	if (ret < 0)
		return ret;
	*val = (u8)ret;
	return 0;
}

int mpu6050_write_reg(struct mpu6050_state *st, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(st->client, reg, val);
}

int mpu6050_read_burst(struct mpu6050_state *st, u8 reg, void *buf, size_t len)
{
	struct i2c_msg msgs[2] = {
		{ .addr = st->client->addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = st->client->addr,
		  .flags = I2C_M_RD,
		  .len = len,
		  .buf = buf },
	};
	int ret = i2c_transfer(st->client->adapter, msgs, ARRAY_SIZE(msgs));

	return (ret == ARRAY_SIZE(msgs)) ? 0 : (ret < 0 ? ret : -EIO);
}

int mpu6050_prepare_fifo(struct mpu6050_state *st, bool enable)
{
	int ret;

	if (enable) {
		ret = mpu6050_write_reg(st, REG_USER_CTRL, USER_CTRL_FIFO_RST);
		if (ret)
			return ret;
	}

	return mpu6050_write_reg(st, REG_USER_CTRL,
				 enable ? USER_CTRL_FIFO_EN : 0);
}

int mpu6050_chip_init(struct mpu6050_state *st)
{
	u8 val;
	int ret;

	ret = mpu6050_write_reg(st, REG_PWR_MGMT_1, BIT_DEVICE_RESET);
	if (ret)
		return ret;
	msleep(POWER_UP_TIME_MS);

	ret = mpu6050_read_reg(st, REG_WHO_AM_I, &val);
	if (ret)
		return ret;
	if (val != WHOAMI_VALUE && val != WHOAMI_VALUE_SECOND) {
		dev_err(&st->client->dev, "unexpected WHO_AM_I 0x%02x\n", val);
		return -ENODEV;
	}

	val = st->config.clksel & CLKSEL_MASK;
	if (!st->config.temp_enable && !st->config.temp_fifo_enable)
		val |= BIT_TEMP_DIS;

	ret = mpu6050_write_reg(st, REG_PWR_MGMT_1, val);
	if (ret)
		return ret;

	val = 0;
	if (!st->config.accel_fifo_enable && st->config.gyro_fifo_enable)
		val |= BIT_STBY_ACCEL;
	if (!st->config.gyro_fifo_enable && st->config.accel_fifo_enable)
		val |= BIT_STBY_GYRO;

	ret = mpu6050_write_reg(st, REG_PWR_MGMT_2, val);
	if (ret)
		return ret;

	ret = mpu6050_write_reg(st, REG_GYRO_CONFIG,
				st->config.gyro_fs << FS_SEL_SHIFT);
	if (ret)
		return ret;
	ret = mpu6050_write_reg(st, REG_ACCEL_CONFIG,
				st->config.accel_fs << FS_SEL_SHIFT);
	if (ret)
		return ret;

	ret = mpu6050_write_reg(st, REG_SMPLRT_DIV, st->config.sample_rate_div);
	if (ret)
		return ret;
	ret = mpu6050_write_reg(st, REG_CONFIG, st->config.dlpf);
	if (ret)
		return ret;

	ret = mpu6050_write_reg(st, REG_INT_PIN_CFG, BIT_INT_RD_CLEAR);
	if (ret)
		return ret;

	ret = mpu6050_write_reg(st, REG_FIFO_EN, 0);
	if (ret)
		return ret;

	return mpu6050_write_reg(st, REG_INT_ENABLE, 0);
}

#define SENSOR_CHAN(_type, _axis, _idx)                               \
	{                                                             \
		.type = _type,                                        \
		.modified = 1,                                        \
		.channel2 = IIO_MOD_##_axis,                          \
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),         \
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE), \
		.scan_index = _idx,                                   \
		.scan_type = { .sign = 's',                           \
			       .realbits = 16,                        \
			       .storagebits = 16,                     \
			       .endianness = IIO_BE },                \
	}

#define ACCEL_CHAN(_axis, _idx) SENSOR_CHAN(IIO_ACCEL, _axis, _idx)
#define GYRO_CHAN(_axis, _idx) SENSOR_CHAN(IIO_ANGL_VEL, _axis, _idx)

static const struct iio_chan_spec mpu6050_channels[] = {
	IIO_CHAN_SOFT_TIMESTAMP(SCAN_TIMESTAMP),
	ACCEL_CHAN(X, SCAN_ACCEL_X),
	ACCEL_CHAN(Y, SCAN_ACCEL_Y),
	ACCEL_CHAN(Z, SCAN_ACCEL_Z),
	{
		.type = IIO_TEMP,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_OFFSET),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),
		.scan_index = SCAN_TEMP,
		.scan_type = { .sign = 's',
			       .realbits = 16,
			       .storagebits = 16,
			       .endianness = IIO_BE },
	},
	GYRO_CHAN(X, SCAN_GYRO_X),
	GYRO_CHAN(Y, SCAN_GYRO_Y),
	GYRO_CHAN(Z, SCAN_GYRO_Z),
};

static int mpu6050_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan, int *val,
			    int *val2, long mask)
{
	struct mpu6050_state *st = iio_priv(indio_dev);
	__be16 raw;
	int ret;

	ret = iio_device_claim_direct_mode(indio_dev);
	if (ret)
		return ret;

	ret = pm_runtime_get_sync(&st->client->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(&st->client->dev);
		goto out;
	}

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		mutex_lock(&st->lock);
		if (chan->type == IIO_ACCEL)
			ret = mpu6050_read_burst(
				st, REG_ACCEL_XOUT_H + chan->scan_index * 2,
				&raw, sizeof(raw));
		else if (chan->type == IIO_ANGL_VEL)
			ret = mpu6050_read_burst(
				st,
				REG_GYRO_XOUT_H +
					(chan->scan_index - SCAN_GYRO_X) * 2,
				&raw, sizeof(raw));
		else /* IIO_TEMP */
			ret = mpu6050_read_burst(st, REG_TEMP_OUT_H, &raw,
						 sizeof(raw));
		mutex_unlock(&st->lock);
		if (ret)
			goto pm_out;
		*val = (s16)be16_to_cpu(raw);
		*val2 = 0;
		ret = IIO_VAL_INT;
		goto pm_out;

	case IIO_CHAN_INFO_OFFSET:
		if (chan->type == IIO_TEMP) {
			*val = TEMP_OFFSET_RAW;
			*val2 = 0;
			ret = IIO_VAL_INT;
		} else {
			ret = -EINVAL;
		}
		goto pm_out;

	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_ACCEL) {
			u8 fs = READ_ONCE(st->config.accel_fs);
			*val = accel_scale[fs][0];
			*val2 = accel_scale[fs][1];
		} else if (chan->type == IIO_ANGL_VEL) {
			u8 fs = READ_ONCE(st->config.gyro_fs);
			*val = gyro_scale[fs][0];
			*val2 = gyro_scale[fs][1];
		} else { /* IIO_TEMP */
			*val = TEMP_SCALE_INT;
			*val2 = TEMP_SCALE_MICRO;
		}
		ret = IIO_VAL_INT_PLUS_MICRO;
		goto pm_out;

	default:
		ret = -EINVAL;
	}

pm_out:
	pm_runtime_put_autosuspend(&st->client->dev);
out:
	iio_device_release_direct_mode(indio_dev);
	return ret;
}

static int mpu6050_read_avail(struct iio_dev *indio_dev,
			      struct iio_chan_spec const *chan,
			      const int **vals, int *type, int *length,
			      long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_ACCEL) {
			*vals = (const int *)accel_scale;
			*length = ARRAY_SIZE(accel_scale) * 2;
		} else if (chan->type == IIO_ANGL_VEL) {
			*vals = (const int *)gyro_scale;
			*length = ARRAY_SIZE(gyro_scale) * 2;
		} else {
			return -EINVAL;
		}
		*type = IIO_VAL_INT_PLUS_MICRO;
		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

static int mpu6050_write_raw_get_fmt(struct iio_dev *indio_dev,
				     struct iio_chan_spec const *chan,
				     long mask)
{
	return IIO_VAL_INT_PLUS_MICRO;
}

static int mpu6050_write_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan, int val,
			     int val2, long mask)
{
	struct mpu6050_state *st = iio_priv(indio_dev);
	unsigned int i;
	int ret;

	ret = iio_device_claim_direct_mode(indio_dev);
	if (ret)
		return ret;

	ret = pm_runtime_get_sync(&st->client->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(&st->client->dev);
		goto out;
	}

	mutex_lock(&st->lock);
	ret = -EINVAL;

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_ACCEL) {
			for (i = 0; i < ARRAY_SIZE(accel_scale); i++) {
				if (val != accel_scale[i][0] ||
				    val2 != accel_scale[i][1])
					continue;
				u8 old = st->config.accel_fs;
				WRITE_ONCE(st->config.accel_fs, (u8)i);
				ret = mpu6050_sync_sensor_config(st);
				if (ret)
					WRITE_ONCE(st->config.accel_fs, old);
				break;
			}
		} else if (chan->type == IIO_ANGL_VEL) {
			for (i = 0; i < ARRAY_SIZE(gyro_scale); i++) {
				if (val != gyro_scale[i][0] ||
				    val2 != gyro_scale[i][1])
					continue;
				u8 old = st->config.gyro_fs;
				WRITE_ONCE(st->config.gyro_fs, (u8)i);
				ret = mpu6050_sync_sensor_config(st);
				if (ret)
					WRITE_ONCE(st->config.gyro_fs, old);
				break;
			}
		}
		break;
	default:
		break;
	}

	mutex_unlock(&st->lock);
	pm_runtime_put_autosuspend(&st->client->dev);
out:
	iio_device_release_direct_mode(indio_dev);
	return ret;
}

static ssize_t clock_source_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct mpu6050_state *st = iio_priv(dev_to_iio_dev(dev));

	return sysfs_emit(buf, "%u\n", st->config.clksel);
}

static ssize_t clock_source_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct mpu6050_state *st = iio_priv(indio_dev);
	unsigned int clksel;
	int ret;

	if (kstrtouint(buf, 10, &clksel) || clksel > 5)
		return -EINVAL;

	ret = iio_device_claim_direct_mode(indio_dev);
	if (ret)
		return ret;

	ret = pm_runtime_get_sync(&st->client->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(&st->client->dev);
		goto out;
	}

	mutex_lock(&st->lock);
	{
		u8 old = st->config.clksel;
		st->config.clksel = clksel;
		ret = mpu6050_sync_power_config(st);
		if (ret)
			st->config.clksel = old;
	}
	mutex_unlock(&st->lock);
	pm_runtime_put_autosuspend(&st->client->dev);
out:
	iio_device_release_direct_mode(indio_dev);
	return ret ? ret : len;
}

static ssize_t dlpf_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct mpu6050_state *st = iio_priv(dev_to_iio_dev(dev));

	return sysfs_emit(buf, "%u\n", st->config.dlpf);
}

static ssize_t dlpf_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct mpu6050_state *st = iio_priv(indio_dev);
	unsigned int dlpf;
	int ret;

	if (kstrtouint(buf, 10, &dlpf) || dlpf > 6)
		return -EINVAL;

	ret = iio_device_claim_direct_mode(indio_dev);
	if (ret)
		return ret;

	ret = pm_runtime_get_sync(&st->client->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(&st->client->dev);
		goto out;
	}

	mutex_lock(&st->lock);
	{
		u8 old = st->config.dlpf;
		st->config.dlpf = dlpf;
		ret = mpu6050_sync_timing_config(st);
		if (ret)
			st->config.dlpf = old;
	}
	mutex_unlock(&st->lock);
	pm_runtime_put_autosuspend(&st->client->dev);
out:
	iio_device_release_direct_mode(indio_dev);
	return ret ? ret : len;
}

static ssize_t temp_enable_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct mpu6050_state *st = iio_priv(dev_to_iio_dev(dev));
	return sysfs_emit(buf, "%u\n", st->config.temp_enable);
}

static ssize_t temp_enable_store(struct device *dev,
				 struct device_attribute *attr, const char *buf,
				 size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct mpu6050_state *st = iio_priv(indio_dev);
	unsigned int val;
	int ret;

	if (kstrtouint(buf, 10, &val) || val > 1)
		return -EINVAL;

	ret = iio_device_claim_direct_mode(indio_dev);
	if (ret)
		return ret;

	ret = pm_runtime_get_sync(&st->client->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(&st->client->dev);
		goto out;
	}

	mutex_lock(&st->lock);
	{
		unsigned int old = st->config.temp_enable;
		st->config.temp_enable = val;
		ret = mpu6050_sync_power_config(st);
		if (ret)
			st->config.temp_enable = old;
	}
	mutex_unlock(&st->lock);
	pm_runtime_put_autosuspend(&st->client->dev);
out:
	iio_device_release_direct_mode(indio_dev);
	return ret ? ret : len;
}

static ssize_t sampling_frequency_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct mpu6050_state *st = iio_priv(dev_to_iio_dev(dev));
	u32 hz;

	mutex_lock(&st->lock);
	hz = mpu6050_base_hz(&st->config) / (st->config.sample_rate_div + 1);
	mutex_unlock(&st->lock);
	return sysfs_emit(buf, "%u\n", hz);
}

static ssize_t sampling_frequency_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct mpu6050_state *st = iio_priv(indio_dev);
	unsigned int val;
	u32 base_hz;
	u8 div;
	int ret;

	if (kstrtouint(buf, 10, &val) || val == 0)
		return -EINVAL;

	ret = iio_device_claim_direct_mode(indio_dev);
	if (ret)
		return ret;

	ret = pm_runtime_get_sync(&st->client->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(&st->client->dev);
		goto out;
	}

	mutex_lock(&st->lock);
	base_hz = mpu6050_base_hz(&st->config);
	if ((u32)val > base_hz || (base_hz / (u32)val) - 1 > 255) {
		ret = -EINVAL;
	} else {
		u8 old = st->config.sample_rate_div;
		div = (u8)((base_hz / (u32)val) - 1);
		st->config.sample_rate_div = div;
		ret = mpu6050_sync_timing_config(st);
		if (ret)
			st->config.sample_rate_div = old;
	}
	mutex_unlock(&st->lock);
	pm_runtime_put_autosuspend(&st->client->dev);
out:
	iio_device_release_direct_mode(indio_dev);
	return ret ? ret : len;
}

static IIO_DEVICE_ATTR(clock_source, 0644, clock_source_show,
		       clock_source_store, 0);
static IIO_DEVICE_ATTR(dlpf, 0644, dlpf_show, dlpf_store, 0);
static IIO_DEVICE_ATTR(temp_enable, 0644, temp_enable_show, temp_enable_store,
		       0);
static IIO_DEVICE_ATTR(sampling_frequency, 0644, sampling_frequency_show,
		       sampling_frequency_store, 0);

static struct attribute *mpu6050_attrs[] = {
	&iio_dev_attr_clock_source.dev_attr.attr,
	&iio_dev_attr_dlpf.dev_attr.attr,
	&iio_dev_attr_temp_enable.dev_attr.attr,
	&iio_dev_attr_sampling_frequency.dev_attr.attr,
	NULL,
};

static const struct attribute_group mpu6050_attr_group = {
	.attrs = mpu6050_attrs,
};

static const struct iio_info mpu6050_info = {
	.read_raw = mpu6050_read_raw,
	.read_avail = mpu6050_read_avail,
	.write_raw = mpu6050_write_raw,
	.write_raw_get_fmt = mpu6050_write_raw_get_fmt,
	.attrs = &mpu6050_attr_group,
};

static int mpu6050_runtime_suspend(struct device *dev)
{
	struct mpu6050_state *st = iio_priv(dev_get_drvdata(dev));
	return mpu6050_write_reg(st, REG_PWR_MGMT_1, BIT_SLEEP);
}

static int mpu6050_runtime_resume(struct device *dev)
{
	struct mpu6050_state *st = iio_priv(dev_get_drvdata(dev));
	u8 pwr1;
	int ret;

	pwr1 = st->config.clksel & CLKSEL_MASK;
	if (!st->config.temp_enable && !st->config.temp_fifo_enable)
		pwr1 |= BIT_TEMP_DIS;
	ret = mpu6050_write_reg(st, REG_PWR_MGMT_1, pwr1);
	if (ret)
		return ret;

	msleep(POWER_UP_TIME_MS);
	return 0;
}

static const struct dev_pm_ops mpu6050_pm_ops = { RUNTIME_PM_OPS(
	mpu6050_runtime_suspend, mpu6050_runtime_resume, NULL) };

static int mpu6050_probe(struct i2c_client *client)
{
	struct iio_dev *indio_dev;
	struct mpu6050_state *st;
	int irq_type, ret;

	if (!i2c_check_functionality(client->adapter,
				     I2C_FUNC_SMBUS_BYTE_DATA | I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	indio_dev = devm_iio_device_alloc(&client->dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);
	mutex_init(&st->lock);
	st->client = client;
	st->config = mpu6050_parse_dt_config(&client->dev);
	i2c_set_clientdata(client, indio_dev);

	ret = mpu6050_chip_init(st);
	if (ret) {
		dev_err(&client->dev, "chip init failed: %d\n", ret);
		return ret;
	}

	indio_dev->name = MODULE_NAME;
	indio_dev->info = &mpu6050_info;
	indio_dev->channels = mpu6050_channels;
	indio_dev->num_channels = ARRAY_SIZE(mpu6050_channels);
	indio_dev->available_scan_masks = scan_masks;

	ret = devm_iio_triggered_buffer_setup(&client->dev, indio_dev,
					      iio_pollfunc_store_time,
					      mpu6050_read_fifo, NULL);
	if (ret)
		return ret;

	if (client->irq > 0) {
		st->irq = client->irq;
		irq_type = irq_get_trigger_type(client->irq);
		if (!irq_type)
			irq_type = IRQF_TRIGGER_RISING;
		ret = mpu6050_probe_trigger(indio_dev, irq_type);
		if (ret)
			return ret;
	} else {
		dev_warn(&client->dev, "no IRQ; buffered mode unavailable\n");
	}

	pm_runtime_get_noresume(&client->dev);
	pm_runtime_set_active(&client->dev);
	pm_runtime_enable(&client->dev);
	pm_runtime_set_autosuspend_delay(&client->dev, AUTOSUSPEND_DELAY_MS);
	pm_runtime_use_autosuspend(&client->dev);
	pm_runtime_put_autosuspend(&client->dev);

	ret = devm_iio_device_register(&client->dev, indio_dev);
	if (ret) {
		pm_runtime_disable(&client->dev);
		pm_runtime_dont_use_autosuspend(&client->dev);
		pm_runtime_set_suspended(&client->dev);
		return ret;
	}

	dev_info(&client->dev, "MPU-6050 registered\n");
	return 0;
}

static void mpu6050_remove(struct i2c_client *client)
{
	struct mpu6050_state *st = iio_priv(i2c_get_clientdata(client));

	pm_runtime_get_sync(&client->dev);
	pm_runtime_disable(&client->dev);
	pm_runtime_dont_use_autosuspend(&client->dev);
	pm_runtime_put_noidle(&client->dev);
	mpu6050_write_reg(st, REG_PWR_MGMT_1, BIT_SLEEP);
}

static const struct i2c_device_id mpu6050_id[] = { { "mpu6050", 0 }, {} };
MODULE_DEVICE_TABLE(i2c, mpu6050_id);

static const struct of_device_id mpu6050_of_match[] = {
	{ .compatible = "invensense,mpu6050" },
	{}
};
MODULE_DEVICE_TABLE(of, mpu6050_of_match);

static struct i2c_driver mpu6050_driver = {
    .probe = mpu6050_probe,
    .remove = mpu6050_remove,
    .id_table = mpu6050_id,
    .driver =
        {
            .name = MODULE_NAME,
            .of_match_table = mpu6050_of_match,
            .pm = &mpu6050_pm_ops,
        },
};
module_i2c_driver(mpu6050_driver);

MODULE_AUTHOR("Bahri Alabey & Furkan Bülbül");
MODULE_DESCRIPTION("MPU-6050 IMU IIO driver");
MODULE_LICENSE("GPL");
