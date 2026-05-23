// SPDX-License-Identifier: GPL-2.0-only

#include <linux/interrupt.h>
#include <linux/iio/iio.h>
#include <linux/iio/buffer.h>
#include <linux/iio/trigger_consumer.h>

#include "aos_mpu6050.h"

irqreturn_t mpu6050_read_fifo(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct mpu6050_state *st = iio_priv(indio_dev);
	s64 capture_ts = READ_ONCE(st->it_timestamp);
	s64 period_ns;
	size_t bytes_per_datum = 0;
	size_t nb_samples, i;
	u8 fifo_count_buf[2];
	u16 fifo_count;
	int ret;

	mutex_lock(&st->lock);

	if (!st->config.accel_fifo_enable && !st->config.gyro_fifo_enable &&
	    !st->config.temp_fifo_enable)
		goto end;

	if (st->config.accel_fifo_enable)
		bytes_per_datum += BYTES_PER_3AXIS;
	if (st->config.gyro_fifo_enable)
		bytes_per_datum += BYTES_PER_3AXIS;
	if (st->config.temp_fifo_enable)
		bytes_per_datum += BYTES_FOR_TEMP;

	ret = mpu6050_read_burst(st, REG_FIFO_COUNT_H, fifo_count_buf,
				 sizeof(fifo_count_buf));
	if (ret)
		goto end;

	fifo_count = (u16)fifo_count_buf[0] << 8 | fifo_count_buf[1];

	if (fifo_count >= FIFO_SIZE - bytes_per_datum) {
		dev_warn(&st->client->dev, "FIFO overflow, resetting\n");
		goto flush;
	}

	nb_samples = fifo_count / bytes_per_datum;
	if (!nb_samples)
		goto end;

	period_ns = (s64)(st->config.sample_rate_div + 1) *
		    ((st->config.dlpf == 0) ? 125000LL : 1000000LL);

	for (i = 0; i < nb_samples; i++) {
		u8 fifo_buf[14];
		u8 *dst;
		size_t src_pos;

		ret = mpu6050_read_burst(st, REG_FIFO_R_W, fifo_buf,
					 bytes_per_datum);
		if (ret)
			goto flush;

		dst = st->data;
		src_pos = 0;
		/* data comes in as accel-temp-gyro order */
		if (st->config.accel_fifo_enable) {
			memcpy(dst, fifo_buf, BYTES_PER_3AXIS);
			dst += BYTES_PER_3AXIS;
			src_pos += BYTES_PER_3AXIS;
		}
		if (st->config.temp_fifo_enable) {
			memcpy(dst, fifo_buf + src_pos, BYTES_FOR_TEMP);
			dst += BYTES_FOR_TEMP;
			src_pos += BYTES_FOR_TEMP;
		}
		if (st->config.gyro_fifo_enable) {
			memcpy(dst, fifo_buf + src_pos, BYTES_PER_3AXIS);
		}

		iio_push_to_buffers_with_timestamp(
			indio_dev, st->data,
			capture_ts - (s64)(nb_samples - 1 - i) * period_ns);
	}

end:
	mutex_unlock(&st->lock);
	iio_trigger_notify_done(indio_dev->trig);
	return IRQ_HANDLED;

flush:
	mpu6050_reset_fifo(st);
	mpu6050_sync_fifo_config(st);
	mutex_unlock(&st->lock);
	iio_trigger_notify_done(indio_dev->trig);
	return IRQ_HANDLED;
}
