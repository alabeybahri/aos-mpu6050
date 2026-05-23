#ifndef AOS_MPU6050_H_
#define AOS_MPU6050_H_

#include <linux/i2c.h>
#include <linux/mutex.h>
#include <linux/iio/iio.h>
#include <linux/iio/buffer.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>

#define MODULE_NAME "aos-mpu6050"

#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_FIFO_EN      0x23
#define REG_INT_PIN_CFG  0x37
#define REG_INT_ENABLE   0x38
#define REG_INT_STATUS   0x3A
#define REG_ACCEL_XOUT_H 0x3B
#define REG_TEMP_OUT_H   0x41
#define REG_TEMP_OUT_L   0x42
#define REG_GYRO_XOUT_H  0x43
#define REG_USER_CTRL    0x6A
#define REG_PWR_MGMT_1   0x6B
#define REG_PWR_MGMT_2   0x6C
#define REG_FIFO_COUNT_H 0x72
#define REG_FIFO_R_W     0x74
#define REG_WHO_AM_I     0x75

#define BIT_TEMP_FIFO_EN  BIT(7)
#define BIT_XG_FIFO_EN    BIT(6)
#define BIT_YG_FIFO_EN    BIT(5)
#define BIT_ZG_FIFO_EN    BIT(4)
#define BIT_ACCEL_FIFO_EN BIT(3)
#define BIT_INT_RD_CLEAR  BIT(4)
#define BIT_FIFO_OFLOW    BIT(4)
#define BIT_DATA_RDY      BIT(0)
#define BIT_DEVICE_RESET  BIT(7)
#define BIT_SLEEP         BIT(6)
#define BIT_TEMP_DIS      BIT(3)
#define BIT_STBY_XA       BIT(5)
#define BIT_STBY_YA       BIT(4)
#define BIT_STBY_ZA       BIT(3)
#define BIT_STBY_XG       BIT(2)
#define BIT_STBY_YG       BIT(1)
#define BIT_STBY_ZG       BIT(0)
#define BIT_STBY_ACCEL    (BIT_STBY_XA | BIT_STBY_YA | BIT_STBY_ZA)
#define BIT_STBY_GYRO     (BIT_STBY_XG | BIT_STBY_YG | BIT_STBY_ZG)
#define USER_CTRL_FIFO_EN  BIT(6)
#define USER_CTRL_FIFO_RST BIT(2)
#define CLKSEL_MASK       	0x07
#define WHOAMI_VALUE        0x68
#define WHOAMI_VALUE_SECOND 0x72  /* AZ-delivery MPU-6050 variant */

#define POWER_UP_TIME_MS  100
#define BYTES_PER_3AXIS   6
#define BYTES_FOR_TEMP    2
#define FIFO_SIZE         1024
#define AUTOSUSPEND_DELAY_MS 5000
#define TEMP_OFFSET_RAW   12420
#define TEMP_SCALE_INT    2
#define TEMP_SCALE_MICRO  941176
#define FS_SEL_SHIFT      3

struct mpu6050_chip_config {
	u8 sample_rate_div;
	u8 accel_fs;
	u8 gyro_fs;
	u8 dlpf;
	u8 clksel;
	u8 temp_enable;
	unsigned int accel_fifo_enable : 1;
	unsigned int gyro_fifo_enable  : 1;
	unsigned int temp_fifo_enable  : 1;
};

struct mpu6050_state {
	struct i2c_client        *client;
	struct mutex              lock;
	struct iio_trigger       *trig;
	int                       irq;
	struct mpu6050_chip_config config;
	u8  data[24] __aligned(8);
	s64 it_timestamp;
};

static inline __always_inline u32 mpu6050_base_hz(const struct mpu6050_chip_config *cfg)
{
	return (cfg->dlpf == 0) ? 8000 : 1000;
}

int         mpu6050_read_reg(struct mpu6050_state *st, u8 reg, u8 *val);
int         mpu6050_write_reg(struct mpu6050_state *st, u8 reg, u8 val);
int         mpu6050_read_burst(struct mpu6050_state *st, u8 reg, void *buf, size_t len);
int         mpu6050_chip_init(struct mpu6050_state *st);
int         mpu6050_sync_power_config(struct mpu6050_state *st);
int         mpu6050_sync_sensor_config(struct mpu6050_state *st);
int         mpu6050_sync_timing_config(struct mpu6050_state *st);
int         mpu6050_sync_fifo_config(struct mpu6050_state *st);
int         mpu6050_sync_interrupt_config(struct mpu6050_state *st);
int         mpu6050_prepare_fifo(struct mpu6050_state *st, bool enable);
int         mpu6050_probe_trigger(struct iio_dev *indio_dev, int irq_type);
irqreturn_t mpu6050_read_fifo(int irq, void *p);

static inline int mpu6050_reset_fifo(struct mpu6050_state *st)
{
	int ret;
	u8 val;
	ret = mpu6050_read_reg(st, REG_USER_CTRL, &val);
	if (ret)
		return ret;
	ret = mpu6050_write_reg(st, REG_USER_CTRL,
				(val & ~USER_CTRL_FIFO_EN) | USER_CTRL_FIFO_RST);
	if (ret)
		return ret;
	return mpu6050_write_reg(st, REG_USER_CTRL,
				 (val & ~USER_CTRL_FIFO_RST) | USER_CTRL_FIFO_EN);
}

enum {
	SCAN_ACCEL_X = 0,
	SCAN_ACCEL_Y = 1,
	SCAN_ACCEL_Z = 2,
	SCAN_TEMP = 3,
	SCAN_GYRO_X = 4,
	SCAN_GYRO_Y = 5,
	SCAN_GYRO_Z = 6,
	SCAN_TIMESTAMP = 7,
};

#define SCAN_MASK_3AXIS_ACCEL (BIT(SCAN_ACCEL_X) | BIT(SCAN_ACCEL_Y) | BIT(SCAN_ACCEL_Z))
#define SCAN_MASK_3AXIS_GYRO  (BIT(SCAN_GYRO_X)  | BIT(SCAN_GYRO_Y)  | BIT(SCAN_GYRO_Z))
#define SCAN_MASK_TEMP        (BIT(SCAN_TEMP))

#endif /* AOS_MPU6050_H_ */
