// SPDX-License-Identifier: GPL-2.0
/* MPU6050 教学驱动：通过 IIO Direct Mode 提供三轴加速度。 */
#include <asm/unaligned.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/regmap.h>

#define MPU6050_REG_ACCEL_CONFIG 0x1c
#define MPU6050_REG_ACCEL_XOUT_H 0x3b
#define MPU6050_REG_ACCEL_YOUT_H 0x3d
#define MPU6050_REG_ACCEL_ZOUT_H 0x3f
#define MPU6050_REG_PWR_MGMT_1   0x6b
#define MPU6050_REG_WHO_AM_I     0x75
#define MPU6050_CHIP_ID          0x68
#define MPU6050_SLEEP            BIT(6)

struct edge_mpu6050 {
	struct device *dev;
	struct regmap *regmap;
	unsigned int sleep_before;
	int accel_scale_nano;
};

/* .address 是该轴的高字节寄存器，三个轴共享一个量程比例。 */
#define EDGE_MPU6050_ACCEL(axis, reg) { \
	.type = IIO_ACCEL, \
	.modified = 1, \
	.channel2 = IIO_MOD_ ## axis, \
	.address = (reg), \
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW), \
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE), \
}

static const struct iio_chan_spec edge_mpu6050_channels[] = {
	EDGE_MPU6050_ACCEL(X, MPU6050_REG_ACCEL_XOUT_H),
	EDGE_MPU6050_ACCEL(Y, MPU6050_REG_ACCEL_YOUT_H),
	EDGE_MPU6050_ACCEL(Z, MPU6050_REG_ACCEL_ZOUT_H),
};

/* 读取 IIO 的 sysfs 属性时，IIO 核心用 mask 指定 raw 或 scale。 */
static int edge_mpu6050_read_raw(struct iio_dev *indio_dev,
				const struct iio_chan_spec *channel,
				int *val, int *val2, long mask)
{
	struct edge_mpu6050 *sensor = iio_priv(indio_dev);
	u8 bytes[2];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		/* 连读高低字节，按芯片使用的 16 位大端补码解释。 */
		ret = regmap_bulk_read(sensor->regmap, channel->address,
				       bytes, sizeof(bytes));
		if (ret)
			return ret;

		*val = (s16)get_unaligned_be16(bytes);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* IIO 的加速度单位是 m/s²，val2 用十亿分之一表示。 */
		*val = 0;
		*val2 = sensor->accel_scale_nano;
		return IIO_VAL_INT_PLUS_NANO;
	default:
		return -EINVAL;
	}
}

static const struct iio_info edge_mpu6050_info = {
	.read_raw = edge_mpu6050_read_raw,
};

static const struct regmap_config edge_mpu6050_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MPU6050_REG_WHO_AM_I,
};

/* 在 IIO 注销后执行，恢复绑定前的睡眠位。 */
static void edge_mpu6050_restore_sleep(void *data)
{
	struct edge_mpu6050 *sensor = data;
	int ret;

	ret = regmap_update_bits(sensor->regmap, MPU6050_REG_PWR_MGMT_1,
				 MPU6050_SLEEP, sensor->sleep_before);
	if (ret)
		dev_warn(sensor->dev, "failed to restore sleep state: %d\n", ret);
}

static int edge_mpu6050_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct edge_mpu6050 *sensor;
	unsigned int id, power, accel_config, counts_per_g;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*sensor));
	if (!indio_dev)
		return -ENOMEM;

	sensor = iio_priv(indio_dev);
	sensor->dev = dev;
	sensor->regmap = devm_regmap_init_i2c(client, &edge_mpu6050_regmap);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	ret = regmap_read(sensor->regmap, MPU6050_REG_WHO_AM_I, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read WHO_AM_I\n");
	if (id != MPU6050_CHIP_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected WHO_AM_I 0x%02x\n", id);

	/* 保留硬件已有的量程，从 AFS_SEL 推导每 g 对应的计数。 */
	ret = regmap_read(sensor->regmap, MPU6050_REG_ACCEL_CONFIG, &accel_config);
	if (ret)
		return ret;

	counts_per_g = 16384 >> ((accel_config >> 3) & 0x3);
	sensor->accel_scale_nano = DIV_ROUND_CLOSEST_ULL(9806650000ULL, counts_per_g);

	ret = regmap_read(sensor->regmap, MPU6050_REG_PWR_MGMT_1, &power);
	if (ret)
		return ret;

	sensor->sleep_before = power & MPU6050_SLEEP;
	ret = devm_add_action_or_reset(dev, edge_mpu6050_restore_sleep, sensor);
	if (ret)
		return ret;

	/* 只清除睡眠位，保留同一寄存器里的时钟源等其他配置。 */
	ret = regmap_update_bits(sensor->regmap, MPU6050_REG_PWR_MGMT_1,
				 MPU6050_SLEEP, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to wake sensor\n");
	if (sensor->sleep_before)
		msleep(100);

	indio_dev->name = "edge-mpu6050";
	indio_dev->info = &edge_mpu6050_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = edge_mpu6050_channels;
	indio_dev->num_channels = ARRAY_SIZE(edge_mpu6050_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct i2c_device_id edge_mpu6050_ids[] = {
	{ "edge_mpu6050", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, edge_mpu6050_ids);

static struct i2c_driver edge_mpu6050_driver = {
	.driver = { .name = "edge_mpu6050" },
	.probe_new = edge_mpu6050_probe,
	.id_table = edge_mpu6050_ids,
};
module_i2c_driver(edge_mpu6050_driver);

MODULE_DESCRIPTION("EdgeVision MPU6050 direct-mode IIO accelerometer");
MODULE_LICENSE("GPL");
