// SPDX-License-Identifier: GPL-2.0
/*
 * MPU6050 教学驱动：通过 IIO Direct Mode 提供三轴加速度。
 *
 * 板端 deploy/edgevision-imu 先加载模块，再向 I2C 适配器的
 * new_device 写入 "edge_mpu6050 0x68" 来创建 i2c_client。I2C
 * 核心按 id_table 匹配设备，匹配后调用 probe。probe 验证芯片、
 * 读取量程并注册 IIO 设备，应用才能在 sysfs 里读到三轴和比例。
 */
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
/* 芯片身份寄存器的期望值。设备在总线上的地址来自 i2c_client。 */
#define MPU6050_CHIP_ID          0x68
#define MPU6050_SLEEP            BIT(6)

struct edge_mpu6050 {
	/* 每个 IIO 设备各自拥有一份私有状态，由 iio_priv() 取回。 */
	struct device *dev;
	struct regmap *regmap;
	/* 保存绑定前的 SLEEP 位，供解绑和 probe 失败时恢复。 */
	unsigned int sleep_before;
	/* 一个原始计数对应的加速度，单位为 10^-9 m/s²。 */
	int accel_scale_nano;
};

/*
 * modified 和 channel2 让 IIO 核心区分 X/Y/Z 轴。.address 保存
 * 该轴寄存器的起始偏移（高字节），由 read_raw 使用。
 * separate 为每轴创建 in_accel_{x,y,z}_raw 属性。shared_by_type
 * 为 IIO_ACCEL 通道共用一个 in_accel_scale 属性。
 */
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

/*
 * 应用读取 /sys/bus/iio/devices/iio:deviceN 下的属性时，IIO
 * 核心根据属性选择 channel 和 mask，再调用这个回调。
 * val/val2 接收读到的数值，非负返回值告诉 IIO 用哪种格式输出。
 * 读寄存器失败时直接返回负 errno，由读取属性的调用者收到错误。
 */
static int edge_mpu6050_read_raw(struct iio_dev *indio_dev,
				const struct iio_chan_spec *channel,
				int *val, int *val2, long mask)
{
	struct edge_mpu6050 *sensor = iio_priv(indio_dev);
	u8 bytes[2];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		/*
		 * 从该轴的高字节寄存器开始读取两个连续字节。
		 * get_unaligned_be16 负责合并高低字节，转成 s16
		 * 后可正确表示负向加速度。每轴是一次独立读取。
		 */
		ret = regmap_bulk_read(sensor->regmap, channel->address,
				       bytes, sizeof(bytes));
		if (ret)
			return ret;

		*val = (s16)get_unaligned_be16(bytes);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/*
		 * IIO_VAL_INT_PLUS_NANO 表示 val + val2 / 10^9。
		 * 应用用 raw × scale 得到 m/s²。scale 由 probe
		 * 根据量程计算，读取此属性时直接使用缓存值。
		 */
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
	/* 寄存器偏移和单个寄存器的数据均为 8 位。 */
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MPU6050_REG_WHO_AM_I,
};

/*
 * devres 按注册的逆序清理资源。成功绑定后，IIO 设备先注销，
 * 本回调再恢复睡眠位，此时 regmap 和私有数据仍然有效。
 * probe 中途失败时，已注册的清理动作同样会执行。
 */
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

	/*
	 * 为 IIO 设备分配私有数据，再把 regmap 接到 I2C 客户端。
	 * regmap 将寄存器读写转换成总线操作，devm 管理释放。
	 */
	indio_dev = devm_iio_device_alloc(dev, sizeof(*sensor));
	if (!indio_dev)
		return -ENOMEM;

	sensor = iio_priv(indio_dev);
	sensor->dev = dev;
	sensor->regmap = devm_regmap_init_i2c(client, &edge_mpu6050_regmap);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	/*
	 * I2C 名字匹配只决定由谁尝试绑定。读 WHO_AM_I 才能检查
	 * 器件是否应答、返回的芯片标识是否符合预期。
	 */
	ret = regmap_read(sensor->regmap, MPU6050_REG_WHO_AM_I, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read WHO_AM_I\n");
	if (id != MPU6050_CHIP_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected WHO_AM_I 0x%02x\n", id);

	/*
	 * 保留当前量程。ACCEL_CONFIG 的位 [4:3] 是 AFS_SEL。
	 * 编码 0~3 对应 ±2/4/8/16 g，灵敏度依次为
	 * 16384/8192/4096/2048 LSB/g。以 1 g = 9.80665 m/s²
	 * 计算每个计数的比例，用整数纳单位保存。
	 */
	ret = regmap_read(sensor->regmap, MPU6050_REG_ACCEL_CONFIG, &accel_config);
	if (ret)
		return ret;

	counts_per_g = 16384 >> ((accel_config >> 3) & 0x3);
	sensor->accel_scale_nano = DIV_ROUND_CLOSEST_ULL(9806650000ULL, counts_per_g);

	ret = regmap_read(sensor->regmap, MPU6050_REG_PWR_MGMT_1, &power);
	if (ret)
		return ret;

	sensor->sleep_before = power & MPU6050_SLEEP;
	/* 先登记恢复动作，再改硬件。登记失败时立即调用恢复函数。 */
	ret = devm_add_action_or_reset(dev, edge_mpu6050_restore_sleep, sensor);
	if (ret)
		return ret;

	/* 唤醒芯片，方便芯片从低功耗模型醒来。只清除睡眠位，保留同一寄存器里的时钟源等其他配置。 */
	ret = regmap_update_bits(sensor->regmap, MPU6050_REG_PWR_MGMT_1,
				 MPU6050_SLEEP, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to wake sensor\n");
	/* 从睡眠唤醒时等待芯片稳定，再开放读取接口。 */
	if (sensor->sleep_before)
		msleep(100);

	/*
	 * IIO 的 name 属性使用连字符，供应用在 iio:deviceN 中
	 * 找到本设备。它与 I2C 匹配使用的下划线名字用途不同。
	 * Direct Mode 让用户态按需读属性。此驱动未配置 IIO
	 * buffer、trigger 或中断采样。
	 */
	indio_dev->name = "edge-mpu6050";
	indio_dev->info = &edge_mpu6050_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = edge_mpu6050_channels;
	indio_dev->num_channels = ARRAY_SIZE(edge_mpu6050_channels);

	/* 所有硬件初始化成功后，再注册 IIO 设备并发布读取属性。 */
	return devm_iio_device_register(dev, indio_dev);
}

/* 这里的名字必须和 new_device 传入的设备类型一致。 */
static const struct i2c_device_id edge_mpu6050_ids[] = {
	{ "edge_mpu6050", 0 },
	{ }
};
/* 导出 I2C 模块别名，供模块工具按设备标识查找驱动。 */
MODULE_DEVICE_TABLE(i2c, edge_mpu6050_ids);

static struct i2c_driver edge_mpu6050_driver = {
	.driver = { .name = "edge_mpu6050" },
	.probe_new = edge_mpu6050_probe,
	.id_table = edge_mpu6050_ids,
};
/* 生成模块的加载、卸载入口，负责向 I2C 核心注册和注销驱动。 */
module_i2c_driver(edge_mpu6050_driver);

MODULE_DESCRIPTION("EdgeVision MPU6050 direct-mode IIO accelerometer");
MODULE_LICENSE("GPL");


/*
你可以先写下面六条注释，再逐条填代码。不同芯片、不同子系统会替换具体 API。

1. 接收总线传来的设备对象，确定硬件访问入口。
2. 准备每台设备自己的状态，申请需要的资源。
3. 访问硬件，确认设备可以正常通信、型号符合预期。
4. 配置硬件。修改需要恢复的状态前，先安排清理动作。
5. 填好回调和设备描述，最后注册国内核子系统。
6. 成功返回 0，失败返回负错误码。

判断某个变量该放哪儿，有一个很实用的问题：probe() 返回以后，其他回调还需要它吗？ 
id 只用来确认芯片身份，用局部变量就够了。
regmap 和 accel_scale_nano 后续要供 read_raw() 使用，
sleep_before 解绑时还要用，
所以这三项要放进 struct edge_mpu6050。想明白这点，就能自己决定下一份驱动的私有结构体该写哪些字段 
*/



应用读取 in_accel_x_raw
  → IIO 调用 edge_mpu6050_read_raw()，传入 X 轴和 RAW
  → 驱动用 iio_priv() 找回 probe 阶段保存的 sensor
  → 用 sensor->regmap 从 X 轴起始寄存器 0x3b 读取两个字节
  → 合成一个有符号 16 位数，交回 IIO
  → IIO 把数值以文本形式交给应用