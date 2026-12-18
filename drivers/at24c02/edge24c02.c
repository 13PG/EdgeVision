// SPDX-License-Identifier: GPL-2.0
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>

struct edge24c02 {
    struct i2c_client *client;
    struct miscdevice miscdev;
    struct mutex lock;
    struct kref ref;
};

static int edge24c02_read_byte(struct i2c_client *client, u8 offset, u8 *value)
{
    struct i2c_msg msgs[] = {
        { .addr = client->addr, .flags = 0,        .len = 1, .buf = &offset },
        { .addr = client->addr, .flags = I2C_M_RD, .len = 1, .buf = value },
    };
    int ret;

    /* 先发 EEPROM 偏移，再在同一个组合事务里读一个字节。 */
    ret = i2c_transfer(client->adapter, msgs, 2);
    if (ret == 2)
        return 0;
    return ret < 0 ? ret : -EIO;
}

static void edge24c02_free(struct kref *ref)
{
    struct edge24c02 *chip = container_of(ref, struct edge24c02, ref);

    kfree(chip);
}

static int edge24c02_open(struct inode *inode, struct file *file)
{
    struct miscdevice *miscdev = file->private_data;
    struct edge24c02 *chip = container_of(miscdev, struct edge24c02, miscdev);

    /* 打开的文件持有一份引用，解绑后这份状态仍可安全访问。 */
    kref_get(&chip->ref);
    file->private_data = chip;
    return nonseekable_open(inode, file);
}

static ssize_t edge24c02_read(struct file *file, char __user *buffer,
                              size_t count, loff_t *pos)
{
    struct edge24c02 *chip = file->private_data;
    char text[sizeof("0x00\n")];
    u8 value = 0;
    int ret;

    /* 一行有五个字节。读完返回 EOF，cat 就会退出。 */
    if (!count || *pos >= (loff_t)(sizeof(text) - 1))
        return 0;

    mutex_lock(&chip->lock);
    if (!chip->client) {
        mutex_unlock(&chip->lock);
        return -ENODEV;
    }
    ret = edge24c02_read_byte(chip->client, 0x00, &value);
    mutex_unlock(&chip->lock);
    if (ret)
        return ret;

    ret = scnprintf(text, sizeof(text), "0x%02x\n", value);
    return simple_read_from_buffer(buffer, count, pos, text, ret);
}

static int edge24c02_release(struct inode *inode, struct file *file)
{
    struct edge24c02 *chip = file->private_data;

    kref_put(&chip->ref, edge24c02_free);
    return 0;
}

static const struct file_operations edge24c02_fops = {
    .owner = THIS_MODULE,
    .open = edge24c02_open,
    .read = edge24c02_read,
    .release = edge24c02_release,
    .llseek = no_llseek,
};

static int edge24c02_probe(struct i2c_client *client)
{
    struct edge24c02 *chip;
    u8 value = 0;
    int ret;

    ret = edge24c02_read_byte(client, 0x00, &value);
    if (ret) {
        dev_err(&client->dev, "EEPROM read failed: %d\n", ret);
        return ret;
    }

    chip = kzalloc(sizeof(*chip), GFP_KERNEL);
    if (!chip)
        return -ENOMEM;

    chip->client = client;
    kref_init(&chip->ref);
    mutex_init(&chip->lock);
    chip->miscdev.minor = MISC_DYNAMIC_MINOR;
    chip->miscdev.name = "edge24c02";
    chip->miscdev.fops = &edge24c02_fops;
    chip->miscdev.parent = &client->dev;
    chip->miscdev.mode = 0444;

    ret = misc_register(&chip->miscdev);
    if (ret) {
        kref_put(&chip->ref, edge24c02_free);
        return ret;
    }

    i2c_set_clientdata(client, chip);
    dev_info(&client->dev, "EEPROM[0x00] = 0x%02x, /dev/edge24c02 ready\n",
             value);
    return 0;
}

static int edge24c02_remove(struct i2c_client *client)
{
    struct edge24c02 *chip = i2c_get_clientdata(client);

    misc_deregister(&chip->miscdev);
    mutex_lock(&chip->lock);
    chip->client = NULL;
    mutex_unlock(&chip->lock);
    kref_put(&chip->ref, edge24c02_free);
    return 0;
}

static const struct i2c_device_id edge24c02_ids[] = {
    { "edge24c02", 0 },
    { }
};
MODULE_DEVICE_TABLE(i2c, edge24c02_ids);

static struct i2c_driver edge24c02_driver = {
    .driver = { .name = "edge24c02" },
    .probe_new = edge24c02_probe,
    .remove = edge24c02_remove,
    .id_table = edge24c02_ids,
};

module_i2c_driver(edge24c02_driver);

MODULE_LICENSE("GPL");