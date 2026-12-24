// SPDX-License-Identifier: GPL-2.0-only
/*
 * NCI driver for Broadcom BCM2079x NFC controllers connected over I2C
 */

#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <net/nfc/nci_core.h>

#define BCM2079X_PKT_HCI_CMD		0x01
#define BCM2079X_PKT_HCI_EVT		0x04
#define BCM2079X_PKT_NCI		0x10
#define BCM2079X_PKT_HDR_LEN		4

#define BCM2079X_HCI_EVT_CMD_COMPLETE	0x0e
#define BCM2079X_HCI_WRITE_SLEEP_MODE	0xfc27
#define BCM2079X_SLEEP_MODE_I2C		0x08
#define BCM2079X_IRQ_ACTIVE_HIGH	0x01

#define BCM2079X_OID_GET_BUILD_INFO	0x04
#define BCM2079X_OID_SET_XTAL		0x1d
#define BCM2079X_OID_GET_PATCH_VERSION	0x2d

#define BCM2079X_HW_ID_OFFSET		24
#define BCM2079X_HW_ID_GEN		GENMASK(31, 12)
#define BCM2079X_HW_ID_20795		0x20795000

#define BCM2079X_XTAL_26MHZ_INDEX	5
#define BCM2079X_XTAL_26MHZ_KHZ		26000

#define BCM2079X_POWER_OFF_MS		10
#define BCM2079X_POWER_ON_MS		50
#define BCM2079X_WAKE_MS		20
#define BCM2079X_WRITE_GAP_US		5000
#define BCM2079X_IDLE_MS		100
#define BCM2079X_RESPONSE_MS		1000

#define BCM2079X_NFC_PROTOCOLS	(NFC_PROTO_JEWEL_MASK | \
				 NFC_PROTO_MIFARE_MASK | \
				 NFC_PROTO_FELICA_MASK | \
				 NFC_PROTO_ISO14443_MASK | \
				 NFC_PROTO_ISO14443_B_MASK | \
				 NFC_PROTO_NFC_DEP_MASK)

struct bcm2079x_patch_info {
	__le16 project_id;
	u8 reserved;
	u8 chip_len;
	u8 chip[16];
	__le16 major;
	__le16 minor;
	__le16 max_size;
	__le16 patch_max_size;
	__le16 lpm_size;
	__le16 fpm_size;
	u8 lpm_bad;
	u8 fpm_bad;
	u8 nvm_type;
} __packed;

struct bcm2079x {
	struct i2c_client *client;
	struct nci_dev *ndev;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *wake_gpio;
	struct mutex lock; /* serializes I2C packets and the wake line */
	struct delayed_work snooze_work;
	struct completion reset_done;
	struct completion hci_done;
	ktime_t next_write;
	u32 hw_id;
	u8 hci_status;
	bool snooze;
	u8 *rf_config;
	int rf_config_len;
};

static void bcm2079x_snooze_work(struct work_struct *work)
{
	struct bcm2079x *priv = container_of(work, struct bcm2079x, snooze_work.work);

	guard(mutex)(&priv->lock);

	if (priv->snooze)
		gpiod_set_value_cansleep(priv->wake_gpio, 0);
}

static void bcm2079x_wake(struct bcm2079x *priv)
{
	if (!priv->snooze)
		return;

	if (!gpiod_get_value_cansleep(priv->wake_gpio)) {
		gpiod_set_value_cansleep(priv->wake_gpio, 1);
		msleep(BCM2079X_WAKE_MS);
	}

	mod_delayed_work(system_percpu_wq, &priv->snooze_work,
			 msecs_to_jiffies(BCM2079X_IDLE_MS));
}

static int bcm2079x_write(struct bcm2079x *priv, const u8 *buf, int len)
{
	s64 delay;
	int ret;

	guard(mutex)(&priv->lock);

	bcm2079x_wake(priv);

	delay = ktime_us_delta(priv->next_write, ktime_get());
	if (delay > 0)
		usleep_range(delay, delay + 500);

	ret = i2c_master_send(priv->client, buf, len);
	priv->next_write = ktime_add_us(ktime_get(), BCM2079X_WRITE_GAP_US);

	if (ret < 0)
		return ret;

	return ret == len ? 0 : -EIO;
}

static int bcm2079x_recv(struct bcm2079x *priv, u8 *buf, int len)
{
	int ret = i2c_master_recv(priv->client, buf, len);

	if (ret < 0)
		return ret;

	return ret == len ? 0 : -EIO;
}

static int bcm2079x_read_nci(struct bcm2079x *priv, const u8 *hdr)
{
	struct sk_buff *skb;
	u8 len = nci_plen(hdr);
	int ret;

	skb = nci_skb_alloc(priv->ndev, NCI_CTRL_HDR_SIZE + len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;

	skb_put_data(skb, hdr, NCI_CTRL_HDR_SIZE);

	if (len) {
		ret = bcm2079x_recv(priv, skb_put(skb, len), len);
		if (ret) {
			kfree_skb(skb);
			return ret;
		}
	}

	if (nci_mt(hdr) == NCI_MT_NTF_PKT && nci_opcode(hdr) == NCI_OP_CORE_RESET_NTF)
		complete(&priv->reset_done);

	nci_recv_frame(priv->ndev, skb);

	return 0;
}

static int bcm2079x_read_hci_event(struct bcm2079x *priv, const u8 *hdr)
{
	u8 event = hdr[0];
	u8 len = hdr[1];
	u8 buf[U8_MAX];
	int ret;

	if (!len)
		return 0;

	buf[0] = hdr[2];

	if (len > 1) {
		ret = bcm2079x_recv(priv, buf + 1, len - 1);
		if (ret)
			return ret;
	}

	if (event == BCM2079X_HCI_EVT_CMD_COMPLETE && len >= 4 &&
	    get_unaligned_le16(buf + 1) == BCM2079X_HCI_WRITE_SLEEP_MODE) {
		priv->hci_status = buf[3];
		complete(&priv->hci_done);
	}

	return 0;
}

static int bcm2079x_read(struct bcm2079x *priv)
{
	u8 hdr[BCM2079X_PKT_HDR_LEN];
	int ret;

	guard(mutex)(&priv->lock);

	ret = bcm2079x_recv(priv, hdr, sizeof(hdr));
	if (ret)
		return ret;

	switch (hdr[0]) {
	case BCM2079X_PKT_NCI:
		return bcm2079x_read_nci(priv, hdr + 1);
	case BCM2079X_PKT_HCI_EVT:
		return bcm2079x_read_hci_event(priv, hdr + 1);
	default:
		return -EBADMSG;
	}
}

static irqreturn_t bcm2079x_irq_thread(int irq, void *data)
{
	struct bcm2079x *priv = data;
	int ret;

	ret = bcm2079x_read(priv);
	if (ret) {
		dev_err_ratelimited(&priv->client->dev, "failed to read a packet: %d\n", ret);
		msleep(BCM2079X_POWER_OFF_MS);
	}

	return IRQ_HANDLED;
}

static int bcm2079x_open(struct nci_dev *ndev)
{
	struct bcm2079x *priv = nci_get_drvdata(ndev);

	msleep(BCM2079X_POWER_OFF_MS);
	gpiod_set_value_cansleep(priv->enable_gpio, 1);
	msleep(BCM2079X_POWER_ON_MS);
	enable_irq(priv->client->irq);

	return 0;
}

static int bcm2079x_close(struct nci_dev *ndev)
{
	struct bcm2079x *priv = nci_get_drvdata(ndev);

	scoped_guard(mutex, &priv->lock) {
		priv->snooze = false;
		gpiod_set_value_cansleep(priv->wake_gpio, 1);
	}

	cancel_delayed_work_sync(&priv->snooze_work);
	disable_irq(priv->client->irq);
	msleep(BCM2079X_POWER_OFF_MS);
	gpiod_set_value_cansleep(priv->enable_gpio, 0);

	return 0;
}

static int bcm2079x_send(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct bcm2079x *priv = nci_get_drvdata(ndev);
	int ret;

	*(u8 *)skb_push(skb, 1) = BCM2079X_PKT_NCI;

	ret = bcm2079x_write(priv, skb->data, skb->len);
	if (ret) {
		dev_err(&priv->client->dev, "failed to write a packet: %d\n", ret);
		kfree_skb(skb);
		return ret;
	}

	consume_skb(skb);

	return 0;
}

static int bcm2079x_set_xtal(struct bcm2079x *priv)
{
	u8 cmd[3] = { BCM2079X_XTAL_26MHZ_INDEX };
	int ret;

	put_unaligned_le16(BCM2079X_XTAL_26MHZ_KHZ, cmd + 1);
	reinit_completion(&priv->reset_done);

	ret = nci_prop_cmd(priv->ndev, BCM2079X_OID_SET_XTAL, sizeof(cmd), cmd);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&priv->reset_done,
					 msecs_to_jiffies(BCM2079X_RESPONSE_MS)))
		dev_warn(&priv->client->dev, "no reset after setting the crystal frequency\n");

	return 0;
}

static int bcm2079x_enable_snooze(struct bcm2079x *priv)
{
	u8 cmd[16] = {
		BCM2079X_PKT_HCI_CMD,
		BCM2079X_HCI_WRITE_SLEEP_MODE & 0xff,
		BCM2079X_HCI_WRITE_SLEEP_MODE >> 8,
		12,
		BCM2079X_SLEEP_MODE_I2C,
		[8] = BCM2079X_IRQ_ACTIVE_HIGH,
	};
	int ret;

	reinit_completion(&priv->hci_done);

	ret = bcm2079x_write(priv, cmd, sizeof(cmd));
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&priv->hci_done, msecs_to_jiffies(BCM2079X_RESPONSE_MS)))
		return -ETIMEDOUT;

	if (priv->hci_status)
		return -EIO;

	guard(mutex)(&priv->lock);

	priv->snooze = true;
	bcm2079x_wake(priv);

	return 0;
}

static int bcm2079x_init(struct nci_dev *ndev)
{
	struct bcm2079x *priv = nci_get_drvdata(ndev);
	int ret;

	priv->hw_id = 0;

	ret = nci_prop_cmd(ndev, BCM2079X_OID_GET_BUILD_INFO, 0, NULL);
	if (ret)
		return ret;

	if ((priv->hw_id & BCM2079X_HW_ID_GEN) == BCM2079X_HW_ID_20795) {
		ret = bcm2079x_set_xtal(priv);
		if (ret)
			return ret;
	}

	ret = nci_prop_cmd(ndev, BCM2079X_OID_GET_PATCH_VERSION, 0, NULL);
	if (ret)
		return ret;

	ret = bcm2079x_enable_snooze(priv);
	if (ret)
		dev_warn(&priv->client->dev, "failed to enable snooze mode: %d\n", ret);

	return 0;
}

static int bcm2079x_post_setup(struct nci_dev *ndev)
{
	struct bcm2079x *priv = nci_get_drvdata(ndev);
	const u8 *tlv = priv->rf_config;
	const u8 *end = tlv + priv->rf_config_len;
	int ret;

	for (; tlv < end; tlv += 2 + tlv[1]) {
		ret = nci_set_config(ndev, tlv[0], tlv[1], tlv + 2);
		if (ret)
			dev_warn(&priv->client->dev, "failed to set RF parameter 0x%02x: %d\n",
				 tlv[0], ret);
	}

	return 0;
}

static int bcm2079x_build_info_rsp(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct bcm2079x *priv = nci_get_drvdata(ndev);

	if (skb->len < BCM2079X_HW_ID_OFFSET + sizeof(__le32)) {
		nci_req_complete(ndev, NCI_STATUS_SYNTAX_ERROR);
		return 0;
	}

	priv->hw_id = get_unaligned_le32(skb->data + BCM2079X_HW_ID_OFFSET);
	if (!(priv->hw_id & GENMASK(31, 28)))
		priv->hw_id <<= 4;

	nci_req_complete(ndev, NCI_STATUS_OK);

	return 0;
}

static int bcm2079x_xtal_rsp(struct nci_dev *ndev, struct sk_buff *skb)
{
	nci_req_complete(ndev, NCI_STATUS_OK);

	return 0;
}

static int bcm2079x_patch_version_rsp(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct bcm2079x *priv = nci_get_drvdata(ndev);
	const struct bcm2079x_patch_info *info = (void *)skb->data;
	struct device *dev = &priv->client->dev;

	if (skb->len < sizeof(*info)) {
		nci_req_complete(ndev, NCI_STATUS_SYNTAX_ERROR);
		return 0;
	}

	dev_info(dev, "BCM%08x, firmware %u.%u\n", priv->hw_id,
		 le16_to_cpu(info->major), le16_to_cpu(info->minor));

	if (!info->fpm_size || info->fpm_bad)
		dev_warn(dev, "no valid firmware in the NVM\n");

	nci_req_complete(ndev, NCI_STATUS_OK);

	return 0;
}

static const struct nci_driver_ops bcm2079x_prop_ops[] = {
	{
		.opcode = nci_opcode_pack(NCI_GID_PROPRIETARY, BCM2079X_OID_GET_BUILD_INFO),
		.rsp = bcm2079x_build_info_rsp,
	},
	{
		.opcode = nci_opcode_pack(NCI_GID_PROPRIETARY, BCM2079X_OID_SET_XTAL),
		.rsp = bcm2079x_xtal_rsp,
	},
	{
		.opcode = nci_opcode_pack(NCI_GID_PROPRIETARY, BCM2079X_OID_GET_PATCH_VERSION),
		.rsp = bcm2079x_patch_version_rsp,
	},
};

static const struct nci_ops bcm2079x_nci_ops = {
	.open = bcm2079x_open,
	.close = bcm2079x_close,
	.init = bcm2079x_init,
	.post_setup = bcm2079x_post_setup,
	.send = bcm2079x_send,
	.prop_ops = bcm2079x_prop_ops,
	.n_prop_ops = ARRAY_SIZE(bcm2079x_prop_ops),
};

static int bcm2079x_parse_rf_config(struct bcm2079x *priv)
{
	struct device *dev = &priv->client->dev;
	int len, pos, ret;

	len = device_property_count_u8(dev, "brcm,rf-config");
	if (len <= 0)
		return 0;

	priv->rf_config = devm_kmalloc(dev, len, GFP_KERNEL);
	if (!priv->rf_config)
		return -ENOMEM;

	ret = device_property_read_u8_array(dev, "brcm,rf-config", priv->rf_config, len);
	if (ret)
		return ret;

	for (pos = 0; pos < len; pos += 2 + priv->rf_config[pos + 1]) {
		if (pos + 2 > len || pos + 2 + priv->rf_config[pos + 1] > len ||
		    priv->rf_config[pos + 1] > NCI_MAX_PARAM_LEN)
			return -EINVAL;
	}

	priv->rf_config_len = len;

	return 0;
}

static int bcm2079x_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct bcm2079x *priv;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->client = client;
	i2c_set_clientdata(client, priv);
	mutex_init(&priv->lock);
	init_completion(&priv->reset_done);
	init_completion(&priv->hci_done);
	INIT_DELAYED_WORK(&priv->snooze_work, bcm2079x_snooze_work);

	ret = bcm2079x_parse_rf_config(priv);
	if (ret)
		return dev_err_probe(dev, ret, "invalid RF configuration\n");

	priv->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(priv->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->enable_gpio),
				     "failed to get the enable GPIO\n");

	priv->wake_gpio = devm_gpiod_get(dev, "wake", GPIOD_OUT_HIGH);
	if (IS_ERR(priv->wake_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->wake_gpio),
				     "failed to get the wake GPIO\n");

	ret = devm_request_threaded_irq(dev, client->irq, NULL, bcm2079x_irq_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "bcm2079x", priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	priv->ndev = nci_allocate_device(&bcm2079x_nci_ops, BCM2079X_NFC_PROTOCOLS, 1, 0);
	if (!priv->ndev)
		return -ENOMEM;

	nci_set_parent_dev(priv->ndev, dev);
	nci_set_drvdata(priv->ndev, priv);

	ret = nci_register_device(priv->ndev);
	if (ret) {
		nci_free_device(priv->ndev);
		return dev_err_probe(dev, ret, "failed to register the NCI device\n");
	}

	return 0;
}

static void bcm2079x_remove(struct i2c_client *client)
{
	struct bcm2079x *priv = i2c_get_clientdata(client);

	nci_unregister_device(priv->ndev);
	nci_free_device(priv->ndev);
}

static const struct of_device_id bcm2079x_of_match[] = {
	{ .compatible = "brcm,bcm20795" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm2079x_of_match);

static struct i2c_driver bcm2079x_driver = {
	.driver = {
		.name = "bcm2079x",
		.of_match_table = bcm2079x_of_match,
	},
	.probe = bcm2079x_probe,
	.remove = bcm2079x_remove,
};
module_i2c_driver(bcm2079x_driver);

MODULE_DESCRIPTION("Broadcom BCM2079x NFC controller driver");
MODULE_LICENSE("GPL");
