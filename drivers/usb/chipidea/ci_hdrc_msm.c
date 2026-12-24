// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2010, Code Aurora Forum. All rights reserved. */

#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/power_supply.h>
#include <linux/usb/chipidea.h>
#include <linux/clk.h>
#include <linux/reset.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/io.h>
#include <linux/reset-controller.h>
#include <linux/extcon.h>
#include <linux/of.h>
#include <linux/ulpi/driver.h>
#include <linux/ulpi/regs.h>

#include "ci.h"

#define HS_PHY_AHB_MODE			0x0098

#define HS_PHY_GENCONFIG		0x009c
#define HS_PHY_TXFIFO_IDLE_FORCE_DIS	BIT(4)

#define HS_PHY_GENCONFIG_2		0x00a0
#define HS_PHY_SESS_VLD_CTRL_EN		BIT(7)
#define HS_PHY_ULPI_TX_PKT_EN_CLR_FIX	BIT(19)

#define HSPHY_SESS_VLD_CTRL		BIT(25)

/* Vendor base starts at 0x200 beyond CI base */
#define HS_PHY_CTRL			0x0040
#define HS_PHY_SEC_CTRL			0x0078
#define HS_PHY_DIG_CLAMP_N		BIT(16)
#define HS_PHY_POR_ASSERT		BIT(0)

#define ULPI_CHG_DET_CTRL		0x84
#define CHG_DET_COMP_EN			BIT(0)
#define CHG_DET_SRC_EN			BIT(1)
#define CHG_DET_SRC_DM			BIT(3)
#define CHG_DET_DCD_EN			BIT(4)
#define CHG_DET_MASK			GENMASK(4, 0)

#define ULPI_CHG_DET_STATUS		0x87
#define CHG_DET_VOUT			BIT(0)
#define CHG_DET_DCD			BIT(1)

#define LINESTATE_MASK			GENMASK(1, 0)
#define LINESTATE_DP			BIT(0)

#define FUNC_CTRL_NONDRIVING		(ULPI_FUNC_CTRL_FULL_SPEED | ULPI_FUNC_CTRL_OPMODE_NONDRIVING | \
					 ULPI_FUNC_CTRL_SUSPENDM)
#define FUNC_CTRL_DP_PULLUP		(ULPI_FUNC_CTRL_FULL_SPEED | ULPI_FUNC_CTRL_OPMODE_NORMAL | \
					 ULPI_FUNC_CTRL_TERMSELECT | ULPI_FUNC_CTRL_SUSPENDM)

#define HVDCP_VBUS_MIN_UV		8000000
#define HVDCP_VBUS_MAX_UV		10500000
#define HVDCP_INPUT_LIMIT_UV		7000000

enum ci_hdrc_msm_charger {
	CHARGER_SDP,
	CHARGER_CDP,
	CHARGER_DCP,
	CHARGER_HVDCP,
};

static const enum power_supply_usb_type ci_hdrc_msm_usb_types[] = {
	[CHARGER_SDP] = POWER_SUPPLY_USB_TYPE_SDP,
	[CHARGER_CDP] = POWER_SUPPLY_USB_TYPE_CDP,
	[CHARGER_DCP] = POWER_SUPPLY_USB_TYPE_DCP,
	[CHARGER_HVDCP] = POWER_SUPPLY_USB_TYPE_DCP,
};

static const char * const ci_hdrc_msm_charger_names[] = {
	[CHARGER_SDP] = "SDP",
	[CHARGER_CDP] = "CDP",
	[CHARGER_DCP] = "DCP",
	[CHARGER_HVDCP] = "HVDCP",
};

static bool hvdcp_9v = true;
module_param(hvdcp_9v, bool, 0644);
MODULE_PARM_DESC(hvdcp_9v, "Request 9V from Quick Charge 2.0 chargers");

struct ci_hdrc_msm {
	struct platform_device *ci;
	struct clk *core_clk;
	struct clk *iface_clk;
	struct clk *fs_clk;
	struct ci_hdrc_platform_data pdata;
	struct reset_controller_dev rcdev;
	bool secondary_phy;
	bool hsic;
	bool hvdcp_active;
	struct iio_channel *vbus;
	void __iomem *base;
};

static int
ci_hdrc_msm_por_reset(struct reset_controller_dev *r, unsigned long id)
{
	struct ci_hdrc_msm *ci_msm = container_of(r, struct ci_hdrc_msm, rcdev);
	void __iomem *addr = ci_msm->base;
	u32 val;

	if (id)
		addr += HS_PHY_SEC_CTRL;
	else
		addr += HS_PHY_CTRL;

	val = readl_relaxed(addr);
	val |= HS_PHY_POR_ASSERT;
	writel(val, addr);
	/*
	 * wait for minimum 10 microseconds as suggested by manual.
	 * Use a slightly larger value since the exact value didn't
	 * work 100% of the time.
	 */
	udelay(12);
	val &= ~HS_PHY_POR_ASSERT;
	writel(val, addr);

	return 0;
}

static const struct reset_control_ops ci_hdrc_msm_reset_ops = {
	.reset = ci_hdrc_msm_por_reset,
};

static bool ci_hdrc_msm_chg_vout(struct ulpi *ulpi)
{
	int status = ulpi_read(ulpi, ULPI_CHG_DET_STATUS);

	return status >= 0 && (status & CHG_DET_VOUT);
}

static void ci_hdrc_msm_chg_source(struct ulpi *ulpi, u8 line)
{
	if (line)
		ulpi_write(ulpi, ULPI_SET(ULPI_CHG_DET_CTRL), line);

	ulpi_write(ulpi, ULPI_SET(ULPI_CHG_DET_CTRL), CHG_DET_SRC_EN);
	ulpi_write(ulpi, ULPI_SET(ULPI_CHG_DET_CTRL), CHG_DET_COMP_EN);
	msleep(50);
}

static void ci_hdrc_msm_chg_reset(struct ulpi *ulpi)
{
	ulpi_write(ulpi, ULPI_CLR(ULPI_CHG_DET_CTRL), CHG_DET_MASK);
	ulpi_write(ulpi, ULPI_FUNC_CTRL, FUNC_CTRL_NONDRIVING);
	ulpi_write(ulpi, ULPI_CLR(ULPI_OTG_CTRL), ULPI_OTG_CTRL_DP_PULLDOWN | ULPI_OTG_CTRL_DM_PULLDOWN);
}

static bool ci_hdrc_msm_chg_contact(struct ulpi *ulpi)
{
	bool contact = false;
	int status, i;

	ulpi_write(ulpi, ULPI_SET(ULPI_CHG_DET_CTRL), CHG_DET_DCD_EN);

	for (i = 0; i < 15 && !contact; i++) {
		msleep(50);

		status = ulpi_read(ulpi, ULPI_CHG_DET_STATUS);
		contact = status >= 0 && (status & CHG_DET_DCD);
	}

	ulpi_write(ulpi, ULPI_CLR(ULPI_CHG_DET_CTRL), CHG_DET_DCD_EN);
	usleep_range(1000, 1200);

	return contact;
}

static enum ci_hdrc_msm_charger ci_hdrc_msm_chg_detect(struct ci_hdrc *ci)
{
	struct ulpi *ulpi = ci->ulpi;
	bool contact, vout;
	int i;

	ci_hdrc_msm_chg_reset(ulpi);
	usleep_range(100, 200);

	for (i = 0; i < 3; i++) {
		contact = ci_hdrc_msm_chg_contact(ulpi);

		ci_hdrc_msm_chg_source(ulpi, 0);
		vout = ci_hdrc_msm_chg_vout(ulpi);
		ulpi_write(ulpi, ULPI_CLR(ULPI_CHG_DET_CTRL), CHG_DET_MASK);
		msleep(20);

		if (contact || vout || !ci->platdata->vbus_extcon.connected)
			break;
	}

	if (!vout)
		return CHARGER_SDP;

	ci_hdrc_msm_chg_source(ulpi, CHG_DET_SRC_DM);
	vout = ci_hdrc_msm_chg_vout(ulpi);
	ulpi_write(ulpi, ULPI_CLR(ULPI_CHG_DET_CTRL), CHG_DET_MASK);
	msleep(20);

	if (!vout)
		return CHARGER_CDP;

	ci_hdrc_msm_chg_source(ulpi, 0);

	if (!ci_hdrc_msm_chg_vout(ulpi))
		return CHARGER_DCP;

	for (i = 0; i < 40 && ci->platdata->vbus_extcon.connected; i++) {
		msleep(50);

		if (ci_hdrc_msm_chg_vout(ulpi))
			continue;

		msleep(20);

		if (!ci_hdrc_msm_chg_vout(ulpi) && ci->platdata->vbus_extcon.connected)
			return CHARGER_HVDCP;
	}

	return CHARGER_DCP;
}

static int ci_hdrc_msm_set_charger(enum power_supply_property psp, int value)
{
	union power_supply_propval val = { .intval = value };
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name("smbb-usbin");
	if (!psy)
		return -ENODEV;

	ret = power_supply_set_property(psy, psp, &val);
	power_supply_put(psy);

	return ret;
}

static int ci_hdrc_msm_request_9v(struct ci_hdrc *ci, struct ci_hdrc_msm *msm_ci)
{
	struct ulpi *ulpi = ci->ulpi;
	int ret, uv, i;

	ulpi_write(ulpi, ULPI_FUNC_CTRL, FUNC_CTRL_DP_PULLUP);
	ret = ulpi_read(ulpi, ULPI_FUNC_CTRL);
	if (ret != FUNC_CTRL_DP_PULLUP)
		return ret < 0 ? ret : -EIO;

	usleep_range(1000, 1200);
	ulpi_write(ulpi, ULPI_CLR(ULPI_CHG_DET_CTRL), CHG_DET_MASK);
	ulpi_write(ulpi, ULPI_SET(ULPI_CHG_DET_CTRL), CHG_DET_SRC_DM);
	ulpi_write(ulpi, ULPI_SET(ULPI_CHG_DET_CTRL), CHG_DET_COMP_EN);
	usleep_range(2000, 2500);

	ret = ulpi_read(ulpi, ULPI_DEBUG);
	if (ret < 0)
		return ret;
	if ((ret & LINESTATE_MASK) != LINESTATE_DP)
		return -EIO;

	ret = ulpi_write(ulpi, ULPI_SET(ULPI_CHG_DET_CTRL), CHG_DET_SRC_EN);
	if (ret)
		return ret;

	for (i = 0; i < 25; i++) {
		msleep(20);

		ret = iio_read_channel_processed(msm_ci->vbus, &uv);
		if (ret < 0)
			return ret;

		if (uv > HVDCP_VBUS_MAX_UV)
			break;
	}

	dev_info(ci->dev->parent, "input voltage %d uV after 9V request\n", uv);

	if (uv < HVDCP_VBUS_MIN_UV || uv > HVDCP_VBUS_MAX_UV)
		return -ERANGE;

	return ci_hdrc_msm_set_charger(POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT, HVDCP_INPUT_LIMIT_UV);
}

static void ci_hdrc_msm_charger_stop(struct ci_hdrc *ci)
{
	struct device *dev = ci->dev->parent;

	ci_hdrc_msm_chg_reset(ci->ulpi);
	phy_power_off(ci->phy);
	phy_exit(ci->phy);
	pm_relax(dev);
}

static void ci_hdrc_msm_charger_start(struct ci_hdrc *ci, struct ci_hdrc_msm *msm_ci)
{
	struct device *dev = ci->dev->parent;
	enum ci_hdrc_msm_charger type;
	int ret;

	ci->charger_only = true;
	pm_stay_awake(dev);

	ret = hw_device_reset(ci);
	if (ret) {
		dev_err(dev, "charger detection failed: %d\n", ret);
		pm_relax(dev);
		ci->charger_only = false;
		return;
	}

	type = ci_hdrc_msm_chg_detect(ci);
	dev_info(dev, "%s charger\n", ci_hdrc_msm_charger_names[type]);
	ci_hdrc_msm_set_charger(POWER_SUPPLY_PROP_USB_TYPE, ci_hdrc_msm_usb_types[type]);

	if (type == CHARGER_HVDCP && hvdcp_9v) {
		ret = ci_hdrc_msm_request_9v(ci, msm_ci);
		if (!ret) {
			msm_ci->hvdcp_active = true;
			return;
		}

		dev_err(dev, "9V request failed: %d\n", ret);
	}

	ci_hdrc_msm_charger_stop(ci);
	ci->charger_only = false;
}

static int ci_hdrc_msm_notify_event(struct ci_hdrc *ci, unsigned event)
{
	struct device *dev = ci->dev->parent;
	struct ci_hdrc_msm *msm_ci = dev_get_drvdata(dev);
	int ret;

	switch (event) {
	case CI_HDRC_CONTROLLER_RESET_EVENT:
		dev_dbg(dev, "CI_HDRC_CONTROLLER_RESET_EVENT received\n");

		hw_phymode_configure(ci);
		if (msm_ci->secondary_phy) {
			u32 val = readl_relaxed(msm_ci->base + HS_PHY_SEC_CTRL);
			val |= HS_PHY_DIG_CLAMP_N;
			writel_relaxed(val, msm_ci->base + HS_PHY_SEC_CTRL);
		}

		ret = phy_init(ci->phy);
		if (ret)
			return ret;

		ret = phy_power_on(ci->phy);
		if (ret) {
			phy_exit(ci->phy);
			return ret;
		}

		/* use AHB transactor, allow posted data writes */
		hw_write_id_reg(ci, HS_PHY_AHB_MODE, 0xffffffff, 0x8);

		/* workaround for rx buffer collision issue */
		hw_write_id_reg(ci, HS_PHY_GENCONFIG,
				HS_PHY_TXFIFO_IDLE_FORCE_DIS, 0);

		if (!msm_ci->hsic)
			hw_write_id_reg(ci, HS_PHY_GENCONFIG_2,
					HS_PHY_ULPI_TX_PKT_EN_CLR_FIX, 0);

		if (!IS_ERR(ci->platdata->vbus_extcon.edev) || ci->role_switch) {
			hw_write_id_reg(ci, HS_PHY_GENCONFIG_2,
					HS_PHY_SESS_VLD_CTRL_EN,
					HS_PHY_SESS_VLD_CTRL_EN);
			hw_write(ci, OP_USBCMD, HSPHY_SESS_VLD_CTRL,
				 HSPHY_SESS_VLD_CTRL);

		}
		break;
	case CI_HDRC_CONTROLLER_STOPPED_EVENT:
		dev_dbg(dev, "CI_HDRC_CONTROLLER_STOPPED_EVENT received\n");
		phy_power_off(ci->phy);
		phy_exit(ci->phy);
		break;
	case CI_HDRC_CONTROLLER_VBUS_EVENT:
		if (!msm_ci->vbus)
			break;

		if (ci->vbus_active) {
			ci_hdrc_msm_charger_start(ci, msm_ci);
		} else if (msm_ci->hvdcp_active) {
			msm_ci->hvdcp_active = false;
			ci_hdrc_msm_charger_stop(ci);
		}
		break;
	default:
		dev_dbg(dev, "unknown ci_hdrc event\n");
		break;
	}

	return 0;
}

static int ci_hdrc_msm_mux_phy(struct ci_hdrc_msm *ci,
			       struct platform_device *pdev)
{
	struct regmap *regmap;
	struct device *dev = &pdev->dev;
	struct of_phandle_args args;
	u32 val;
	int ret;

	ret = of_parse_phandle_with_fixed_args(dev->of_node, "phy-select", 2, 0,
					       &args);
	if (ret)
		return 0;

	regmap = syscon_node_to_regmap(args.np);
	of_node_put(args.np);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	ret = regmap_write(regmap, args.args[0], args.args[1]);
	if (ret)
		return ret;

	ci->secondary_phy = !!args.args[1];
	if (ci->secondary_phy) {
		val = readl_relaxed(ci->base + HS_PHY_SEC_CTRL);
		val |= HS_PHY_DIG_CLAMP_N;
		writel_relaxed(val, ci->base + HS_PHY_SEC_CTRL);
	}

	return 0;
}

static int ci_hdrc_msm_probe(struct platform_device *pdev)
{
	struct ci_hdrc_msm *ci;
	struct platform_device *plat_ci;
	struct clk *clk;
	struct reset_control *reset;
	int ret;
	struct device_node *ulpi_node, *phy_node;

	dev_dbg(&pdev->dev, "ci_hdrc_msm_probe\n");

	ci = devm_kzalloc_obj(&pdev->dev, *ci);
	if (!ci)
		return -ENOMEM;
	platform_set_drvdata(pdev, ci);

	ci->pdata.name = "ci_hdrc_msm";
	ci->pdata.capoffset = DEF_CAPOFFSET;
	ci->pdata.flags	= CI_HDRC_REGS_SHARED | CI_HDRC_DISABLE_STREAMING |
			  CI_HDRC_OVERRIDE_AHB_BURST |
			  CI_HDRC_OVERRIDE_PHY_CONTROL;
	ci->pdata.notify_event = ci_hdrc_msm_notify_event;

	reset = devm_reset_control_get(&pdev->dev, "core");
	if (IS_ERR(reset))
		return PTR_ERR(reset);

	ci->core_clk = clk = devm_clk_get(&pdev->dev, "core");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ci->iface_clk = clk = devm_clk_get(&pdev->dev, "iface");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ci->fs_clk = clk = devm_clk_get_optional(&pdev->dev, "fs");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ci->vbus = devm_iio_channel_get(&pdev->dev, "vbus");
	if (IS_ERR(ci->vbus)) {
		if (PTR_ERR(ci->vbus) != -ENODEV)
			return PTR_ERR(ci->vbus);
		ci->vbus = NULL;
	}

	ci->base = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(ci->base))
		return PTR_ERR(ci->base);

	ret = devm_device_init_wakeup(&pdev->dev);
	if (ret)
		return ret;

	ci->rcdev.owner = THIS_MODULE;
	ci->rcdev.ops = &ci_hdrc_msm_reset_ops;
	ci->rcdev.of_node = pdev->dev.of_node;
	ci->rcdev.nr_resets = 2;
	ret = devm_reset_controller_register(&pdev->dev, &ci->rcdev);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ci->fs_clk);
	if (ret)
		return ret;

	reset_control_assert(reset);
	usleep_range(10000, 12000);
	reset_control_deassert(reset);

	clk_disable_unprepare(ci->fs_clk);

	ret = clk_prepare_enable(ci->core_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ci->iface_clk);
	if (ret)
		goto err_iface;

	ret = ci_hdrc_msm_mux_phy(ci, pdev);
	if (ret)
		goto err_mux;

	ulpi_node = of_get_child_by_name(pdev->dev.of_node, "ulpi");
	if (ulpi_node) {
		phy_node = of_get_next_available_child(ulpi_node, NULL);
		ci->hsic = of_device_is_compatible(phy_node, "qcom,usb-hsic-phy");
		of_node_put(phy_node);
	}
	of_node_put(ulpi_node);

	plat_ci = ci_hdrc_add_device(&pdev->dev, pdev->resource,
				     pdev->num_resources, &ci->pdata);
	if (IS_ERR(plat_ci)) {
		ret = PTR_ERR(plat_ci);
		if (ret != -EPROBE_DEFER)
			dev_err(&pdev->dev, "ci_hdrc_add_device failed!\n");
		goto err_mux;
	}

	ci->ci = plat_ci;

	pm_runtime_set_active(&pdev->dev);
	pm_runtime_no_callbacks(&pdev->dev);
	pm_runtime_enable(&pdev->dev);

	return 0;

err_mux:
	clk_disable_unprepare(ci->iface_clk);
err_iface:
	clk_disable_unprepare(ci->core_clk);
	return ret;
}

static void ci_hdrc_msm_remove(struct platform_device *pdev)
{
	struct ci_hdrc_msm *ci = platform_get_drvdata(pdev);

	pm_runtime_disable(&pdev->dev);
	ci_hdrc_remove_device(ci->ci);
	clk_disable_unprepare(ci->iface_clk);
	clk_disable_unprepare(ci->core_clk);
}

static const struct of_device_id msm_ci_dt_match[] = {
	{ .compatible = "qcom,ci-hdrc", },
	{ }
};
MODULE_DEVICE_TABLE(of, msm_ci_dt_match);

static struct platform_driver ci_hdrc_msm_driver = {
	.probe = ci_hdrc_msm_probe,
	.remove = ci_hdrc_msm_remove,
	.driver = {
		.name = "msm_hsusb",
		.of_match_table = msm_ci_dt_match,
	},
};

module_platform_driver(ci_hdrc_msm_driver);

MODULE_ALIAS("platform:msm_hsusb");
MODULE_ALIAS("platform:ci13xxx_msm");
MODULE_DESCRIPTION("ChipIdea Highspeed Dual Role Controller");
MODULE_LICENSE("GPL v2");
