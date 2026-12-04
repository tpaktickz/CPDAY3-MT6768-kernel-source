/*
 * Copyright (C) 2015 MediaTek Inc.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": %s: " fmt, __func__

#include <linux/types.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/platform_device.h>
#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/workqueue.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/list.h>
#include <linux/delay.h>
#include <linux/pinctrl/consumer.h>

#include "flashlight-core.h"
#include "flashlight-dt.h"

/* define device tree */
/* TODO: modify temp device tree name */
#ifndef DUMMY_GPIO_DTNAME
#define DUMMY_GPIO_DTNAME "mediatek,flashlights_dummy_gpio"
#endif

/* TODO: define driver name */
#define DUMMY_NAME "flashlights-dummy-gpio"

/* define registers */
/* TODO: define register */

/* define mutex and work queue */
static DEFINE_MUTEX(dummy_mutex);

/* define pinctrl
 *
 * The board drives two LEDs from GPIOs: the main LED has a strobe line and a
 * mode line (torch or flash current), the secondary LED has a strobe line
 * only. The pin names match the flashlights_dummy_gpio node in the DTB.
 */
#define DUMMY_CHANNEL_MAIN	0
#define DUMMY_CHANNEL_SUB	1
#define DUMMY_CHANNEL_NUM	2

#define DUMMY_PINCTRL_PIN_MAIN_STROBE	0
#define DUMMY_PINCTRL_PIN_MAIN_MODE	1
#define DUMMY_PINCTRL_PIN_SUB_STROBE	2
#define DUMMY_PINCTRL_PINSTATE_LOW	0
#define DUMMY_PINCTRL_PINSTATE_HIGH	1
#define DUMMY_PINCTRL_STATE_MAIN_STROBE_HIGH	"flash0_strobe_out_h"
#define DUMMY_PINCTRL_STATE_MAIN_STROBE_LOW	"flash0_strobe_out_l"
#define DUMMY_PINCTRL_STATE_MAIN_MODE_HIGH	"flash0_strobe_mode_h"
#define DUMMY_PINCTRL_STATE_MAIN_MODE_LOW	"flash0_strobe_mode_l"
#define DUMMY_PINCTRL_STATE_SUB_STROBE_HIGH	"flash1_strobe_out_h"
#define DUMMY_PINCTRL_STATE_SUB_STROBE_LOW	"flash1_strobe_out_l"

/* level 0..MAX_TORCH_DUTY drives the torch current, the last level the
 * flash current; the hardware itself has no timer, the driver does it.
 */
#define DUMMY_MAX_TORCH_DUTY	1
#define DUMMY_DUTY_NUM		2
#define DUMMY_HW_TIMEOUT_MS	400
static struct pinctrl *dummy_pinctrl;
static struct pinctrl_state *dummy_main_strobe_high;
static struct pinctrl_state *dummy_main_strobe_low;
static struct pinctrl_state *dummy_main_mode_high;
static struct pinctrl_state *dummy_main_mode_low;
static struct pinctrl_state *dummy_sub_strobe_high;
static struct pinctrl_state *dummy_sub_strobe_low;

/* define usage count */
static int use_count;

/* platform data */
struct dummy_platform_data {
	int channel_num;
	struct flashlight_device_id *dev_id;
};


/******************************************************************************
 * Pinctrl configuration
 *****************************************************************************/
static int dummy_pinctrl_lookup(struct pinctrl_state **state, const char *name)
{
	*state = pinctrl_lookup_state(dummy_pinctrl, name);
	if (IS_ERR(*state)) {
		pr_err("Failed to init (%s)\n", name);
		return PTR_ERR(*state);
	}

	return 0;
}

static int dummy_pinctrl_init(struct platform_device *pdev)
{
	int ret = 0;

	/* get pinctrl */
	dummy_pinctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(dummy_pinctrl)) {
		pr_err("Failed to get flashlight pinctrl.\n");
		ret = PTR_ERR(dummy_pinctrl);
		return ret;
	}

	ret = dummy_pinctrl_lookup(
			&dummy_main_strobe_high,
			DUMMY_PINCTRL_STATE_MAIN_STROBE_HIGH);
	if (ret)
		return ret;
	ret = dummy_pinctrl_lookup(
			&dummy_main_strobe_low,
			DUMMY_PINCTRL_STATE_MAIN_STROBE_LOW);
	if (ret)
		return ret;
	ret = dummy_pinctrl_lookup(
			&dummy_main_mode_high,
			DUMMY_PINCTRL_STATE_MAIN_MODE_HIGH);
	if (ret)
		return ret;
	ret = dummy_pinctrl_lookup(
			&dummy_main_mode_low,
			DUMMY_PINCTRL_STATE_MAIN_MODE_LOW);
	if (ret)
		return ret;
	ret = dummy_pinctrl_lookup(
			&dummy_sub_strobe_high,
			DUMMY_PINCTRL_STATE_SUB_STROBE_HIGH);
	if (ret)
		return ret;
	ret = dummy_pinctrl_lookup(
			&dummy_sub_strobe_low,
			DUMMY_PINCTRL_STATE_SUB_STROBE_LOW);
	if (ret)
		return ret;

	return ret;
}

static int dummy_pinctrl_set(int pin, int state)
{
	struct pinctrl_state *pstate = NULL;

	if (IS_ERR(dummy_pinctrl)) {
		pr_err("pinctrl is not available\n");
		return -1;
	}

	switch (pin) {
	case DUMMY_PINCTRL_PIN_MAIN_STROBE:
		pstate = (state == DUMMY_PINCTRL_PINSTATE_HIGH) ?
			dummy_main_strobe_high : dummy_main_strobe_low;
		break;
	case DUMMY_PINCTRL_PIN_MAIN_MODE:
		pstate = (state == DUMMY_PINCTRL_PINSTATE_HIGH) ?
			dummy_main_mode_high : dummy_main_mode_low;
		break;
	case DUMMY_PINCTRL_PIN_SUB_STROBE:
		pstate = (state == DUMMY_PINCTRL_PINSTATE_HIGH) ?
			dummy_sub_strobe_high : dummy_sub_strobe_low;
		break;
	default:
		pr_err("set err, pin(%d) state(%d)\n", pin, state);
		return -EINVAL;
	}

	if (IS_ERR(pstate)) {
		pr_err("set err, pin(%d) state(%d)\n", pin, state);
		return -EINVAL;
	}

	pr_debug("pin(%d) state(%d)\n", pin, state);

	return pinctrl_select_state(dummy_pinctrl, pstate);
}


/******************************************************************************
 * dummy operations
 *****************************************************************************/
/* level 0/1 selects the torch current, anything else the flash current */
static int dummy_set_level(int channel, int level)
{
	int state = (level > 1) ? DUMMY_PINCTRL_PINSTATE_HIGH :
		DUMMY_PINCTRL_PINSTATE_LOW;

	if (channel == DUMMY_CHANNEL_MAIN)
		return dummy_pinctrl_set(DUMMY_PINCTRL_PIN_MAIN_MODE, state);

	return 0;
}

/* flashlight enable function */
static int dummy_enable(int channel, int level)
{
	int ret = 0;

	switch (channel) {
	case DUMMY_CHANNEL_MAIN:
		ret = dummy_set_level(channel, level);
		if (ret)
			return ret;
		return dummy_pinctrl_set(
				DUMMY_PINCTRL_PIN_MAIN_STROBE,
				DUMMY_PINCTRL_PINSTATE_HIGH);
	case DUMMY_CHANNEL_SUB:
		return dummy_pinctrl_set(
				DUMMY_PINCTRL_PIN_SUB_STROBE,
				DUMMY_PINCTRL_PINSTATE_HIGH);
	default:
		return -EINVAL;
	}
}

/* flashlight disable function */
static int dummy_disable(int channel)
{
	switch (channel) {
	case DUMMY_CHANNEL_MAIN:
		dummy_pinctrl_set(
				DUMMY_PINCTRL_PIN_MAIN_MODE,
				DUMMY_PINCTRL_PINSTATE_LOW);
		return dummy_pinctrl_set(
				DUMMY_PINCTRL_PIN_MAIN_STROBE,
				DUMMY_PINCTRL_PINSTATE_LOW);
	case DUMMY_CHANNEL_SUB:
		return dummy_pinctrl_set(
				DUMMY_PINCTRL_PIN_SUB_STROBE,
				DUMMY_PINCTRL_PINSTATE_LOW);
	default:
		return -EINVAL;
	}
}

/* flashlight init */
static int dummy_init(void)
{
	int ret = 0;

	ret = dummy_disable(DUMMY_CHANNEL_MAIN);
	if (ret)
		return ret;

	return dummy_disable(DUMMY_CHANNEL_SUB);
}

/* flashlight uninit */
static int dummy_uninit(void)
{
	return dummy_init();
}

/******************************************************************************
 * Timer and work queue
 *****************************************************************************/
static struct hrtimer dummy_main_timer;
static struct hrtimer dummy_sub_timer;
static struct work_struct dummy_main_work;
static struct work_struct dummy_sub_work;
static unsigned int dummy_timeout_ms[DUMMY_CHANNEL_NUM];
static int dummy_level[DUMMY_CHANNEL_NUM];
static unsigned int dummy_scenario[DUMMY_CHANNEL_NUM];

static void dummy_main_work_func(struct work_struct *data)
{
	pr_debug("main work queue callback\n");
	dummy_disable(DUMMY_CHANNEL_MAIN);
}

static void dummy_sub_work_func(struct work_struct *data)
{
	pr_debug("sub work queue callback\n");
	dummy_disable(DUMMY_CHANNEL_SUB);
}

static enum hrtimer_restart dummy_main_timer_func(struct hrtimer *timer)
{
	schedule_work(&dummy_main_work);
	return HRTIMER_NORESTART;
}

static enum hrtimer_restart dummy_sub_timer_func(struct hrtimer *timer)
{
	schedule_work(&dummy_sub_work);
	return HRTIMER_NORESTART;
}


/******************************************************************************
 * Flashlight operations
 *****************************************************************************/
static int dummy_ioctl(unsigned int cmd, unsigned long arg)
{
	struct flashlight_dev_arg *fl_arg;
	struct hrtimer *timer;
	int channel;
	ktime_t ktime;
	unsigned int s;
	unsigned int ns;

	fl_arg = (struct flashlight_dev_arg *)arg;
	channel = fl_arg->channel;

	if (channel < 0 || channel >= DUMMY_CHANNEL_NUM) {
		pr_err("invalid channel(%d)\n", channel);
		return -EINVAL;
	}

	switch (cmd) {
	case FLASH_IOC_SET_TIME_OUT_TIME_MS:
		pr_debug("FLASH_IOC_SET_TIME_OUT_TIME_MS(%d): %d\n",
				channel, (int)fl_arg->arg);
		dummy_timeout_ms[channel] = fl_arg->arg;
		break;

	case FLASH_IOC_SET_DUTY:
		pr_debug("FLASH_IOC_SET_DUTY(%d): %d\n",
				channel, (int)fl_arg->arg);
		dummy_level[channel] = fl_arg->arg;
		dummy_set_level(channel, fl_arg->arg);
		break;

	case FLASH_IOC_SET_ONOFF:
		pr_debug("FLASH_IOC_SET_ONOFF(%d): %d\n",
				channel, (int)fl_arg->arg);
		timer = channel == DUMMY_CHANNEL_MAIN ?
			&dummy_main_timer : &dummy_sub_timer;
		if (fl_arg->arg == 1) {
			if (dummy_timeout_ms[channel]) {
				s = dummy_timeout_ms[channel] / 1000;
				ns = dummy_timeout_ms[channel] % 1000 *
					1000000;
				ktime = ktime_set(s, ns);
				hrtimer_start(timer, ktime, HRTIMER_MODE_REL);
			}
			dummy_enable(channel, dummy_level[channel]);
		} else {
			dummy_disable(channel);
			hrtimer_cancel(timer);
		}
		break;

	/* The HAL checks the driver before it fires the strobe, so these
	 * queries have to be answered.  A GPIO strobe has no way to report a
	 * fault and no current control; report "healthy" and the two levels
	 * this driver actually implements (torch, flash).
	 */
	case FLASH_IOC_SET_SCENARIO:
		pr_debug("FLASH_IOC_SET_SCENARIO(%d): %d\n",
				channel, (int)fl_arg->arg);
		dummy_scenario[channel] = fl_arg->arg;
		break;

	case FLASH_IOC_GET_HW_FAULT:
	case FLASH_IOC_GET_HW_FAULT2:
		fl_arg->arg = 0;
		break;

	case FLASH_IOC_GET_HW_TIMEOUT:
		fl_arg->arg = DUMMY_HW_TIMEOUT_MS;
		break;

	case FLASH_IOC_GET_DUTY_NUMBER:
		fl_arg->arg = DUMMY_DUTY_NUM;
		break;

	case FLASH_IOC_GET_MAX_TORCH_DUTY:
		fl_arg->arg = DUMMY_MAX_TORCH_DUTY;
		break;

	case FLASH_IOC_GET_DUTY_CURRENT:
		fl_arg->arg = dummy_level[channel] > DUMMY_MAX_TORCH_DUTY;
		break;

	default:
		pr_info("No such command and arg(%d): (%d, %d)\n",
				channel, _IOC_NR(cmd), (int)fl_arg->arg);
		return -ENOTTY;
	}

	return 0;
}

static int dummy_open(void)
{
	/* Move to set driver for saving power */
	return 0;
}

static int dummy_release(void)
{
	/* Move to set driver for saving power */
	return 0;
}

static int dummy_set_driver(int set)
{
	int ret = 0;

	/* set chip and usage count */
	mutex_lock(&dummy_mutex);
	if (set) {
		if (!use_count)
			ret = dummy_init();
		use_count++;
		pr_debug("Set driver: %d\n", use_count);
	} else {
		use_count--;
		if (!use_count)
			ret = dummy_uninit();
		if (use_count < 0)
			use_count = 0;
		pr_debug("Unset driver: %d\n", use_count);
	}
	mutex_unlock(&dummy_mutex);

	return ret;
}

static ssize_t dummy_strobe_store(struct flashlight_arg arg)
{
	dummy_set_driver(1);
	dummy_set_level(arg.channel, arg.level);
	dummy_enable(arg.channel, arg.level);
	msleep(arg.dur);
	dummy_disable(arg.channel);
	dummy_set_driver(0);

	return 0;
}

static struct flashlight_operations dummy_ops = {
	dummy_open,
	dummy_release,
	dummy_ioctl,
	dummy_strobe_store,
	dummy_set_driver
};


/******************************************************************************
 * Platform device and driver
 *****************************************************************************/
static int dummy_chip_init(void)
{
	/* NOTE: Chip initialication move to "set driver" for power saving.
	 * dummy_init();
	 */

	return 0;
}

static int dummy_parse_dt(struct device *dev,
		struct dummy_platform_data *pdata)
{
	struct device_node *np, *cnp;
	u32 decouple = 0;
	int i = 0;

	if (!dev || !dev->of_node || !pdata)
		return -ENODEV;

	np = dev->of_node;

	pdata->channel_num = of_get_child_count(np);
	if (!pdata->channel_num) {
		pr_info("Parse no dt, node.\n");
		return 0;
	}
	pr_info("Channel number(%d).\n", pdata->channel_num);

	if (of_property_read_u32(np, "decouple", &decouple))
		pr_info("Parse no dt, decouple.\n");

	pdata->dev_id = devm_kzalloc(dev,
			pdata->channel_num *
			sizeof(struct flashlight_device_id),
			GFP_KERNEL);
	if (!pdata->dev_id)
		return -ENOMEM;

	for_each_child_of_node(np, cnp) {
		if (of_property_read_u32(cnp, "type", &pdata->dev_id[i].type))
			goto err_node_put;
		if (of_property_read_u32(cnp, "ct", &pdata->dev_id[i].ct))
			goto err_node_put;
		if (of_property_read_u32(cnp, "part", &pdata->dev_id[i].part))
			goto err_node_put;
		snprintf(pdata->dev_id[i].name, FLASHLIGHT_NAME_SIZE,
				DUMMY_NAME);
		pdata->dev_id[i].channel = i;
		pdata->dev_id[i].decouple = decouple;

		pr_info("Parse dt (type,ct,part,name,channel,decouple)=(%d,%d,%d,%s,%d,%d).\n",
				pdata->dev_id[i].type, pdata->dev_id[i].ct,
				pdata->dev_id[i].part, pdata->dev_id[i].name,
				pdata->dev_id[i].channel,
				pdata->dev_id[i].decouple);
		i++;
	}

	return 0;

err_node_put:
	of_node_put(cnp);
	return -EINVAL;
}

static int dummy_probe(struct platform_device *pdev)
{
	struct dummy_platform_data *pdata = dev_get_platdata(&pdev->dev);
	int err;
	int i;

	pr_debug("Probe start.\n");

	/* init pinctrl */
	if (dummy_pinctrl_init(pdev)) {
		pr_debug("Failed to init pinctrl.\n");
		err = -EFAULT;
		goto err;
	}

	/* init platform data */
	if (!pdata) {
		pdata = devm_kzalloc(&pdev->dev, sizeof(*pdata), GFP_KERNEL);
		if (!pdata) {
			err = -ENOMEM;
			goto err;
		}
		pdev->dev.platform_data = pdata;
		err = dummy_parse_dt(&pdev->dev, pdata);
		if (err)
			goto err;
	}

	/* init work queue */
	INIT_WORK(&dummy_main_work, dummy_main_work_func);
	INIT_WORK(&dummy_sub_work, dummy_sub_work_func);

	/* init timer */
	hrtimer_init(&dummy_main_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	dummy_main_timer.function = dummy_main_timer_func;
	hrtimer_init(&dummy_sub_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	dummy_sub_timer.function = dummy_sub_timer_func;
	dummy_timeout_ms[DUMMY_CHANNEL_MAIN] = 100;
	dummy_timeout_ms[DUMMY_CHANNEL_SUB] = 100;

	/* init chip hw */
	dummy_chip_init();

	/* clear usage count */
	use_count = 0;

	/* register flashlight device */
	if (pdata->channel_num) {
		for (i = 0; i < pdata->channel_num; i++)
			if (flashlight_dev_register_by_device_id(
						&pdata->dev_id[i],
						&dummy_ops)) {
				err = -EFAULT;
				goto err;
			}
	} else {
		if (flashlight_dev_register(DUMMY_NAME, &dummy_ops)) {
			err = -EFAULT;
			goto err;
		}
	}

	pr_debug("Probe done.\n");

	return 0;
err:
	return err;
}

static int dummy_remove(struct platform_device *pdev)
{
	struct dummy_platform_data *pdata = dev_get_platdata(&pdev->dev);
	int i;

	pr_debug("Remove start.\n");

	pdev->dev.platform_data = NULL;

	/* unregister flashlight device */
	if (pdata && pdata->channel_num)
		for (i = 0; i < pdata->channel_num; i++)
			flashlight_dev_unregister_by_device_id(
					&pdata->dev_id[i]);
	else
		flashlight_dev_unregister(DUMMY_NAME);

	/* flush work queue */
	flush_work(&dummy_main_work);
	flush_work(&dummy_sub_work);

	pr_debug("Remove done.\n");

	return 0;
}

#ifdef CONFIG_OF
static const struct of_device_id dummy_gpio_of_match[] = {
	{.compatible = DUMMY_GPIO_DTNAME},
	{},
};
MODULE_DEVICE_TABLE(of, dummy_gpio_of_match);
#else
static struct platform_device dummy_gpio_platform_device[] = {
	{
		.name = DUMMY_NAME,
		.id = 0,
		.dev = {}
	},
	{}
};
MODULE_DEVICE_TABLE(platform, dummy_gpio_platform_device);
#endif

static struct platform_driver dummy_platform_driver = {
	.probe = dummy_probe,
	.remove = dummy_remove,
	.driver = {
		.name = DUMMY_NAME,
		.owner = THIS_MODULE,
#ifdef CONFIG_OF
		.of_match_table = dummy_gpio_of_match,
#endif
	},
};

static int __init flashlight_dummy_init(void)
{
	int ret;

	pr_debug("Init start.\n");

#ifndef CONFIG_OF
	ret = platform_device_register(&dummy_gpio_platform_device);
	if (ret) {
		pr_err("Failed to register platform device\n");
		return ret;
	}
#endif

	ret = platform_driver_register(&dummy_platform_driver);
	if (ret) {
		pr_err("Failed to register platform driver\n");
		return ret;
	}

	pr_debug("Init done.\n");

	return 0;
}

static void __exit flashlight_dummy_exit(void)
{
	pr_debug("Exit start.\n");

	platform_driver_unregister(&dummy_platform_driver);

	pr_debug("Exit done.\n");
}

module_init(flashlight_dummy_init);
module_exit(flashlight_dummy_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Simon Wang <Simon-TCH.Wang@mediatek.com>");
MODULE_DESCRIPTION("MTK Flashlight DUMMY GPIO Driver");
