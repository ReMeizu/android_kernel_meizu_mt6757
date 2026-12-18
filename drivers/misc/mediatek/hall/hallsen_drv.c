/* BU52013HFV Hall Sensor driver
 *
 * author: liliwen (liliwen@tp-link.com.cn)
 *
 * Meizu PRO 7 Standard (pro7s / M1792L) port notes:
 *   The board DTS (stock-boot-dtb.dts:4955-4965 and pro7s.dts) declares
 *         hall@0 { compatible = "meizu, hall"; interrupts = <13 8>;
 *                  debounce = <13 32000>; }
 *   The live pin probe shows GPIO13 in MODE0, DIR=input, PULL_EN=1,
 *         DIN=1 with no magnet near, and DIN=0 with a magnet near.
 *   The original vendor driver only matched "mediatek,hallsen", required a
 *   non-existent "pin_cfg" pinctrl state and looked up a non-existent
 *   "mediatek, hall-eint" node, so it never bound on this board.  It also
 *   reported REL_Z/REL_Y instead of the standard EV_SW/SW_LID used by
 *   Android's InputManager for cover/lid handling.
 */

#include "hallsen_drv.h"

#include <linux/notifier.h>
#include <linux/irq.h>
#include <linux/pinctrl/consumer.h>
//#include <linux/fb.h>

#include <mach/gpio_const.h>
/* [yanlin start] use new interface */
//#include <mt-plat/mt_gpio.h>
#include <mt-plat/mtk_gpio.h>
//#include <linux/irqchip/mt-eic.h>
#include <linux/irqchip/mtk-eic.h>
/* [yanlin end] */

#define		HALLSEN_DEV_NAME		"BU52013HFV"
#define		HALL_INPUTDEV_NAME		"hall_input_device"
#define		DRIVER_VERSION			"1.0.0"

#define		HALLSEN_OUT_PIN			(GPIO24 | 0x80000000)

/* Stock HAL/InputManager path is /sys/class/meizu/mx-key */
#define		HALL_MEIZU_DEV_NAME		"mx-key"

#define HALLSEN_TAG					"[HALLSEN] "
#define HALLSEN_FUN(f)              printk(KERN_INFO 	HALLSEN_TAG"%s\n", __FUNCTION__)
#define HALLSEN_ERR(fmt, args...)   printk(KERN_ERR  	HALLSEN_TAG"%s %d : "fmt, __FUNCTION__, __LINE__, ##args)
#define HALLSEN_LOG(fmt, args...)   printk(KERN_NOTICE	HALLSEN_TAG fmt, ##args)
#define HALLSEN_DBG(fmt, args...)   printk(KERN_ERR 	HALLSEN_TAG fmt, ##args)

static int hallsen_probe(struct platform_device *dev);
static int hallsen_remove(struct platform_device *dev);
static int hallsen_suspend(struct device *device);
static int hallsen_resume(struct device *device);

struct pinctrl *hallsen_pinctrl;
struct pinctrl_state *hall_pins_eint_int;
struct work_struct	hall_eint_work;
static unsigned long long hall_int_top_time;
struct input_dev *hall_idev;
//struct notifier_block hall_notifier;

int hallsen_irq;
//static int unblank_state = 1;
unsigned int hallgpiopin, hallirqdebounce;
static int gpio_in;

/*
 * Shared "meizu" sysfs class.  it is created once by the bh1745 ALS
 * driver (meizu_sensor_class_get()); the hall sensor must not call
 * class_create("meizu") a second time, otherwise the second registration
 * fails and mx-key/hall_state would silently disappear.
 */
#if IS_ENABLED(CONFIG_MTK_BH1745)
extern struct class *meizu_sensor_class_get(void);
#else
static inline struct class *meizu_sensor_class_get(void)
{
	return NULL;
}
#endif

static struct class *hall_meizu_class;
static struct device *hall_meizu_dev;

static int hallsen_gpio_read(void)
{
	gpio_in = gpio_get_value((unsigned int)hallgpiopin) ? 1 : 0;
	return gpio_in;
}

/*
 * GPIO13 is pulled up and reads 1 without a magnet (lid open) and is
 * pulled low by the magnet (lid closed).  SW_LID is the inverse: 1 = closed.
 */
static void hallsen_report_lid(void)
{
	if (!hall_idev)
		return;

	hallsen_gpio_read();

	input_report_switch(hall_idev, SW_LID, gpio_in ? 0 : 1);
	input_sync(hall_idev);
}

static ssize_t show_board_info(struct device_driver *ddri, char *buf)
{
	return sprintf(buf,"type:\t%s\nvendor:\t%s\ndriver_version:\t%s\n",
		HALLSEN_DEV_NAME, "ROHM", DRIVER_VERSION);
}

static ssize_t show_gpio_state(struct device_driver *ddri, char *buf)
{
	hallsen_report_lid();
	return sprintf(buf, "%d\n", gpio_in);
}

static ssize_t show_devnum(struct device_driver *ddri, char *buf)
{
	unsigned int devnum = 0;
	const char *devname = NULL;
	int ret;

	/* [yanlin start] Fix devnum mismatch */
	struct input_handle *handle;

	if (!hall_idev)
		return snprintf(buf, PAGE_SIZE, "-1\n");

	//devname = dev_name(&hall_idev->dev);
	list_for_each_entry(handle, &hall_idev->h_list, d_node)
		if (strncmp(handle->name, "event", 5) == 0) {
			devname = handle->name;
			break;
		}
	/* [yanlin end] */

	/* no evdev handle yet (input dev not opened by userspace) */
	if (!devname)
		return snprintf(buf, PAGE_SIZE, "-1\n");

	ret = sscanf(devname+5, "%d", &devnum);
	if (ret != 1)
		return snprintf(buf, PAGE_SIZE, "-1\n");

	return snprintf(buf, PAGE_SIZE, "%d\n", devnum);
}

/* [yanlin start] for hw info in /sys/kernel */
static ssize_t show_hall_info(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sprintf(buf,"type:\t%s\nvendor:\t%s\ndriver_version:\t%s\n",
		HALLSEN_DEV_NAME, "ROHM", DRIVER_VERSION);
}
static DEVICE_ATTR(hall_info, S_IWUSR | S_IRUGO, show_hall_info, NULL);
/* [yanlin end] */

/*
 * /sys/class/meizu/mx-key/hall_state
 * 0 = lid open / no magnet (GPIO13 DIN=1)
 * 1 = lid closed / magnet present (GPIO13 DIN=0)
 */
static ssize_t hall_state_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	return snprintf(buf, PAGE_SIZE, "%d\n", hallsen_gpio_read() ? 0 : 1);
}

static DEVICE_ATTR_RO(hall_state);

static struct attribute *hall_meizu_attributes[] = {
	&dev_attr_hall_state.attr,
	NULL
};

static struct attribute_group hall_meizu_attr_group = {
	.attrs = hall_meizu_attributes,
};

static void hallsen_meizu_sysfs_register(struct platform_device *pdev)
{
	hall_meizu_class = meizu_sensor_class_get();
	if (!hall_meizu_class) {
		HALLSEN_ERR("meizu class unavailable, hall_state not exported\n");
		return;
	}

	hall_meizu_dev = device_create(hall_meizu_class, &pdev->dev, 0, NULL,
				       HALL_MEIZU_DEV_NAME);
	if (IS_ERR(hall_meizu_dev)) {
		HALLSEN_ERR("create meizu/%s device failed: %ld\n",
			    HALL_MEIZU_DEV_NAME, PTR_ERR(hall_meizu_dev));
		hall_meizu_dev = NULL;
		return;
	}

	if (sysfs_create_group(&hall_meizu_dev->kobj, &hall_meizu_attr_group)) {
		HALLSEN_ERR("create meizu/%s attributes failed\n",
			    HALL_MEIZU_DEV_NAME);
		device_destroy(hall_meizu_class, 0);
		hall_meizu_dev = NULL;
	}
}

static void hallsen_meizu_sysfs_unregister(void)
{
	if (!hall_meizu_dev)
		return;

	sysfs_remove_group(&hall_meizu_dev->kobj, &hall_meizu_attr_group);
	device_destroy(hall_meizu_class, 0);
	hall_meizu_dev = NULL;
}

static DRIVER_ATTR(board_info,     S_IWUSR | S_IRUGO, show_board_info,	NULL);
static DRIVER_ATTR(gpio_state,     S_IWUSR | S_IRUGO, show_gpio_state,	NULL);
static DRIVER_ATTR(devnum,         S_IWUSR | S_IRUGO, show_devnum,      NULL);

static struct driver_attribute *hallsen_attr_list[] = {
	&driver_attr_board_info,
	&driver_attr_gpio_state,
	&driver_attr_devnum,
};

static int hallsen_create_attr(struct device_driver *driver)
{
	int idx, err = 0;
	int num = (int)(sizeof(hallsen_attr_list)/sizeof(hallsen_attr_list[0]));

	if (driver == NULL)
	{
		return -EINVAL;
	}

	for(idx = 0; idx < num; idx++)
	{
		if((err = driver_create_file(driver, hallsen_attr_list[idx])))
		{
			HALLSEN_ERR("driver_create_file (%s) = %d\n", hallsen_attr_list[idx]->attr.name, err);
			break;
		}
	}

	/* [yanlin add] for hw info in /sys/kernel */
	err = sysfs_create_file(kernel_kobj, &dev_attr_hall_info.attr);

	return err;
}

static int hallsen_delete_attr(struct device_driver *driver)
{
	int idx , err = 0;
	int num = (int)(sizeof(hallsen_attr_list)/sizeof(hallsen_attr_list[0]));

	if (driver == NULL)
		return -EINVAL;

	for (idx = 0; idx < num; idx++)
	{
		driver_remove_file(driver, hallsen_attr_list[idx]);
	}

	/* [yanlin add] for hw info in /sys/kernel */
	sysfs_remove_file(kernel_kobj, &dev_attr_hall_info.attr);

	return err;
}

/*static int fb_notifier_callback(struct notifier_block *self, unsigned long event, void *data)
{
	struct fb_event *evdata = data;
	int *blank;

	if (evdata && evdata->data && event == FB_EVENT_BLANK) {
		blank = evdata->data;
		if (*blank == FB_BLANK_UNBLANK) {
			unblank_state = 1;
		} else if (*blank == FB_BLANK_POWERDOWN) {
			unblank_state = 0;
		}
	}
	return 0;
}*/

static void hallsen_eint_work(struct work_struct *work)
{
	hallsen_gpio_read();
	HALLSEN_LOG("Hall irq is ok, gpio_in state is %d (lid %s)\n",
		    gpio_in, gpio_in ? "open" : "closed");
	hallsen_report_lid();
	enable_irq(hallsen_irq);
}

static void hallsen_eint_func(void)
{
	hall_int_top_time = sched_clock();
	schedule_work(&hall_eint_work);
}

static irqreturn_t hallsen_eint_handler(int irq, void *desc)
{
	disable_irq_nosync(hallsen_irq);
	hallsen_eint_func();

	return IRQ_HANDLED;
}

/*
 * (drivers/irqchip/irq-mtk-eic.c: mt_eint_irq_set_type +
 * eint_do_tasklet/ISR): the mt-eint irqchip does support
 * IRQ_TYPE_EDGE_BOTH (IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING): it sets
 * chip->dual_edges[eint] and mt_eint_flip_edge() re-arms the opposite
 * polarity after every interrupt, so one IRQ gives us both the "magnet
 * arrived" and the "magnet left" edges without a level-triggered storm.
 * NOTE: hw debounce is refused for edge sensitive EINTs
 * (mt_can_en_debounce()), which is fine - BU52013 is a solid state hall IC
 * with built-in hysteresis and the workqueue re-reads the settled level.
 */
static int hallsen_setup_eint(struct platform_device *pdev)
{
	struct device_node *node = pdev->dev.of_node;
	u32 ints[2] = { 0, 0 };
	u32 deb[2] = { 0, 0 };
	int ret;

	if (!node)
		node = of_find_compatible_node(NULL, NULL, "mediatek, hall-eint");
	if (!node) {
		HALLSEN_ERR("[HALL]%s can't find compatible node\n", __func__);
		return -ENODEV;
	}

	/* Interrupts = <gpio eint_type>; debounce = <gpio us>; */
	if (of_property_read_u32_array(node, "interrupts", ints,
				       ARRAY_SIZE(ints))) {
		ints[0] = 0;
		ints[1] = IRQ_TYPE_LEVEL_LOW;
	}
	of_property_read_u32_array(node, "debounce", deb, ARRAY_SIZE(deb));

	if (!ints[0])
		ints[0] = deb[0];
	if (!ints[0]) {
		HALLSEN_ERR("[HALL]%s no gpio in dts\n", __func__);
		return -EINVAL;
	}

	hallgpiopin = ints[0];
	hallirqdebounce = deb[1];

	ret = gpio_request(hallgpiopin, "hall");
	if (ret) {
		HALLSEN_ERR("[HALL]gpio_request(%u) = %d\n", hallgpiopin, ret);
		return ret;
	}
	gpio_direction_input(hallgpiopin);

	/*
	 * Optional: the stock board leaves GPIO13 in MODE0/input/pull-up from
	 * the preloader, so a missing "pin_cfg" state is not fatal.
	 */
	hallsen_pinctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(hallsen_pinctrl)) {
		HALLSEN_LOG("no hall pinctrl, keeping preloader mux of GPIO%u\n",
			    hallgpiopin);
		hallsen_pinctrl = NULL;
	} else {
		hall_pins_eint_int = pinctrl_lookup_state(hallsen_pinctrl,
							  "pin_cfg");
		if (IS_ERR(hall_pins_eint_int)) {
			HALLSEN_LOG("no \"pin_cfg\" state, keeping preloader mux of GPIO%u\n",
				    hallgpiopin);
			hall_pins_eint_int = NULL;
		} else {
			pinctrl_select_state(hallsen_pinctrl,
					     hall_pins_eint_int);
		}
	}

	hallsen_irq = irq_of_parse_and_map(node, 0);
	if (!hallsen_irq) {
		HALLSEN_ERR("[HALL]irq_of_parse_and_map failed\n");
		return -EINVAL;
	}
	HALLSEN_LOG("hallsen_irq = %d, gpio = %u, debounce = %u\n",
		    hallsen_irq, hallgpiopin, hallirqdebounce);

	ret = request_irq(hallsen_irq, hallsen_eint_handler,
			  IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
			  "hall-eint", NULL);
	if (ret != 0) {
		HALLSEN_ERR("HALL EINT IRQ LINE NOT AVAILABLE\n");
		return ret;
	}

	HALLSEN_LOG("Hall set EINT finished, hall_irq=%d, debounce=%d\n",
		    hallsen_irq, hallirqdebounce);
	enable_irq_wake(hallsen_irq);

	return 0;
}

static long hallsen_unlocked_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	int err = 0;
	return err;
}

static int hallsen_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int hallsen_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations hallsen_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = hallsen_unlocked_ioctl,
	.open = hallsen_open,
	.release = hallsen_release,
};

const struct file_operations *hallsen_get_fops(void)
{
	return &hallsen_fops;
}

static const struct of_device_id hallsen_of_match[] = {
	{.compatible = "meizu, hall"},		/* pro7s.dts hall@0 */
	{.compatible = "meizu,hall"},
	{.compatible = "mediatek,hallsen"},	/* legacy vendor name */
	{},
};

static const struct dev_pm_ops hallsen_pm_ops = {
	.suspend = hallsen_suspend,
	.resume = hallsen_resume,
};

static struct platform_driver hallsen_driver = {
	.probe = hallsen_probe,
	.remove = hallsen_remove,
	.driver = {
			.name = "hall_sensor",
			.pm = &hallsen_pm_ops,
			.of_match_table = hallsen_of_match,
		   },
};

static int hallsen_probe(struct platform_device *pdev)
{
	int ret = 0;
	HALLSEN_LOG("hallsen_drv probe begin\n");
	INIT_WORK(&hall_eint_work, hallsen_eint_work);
	ret = hallsen_setup_eint(pdev);
	if (ret) {
		HALLSEN_ERR("setup eint fail!\n");
		return ret;
	}
	device_init_wakeup(&pdev->dev, 1);
	hall_idev = input_allocate_device();
	if (NULL == hall_idev) {
		ret = -ENOMEM;
		goto hall_err_free_irq;
	}
	hall_idev->name = HALL_INPUTDEV_NAME;
	set_bit(EV_SW, hall_idev->evbit);
	set_bit(EV_SYN, hall_idev->evbit);
	input_set_capability(hall_idev, EV_SW, SW_LID);
	ret = input_register_device(hall_idev);
	if (ret) {
		HALLSEN_ERR("register input dev fail!\n");
		goto hall_err_free_input;
	}

	/* initial state, so userspace sees the lid switch right away */
	hallsen_report_lid();

	// hall_notifier.notifier_call = fb_notifier_callback;
	/* ret = fb_register_client(&hall_notifier);
	if (ret) {
		HALLSEN_ERR("register fbno fail!\n");
		return ret;
	} */
	ret = hallsen_create_attr(&hallsen_driver.driver);
	if (ret) {
		HALLSEN_ERR("create attribute err = %d\n", ret);
		goto hall_err_unregister_input;
	}

	hallsen_meizu_sysfs_register(pdev);

	HALLSEN_LOG("hallsen_drv probe ok, lid %s\n",
		    hallsen_gpio_read() ? "open" : "closed");
	return 0;

hall_err_unregister_input:
	input_unregister_device(hall_idev);
hall_err_free_input:
	input_free_device(hall_idev);
	hall_idev = NULL;
hall_err_free_irq:
	if (hallsen_irq) {
		free_irq(hallsen_irq, NULL);
		hallsen_irq = 0;
	}
	return ret;
}

static int hallsen_remove(struct platform_device *pdev)
{
	/* the work handler touches hall_idev and re-enables the irq */
	cancel_work_sync(&hall_eint_work);

	if (hallsen_irq) {
		free_irq(hallsen_irq, NULL);
		hallsen_irq = 0;
	}

	hallsen_meizu_sysfs_unregister();

	input_unregister_device(hall_idev);
	hall_idev = NULL;

	if (hallsen_delete_attr(&hallsen_driver.driver))
		HALLSEN_ERR("hallsen_delete_attr fail\n");

	return 0;
}

static int hallsen_suspend(struct device *device)
{				/* wake up */
	return 0;
}

static int hallsen_resume(struct device *device)
{				/* wake up */
	hallsen_report_lid();
	return 0;
}

static int __init hallsen_init(void)
{
	int ret = 0;

	ret = platform_driver_register(&hallsen_driver);
	if (ret)
		HALLSEN_ERR("platform_driver_register error:(%d)\n", ret);
	else
		HALLSEN_LOG("platform_driver_register done!\n");

	HALLSEN_LOG("Hall driver init done!\n");
	return ret;

}

static void __exit hallsen_exit(void)
{
	platform_driver_unregister(&hallsen_driver);

	HALLSEN_LOG("Hall driver exit Done!\n");
}

module_init(hallsen_init);
module_exit(hallsen_exit);

MODULE_AUTHOR("LiLiwen");
MODULE_DESCRIPTION("HALL Sensor BU52013HFV driver");
MODULE_LICENSE("GPL");
