// SPDX-License-Identifier: GPL-2.0-only
/*
 * JIIOV fingerprint sensor board-control driver.
 *
 * The JIIOV sensor on the Motorola Edge 2025 (oulu, MT6878) sits on SPI1
 * chip select 1 (GPIO60 CLK, GPIO61 CSB, GPIO62 MO, GPIO63 MI), with
 * MT6369 VFP 3.3 V on vdd-supply, reset on GPIO155 and an active-high
 * interrupt on GPIO8.  Stock Android drives it through the JIIOV ANC
 * trustlet (Kinibi TA 0302) plus DrSpi (031c) in the secure world, with
 * the GPL-2.0 anc_fps_mmi.ko as the normal-world board-control driver
 * (netlink protocol 30).
 *
 * Mainline has no JIIOV driver and no Kinibi security partition up yet,
 * so this driver does only what the normal world provably owns:
 *  - powers the sensor from vdd-supply and pulses reset-gpios;
 *  - counts interrupts and wakes poll()/read() waiters (threaded IRQ);
 *  - sends a one-byte event to the last netlink protocol 30 listener;
 *  - accepts the stock anc_fps_mmi.ko 0x61xx ioctls that the vendor
 *    anc.hal.so issues (magic 'a', including 0x40106112 and 0x80016113),
 *    including the refcounted SPI1 clock hold requested around secure-world
 *    DrSpi transfers.
 *
 * The stock sysfs attributes (pinctl_set, device_power, hw_reset, irq_set,
 * netlink_event, resource_set) are not implemented; the observed vendor
 * anc.hal.so uses only the ioctls.  No images or templates pass through
 * this driver.  Normal-world SPI transfers are not exposed: stock SPI1 is
 * marked tee-only and the secure world (DrSpi) performs the sensor
 * transfers once Kinibi is up.
 */

#include <linux/capability.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netlink.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/poll.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/refcount.h>
#include <linux/regulator/consumer.h>
#include <linux/skbuff.h>
#include <linux/spi/spi.h>
#include <linux/wait.h>
#include <uapi/linux/jiiov-fp.h>
#include <net/net_namespace.h>
#include <net/sock.h>

#define JIIOV_FP_DEV_NAME	"jiiov_fp"
#define JIIOV_FP_NETLINK_PROTO	30
#define JIIOV_FP_NETLINK_MAX	31
#define JIIOV_FP_NET_EVENT_IRQ	1
#define JIIOV_FP_NETLINK_MSG_SIZE 32
#define JIIOV_FP_RESET_SETTLE_MS 5

struct jiiov_fp {
	struct device *dev;
	struct spi_device *spi;
	struct miscdevice misc;
	struct regulator *vdd;
	struct gpio_desc *reset;
	struct pinctrl *pinctrl;
	struct pinctrl_state *state_reset_low;
	struct pinctrl_state *state_reset_high;
	struct pinctrl_state *state_irq_default;
	struct sock *nl_sk;
	u32 nl_portid;
	u32 netlink_proto;
	int irq;

	struct mutex lock;	/* protects power, users, irq state, counters */
	wait_queue_head_t readq;
	refcount_t refs;	/* device plus open files */
	unsigned int users;
	unsigned int clk_holds;
	u32 irq_count;
	u32 last_read;
	u32 reset_count;
	bool powered;
	bool irq_enabled;
	bool irq_masked;
	bool removing;
	char product_id[17];
};

/* One sensor per phone; the netlink input callback has no context pointer. */
static struct jiiov_fp *jiiov_fp_dev;
static DEFINE_SPINLOCK(jiiov_fp_nl_lock);

static bool enable_on_boot;
module_param(enable_on_boot, bool, 0444);
MODULE_PARM_DESC(enable_on_boot,
		 "Power the sensor and enable the IRQ at probe time");

static void jiiov_fp_put(struct jiiov_fp *fp)
{
	if (refcount_dec_and_test(&fp->refs))
		kfree(fp);
}

static void jiiov_fp_dev_put(void *data)
{
	jiiov_fp_put(data);
}

static void jiiov_fp_nl_input(struct sk_buff *skb)
{
	const struct nlmsghdr *nlh;

	if (!netlink_capable(skb, CAP_SYS_ADMIN))
		return;
	if (skb->len < NLMSG_HDRLEN)
		return;
	nlh = nlmsg_hdr(skb);
	if (nlh->nlmsg_len < NLMSG_HDRLEN || skb->len < nlh->nlmsg_len)
		return;

	/* The HAL sends one message to register its netlink port ID. */
	spin_lock_bh(&jiiov_fp_nl_lock);
	if (jiiov_fp_dev)
		jiiov_fp_dev->nl_portid = NETLINK_CB(skb).portid;
	spin_unlock_bh(&jiiov_fp_nl_lock);
}

static void jiiov_fp_nl_send(struct jiiov_fp *fp, u8 event)
{
	struct nlmsghdr *nlh;
	struct sk_buff *skb;
	u32 portid;

	spin_lock_bh(&jiiov_fp_nl_lock);
	portid = fp->nl_portid;
	spin_unlock_bh(&jiiov_fp_nl_lock);
	if (!portid)
		return;

	skb = nlmsg_new(JIIOV_FP_NETLINK_MSG_SIZE, GFP_ATOMIC);
	if (!skb)
		return;
	nlh = nlmsg_put(skb, 0, 0, 0, JIIOV_FP_NETLINK_MSG_SIZE, 0);
	if (!nlh) {
		kfree_skb(skb);
		return;
	}
	memset(nlmsg_data(nlh), 0, JIIOV_FP_NETLINK_MSG_SIZE);
	*(u8 *)nlmsg_data(nlh) = event;

	if (netlink_unicast(fp->nl_sk, skb, portid, MSG_DONTWAIT) < 0)
		dev_dbg(fp->dev, "netlink event %u not delivered\n", event);
}

static irqreturn_t jiiov_fp_irq_thread(int irq, void *data)
{
	struct jiiov_fp *fp = data;

	if (READ_ONCE(fp->irq_masked))
		return IRQ_HANDLED;

	WRITE_ONCE(fp->irq_count, READ_ONCE(fp->irq_count) + 1);
	wake_up_interruptible(&fp->readq);
	jiiov_fp_nl_send(fp, JIIOV_FP_NET_EVENT_IRQ);

	return IRQ_HANDLED;
}

static void jiiov_fp_select_state(struct jiiov_fp *fp,
				  struct pinctrl_state *state,
				  const char *name)
{
	if (state && pinctrl_select_state(fp->pinctrl, state))
		dev_warn(fp->dev, "failed to select pinctrl state %s\n",
			 name);
}

static int jiiov_fp_power_on_locked(struct jiiov_fp *fp)
{
	int ret;

	if (fp->powered)
		return 0;

	if (fp->vdd) {
		ret = regulator_enable(fp->vdd);
		if (ret)
			return ret;
		usleep_range(10000, 11000);
	}
	jiiov_fp_select_state(fp, fp->state_reset_high, "anc_reset_high");
	gpiod_set_value_cansleep(fp->reset, 0);
	usleep_range(5000, 6000);
	fp->powered = true;
	dev_dbg(fp->dev, "sensor powered\n");

	return 0;
}

static void jiiov_fp_power_off_locked(struct jiiov_fp *fp)
{
	if (!fp->powered)
		return;

	jiiov_fp_select_state(fp, fp->state_reset_low, "anc_reset_low");
	gpiod_set_value_cansleep(fp->reset, 1);
	usleep_range(1000, 1100);
	if (fp->vdd)
		regulator_disable(fp->vdd);
	fp->powered = false;
	dev_dbg(fp->dev, "sensor powered off\n");
}

static void jiiov_fp_reset_locked(struct jiiov_fp *fp)
{
	jiiov_fp_select_state(fp, fp->state_reset_low, "anc_reset_low");
	gpiod_set_value_cansleep(fp->reset, 1);
	msleep(JIIOV_FP_RESET_SETTLE_MS);
	jiiov_fp_select_state(fp, fp->state_reset_high, "anc_reset_high");
	gpiod_set_value_cansleep(fp->reset, 0);
	usleep_range(5000, 6000);
	fp->reset_count++;
}

static void jiiov_fp_irq_enable(struct jiiov_fp *fp, bool enable)
{
	if (fp->irq_enabled == enable)
		return;

	if (enable)
		enable_irq(fp->irq);
	else
		disable_irq(fp->irq);
	fp->irq_enabled = enable;
}

static void jiiov_fp_fill_status(struct jiiov_fp *fp,
				 struct jiiov_fp_status *st)
{
	memset(st, 0, sizeof(*st));
	st->powered = fp->powered;
	st->users = fp->users;
	st->irq_count = READ_ONCE(fp->irq_count);
	st->reset_count = fp->reset_count;
}

static int jiiov_fp_clk_open_locked(struct jiiov_fp *fp)
{
	struct device *ctrl_dev = fp->spi->controller->dev.parent;
	int ret;

	if (!ctrl_dev)
		return -ENODEV;

	ret = pm_runtime_get_sync(ctrl_dev);
	if (ret < 0) {
		pm_runtime_put_noidle(ctrl_dev);
		return ret;
	}
	fp->clk_holds++;
	return 0;
}

static void jiiov_fp_clk_close_locked(struct jiiov_fp *fp)
{
	struct device *ctrl_dev = fp->spi->controller->dev.parent;

	if (!fp->clk_holds)
		return;

	fp->clk_holds--;
	if (!fp->clk_holds && ctrl_dev)
		pm_runtime_put(ctrl_dev);
}

static void jiiov_fp_clk_release_all_locked(struct jiiov_fp *fp)
{
	while (fp->clk_holds)
		jiiov_fp_clk_close_locked(fp);
}

static long jiiov_fp_stock_ioctl(struct jiiov_fp *fp, unsigned int cmd,
				 void __user *uarg)
{
	switch (cmd) {
	case JIIOV_FP_STOCK_IOC_RESET:
		jiiov_fp_reset_locked(fp);
		return 0;
	case JIIOV_FP_STOCK_IOC_REQUEST_RESOURCE:
	case JIIOV_FP_STOCK_IOC_RELEASE_RESOURCE:
		return 0;
	case JIIOV_FP_STOCK_IOC_ENABLE_IRQ:
	case JIIOV_FP_STOCK_IOC_IRQ_INIT:
		jiiov_fp_irq_enable(fp, true);
		return 0;
	case JIIOV_FP_STOCK_IOC_DISABLE_IRQ:
	case JIIOV_FP_STOCK_IOC_IRQ_DEINIT:
		jiiov_fp_irq_enable(fp, false);
		return 0;
	case JIIOV_FP_STOCK_IOC_SET_IRQ_MASK:
		WRITE_ONCE(fp->irq_masked, true);
		return 0;
	case JIIOV_FP_STOCK_IOC_CLEAR_IRQ_MASK:
		WRITE_ONCE(fp->irq_masked, false);
		return 0;
	case JIIOV_FP_STOCK_IOC_OPEN_SPI_CLK:
		return jiiov_fp_clk_open_locked(fp);
	case JIIOV_FP_STOCK_IOC_CLOSE_SPI_CLK:
		jiiov_fp_clk_close_locked(fp);
		return 0;
	case JIIOV_FP_STOCK_IOC_CLEAR_TP_FLAG:
	case JIIOV_FP_STOCK_IOC_WAKE_LOCK:
	case JIIOV_FP_STOCK_IOC_WAKE_UNLOCK:
		return 0;
	case JIIOV_FP_STOCK_IOC_POWER_ON:
		return jiiov_fp_power_on_locked(fp);
	case JIIOV_FP_STOCK_IOC_POWER_OFF:
		jiiov_fp_power_off_locked(fp);
		return 0;
	case JIIOV_FP_STOCK_IOC_SET_SPI_SPEED:
	case JIIOV_FP_STOCK_IOC_REPORT_KEY_EVENT:
		/* Also unimplemented in stock anc_fps_mmi.ko. */
		return -EINVAL;
	case JIIOV_FP_STOCK_IOC_SET_PRODUCT_ID: {
		struct jiiov_fp_stock_product_id product;

		if (copy_from_user(&product, uarg, sizeof(product)))
			return -EFAULT;
		memcpy(fp->product_id, product.id, sizeof(product.id));
		fp->product_id[16] = '\0';
		return 0;
	}
	case JIIOV_FP_STOCK_IOC_GET_IRQ_PIN_LEVEL: {
		u8 level = 0;

		/* No GPIO-level readout is wired; report low like an idle line. */
		if (copy_to_user(uarg, &level, sizeof(level)))
			return -EFAULT;
		return 0;
	}
	default:
		/* Stock accepts only the exact 0x61xx command values above. */
		return -EINVAL;
	}
}

static long jiiov_fp_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	struct jiiov_fp *fp = container_of(file->private_data, struct jiiov_fp,
					    misc);
	void __user *uarg = (void __user *)arg;
	struct jiiov_fp_status st;
	long ret = 0;

	if (_IOC_TYPE(cmd) == JIIOV_FP_STOCK_IOC_MAGIC) {
		mutex_lock(&fp->lock);
		if (fp->removing)
			ret = -ENODEV;
		else
			ret = jiiov_fp_stock_ioctl(fp, cmd, uarg);
		mutex_unlock(&fp->lock);
		return ret;
	}
	if (_IOC_TYPE(cmd) != JIIOV_FP_IOC_MAGIC)
		return -ENOTTY;

	mutex_lock(&fp->lock);
	if (fp->removing) {
		ret = -ENODEV;
		goto unlock;
	}
	switch (cmd) {
	case JIIOV_FP_IOC_POWER_ON:
		ret = jiiov_fp_power_on_locked(fp);
		if (!ret)
			jiiov_fp_irq_enable(fp, true);
		break;
	case JIIOV_FP_IOC_POWER_OFF:
		jiiov_fp_irq_enable(fp, false);
		jiiov_fp_power_off_locked(fp);
		break;
	case JIIOV_FP_IOC_RESET:
		if (!fp->powered) {
			ret = -ENODEV;
			break;
		}
		jiiov_fp_reset_locked(fp);
		break;
	case JIIOV_FP_IOC_GET_STATUS:
		jiiov_fp_fill_status(fp, &st);
		if (copy_to_user(uarg, &st, sizeof(st)))
			ret = -EFAULT;
		break;
	default:
		ret = -ENOTTY;
		break;
	}
unlock:
	mutex_unlock(&fp->lock);

	return ret;
}

static ssize_t jiiov_fp_read(struct file *file, char __user *buf,
			     size_t count, loff_t *ppos)
{
	struct jiiov_fp *fp = container_of(file->private_data, struct jiiov_fp,
					    misc);
	struct jiiov_fp_status st;
	int ret;

	if (count < sizeof(st))
		return -EINVAL;

	for (;;) {
		mutex_lock(&fp->lock);
		if (fp->removing) {
			mutex_unlock(&fp->lock);
			return -ENODEV;
		}
		if (READ_ONCE(fp->irq_count) != fp->last_read)
			break;
		mutex_unlock(&fp->lock);
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(fp->readq,
					       READ_ONCE(fp->irq_count) !=
					       fp->last_read ||
					       READ_ONCE(fp->removing));
		if (ret)
			return ret;
	}

	fp->last_read = READ_ONCE(fp->irq_count);
	jiiov_fp_fill_status(fp, &st);
	mutex_unlock(&fp->lock);

	if (copy_to_user(buf, &st, sizeof(st)))
		return -EFAULT;
	*ppos += sizeof(st);

	return sizeof(st);
}

static __poll_t jiiov_fp_poll(struct file *file, poll_table *wait)
{
	struct jiiov_fp *fp = container_of(file->private_data, struct jiiov_fp,
					    misc);
	__poll_t mask = 0;

	poll_wait(file, &fp->readq, wait);
	mutex_lock(&fp->lock);
	if (fp->removing)
		mask = EPOLLERR | EPOLLHUP;
	else if (READ_ONCE(fp->irq_count) != fp->last_read)
		mask |= EPOLLIN | EPOLLRDNORM;
	mutex_unlock(&fp->lock);

	return mask;
}

static int jiiov_fp_open(struct inode *inode, struct file *file)
{
	struct jiiov_fp *fp = container_of(file->private_data, struct jiiov_fp,
					    misc);
	int ret = 0;

	mutex_lock(&fp->lock);
	if (fp->removing) {
		ret = -ENODEV;
		goto out;
	}
	if (!fp->users) {
		ret = jiiov_fp_power_on_locked(fp);
		if (ret)
			goto out;
		jiiov_fp_irq_enable(fp, true);
	}
	fp->users++;
	refcount_inc(&fp->refs);
out:
	mutex_unlock(&fp->lock);

	return ret ?: stream_open(inode, file);
}

static int jiiov_fp_release(struct inode *inode, struct file *file)
{
	struct jiiov_fp *fp = container_of(file->private_data, struct jiiov_fp,
					    misc);
	bool had_user = false;

	mutex_lock(&fp->lock);
	if (fp->users) {
		had_user = true;
		if (!--fp->users && !fp->removing) {
			jiiov_fp_irq_enable(fp, false);
			jiiov_fp_clk_release_all_locked(fp);
			jiiov_fp_power_off_locked(fp);
		}
	}
	mutex_unlock(&fp->lock);
	if (had_user)
		jiiov_fp_put(fp);

	return 0;
}

static const struct file_operations jiiov_fp_fops = {
	.owner = THIS_MODULE,
	.open = jiiov_fp_open,
	.release = jiiov_fp_release,
	.read = jiiov_fp_read,
	.poll = jiiov_fp_poll,
	.unlocked_ioctl = jiiov_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void jiiov_fp_nl_release(void *data)
{
	struct jiiov_fp *fp = data;

	if (!fp->nl_sk)
		return;

	spin_lock_bh(&jiiov_fp_nl_lock);
	if (jiiov_fp_dev == fp)
		jiiov_fp_dev = NULL;
	spin_unlock_bh(&jiiov_fp_nl_lock);
	netlink_kernel_release(fp->nl_sk);
	fp->nl_sk = NULL;
}

static void jiiov_fp_teardown(void *data)
{
	struct jiiov_fp *fp = data;

	/*
	 * Stop new opens, remove the device node, and quiesce the sensor.
	 * Open descriptors keep fp alive through refs; they only return
	 * -ENODEV (or EPOLLHUP) once removing is set, so teardown does not
	 * block waiting for user space to close them.
	 */
	mutex_lock(&fp->lock);
	fp->removing = true;
	mutex_unlock(&fp->lock);

	misc_deregister(&fp->misc);

	mutex_lock(&fp->lock);
	if (fp->irq_enabled) {
		disable_irq(fp->irq);
		fp->irq_enabled = false;
	}
	jiiov_fp_clk_release_all_locked(fp);
	jiiov_fp_power_off_locked(fp);
	mutex_unlock(&fp->lock);

	wake_up_interruptible_all(&fp->readq);
}

static int jiiov_fp_probe(struct spi_device *spi)
{
	struct netlink_kernel_cfg nl_cfg = { .input = jiiov_fp_nl_input };
	struct device *dev = &spi->dev;
	struct jiiov_fp *fp;
	struct pinctrl_state *s;
	u32 netlink_proto = JIIOV_FP_NETLINK_PROTO;
	int ret;

	if (jiiov_fp_dev)
		return dev_err_probe(dev, -EBUSY,
				     "only one JIIOV sensor is supported\n");

	device_property_read_u32(dev, "netlink-event", &netlink_proto);
	if (netlink_proto == 0 || netlink_proto > JIIOV_FP_NETLINK_MAX)
		return dev_err_probe(dev, -EINVAL,
				     "invalid netlink-event %u\n",
				     netlink_proto);

	fp = kzalloc_obj(*fp);
	if (!fp)
		return -ENOMEM;
	fp->dev = dev;
	fp->spi = spi;
	fp->netlink_proto = netlink_proto;
	spi_set_drvdata(spi, fp);
	mutex_init(&fp->lock);
	init_waitqueue_head(&fp->readq);
	refcount_set(&fp->refs, 1);
	/*
	 * Registered first so devres runs it last: open descriptors keep
	 * fp allocated until their release even if the device is removed.
	 */
	ret = devm_add_action_or_reset(dev, jiiov_fp_dev_put, fp);
	if (ret)
		return ret;

	fp->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp->reset))
		return dev_err_probe(dev, PTR_ERR(fp->reset),
				     "failed to get reset GPIO\n");

	fp->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(fp->vdd)) {
		ret = PTR_ERR(fp->vdd);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret,
					     "failed to get vdd supply\n");
		fp->vdd = NULL;
		dev_warn(dev, "no vdd supply\n");
	}

	fp->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(fp->pinctrl)) {
		ret = PTR_ERR(fp->pinctrl);
		if (ret == -EPROBE_DEFER)
			return ret;
		fp->pinctrl = NULL;
	} else {
		fp->state_reset_low =
			pinctrl_lookup_state(fp->pinctrl, "anc_reset_low");
		if (IS_ERR(fp->state_reset_low))
			fp->state_reset_low = NULL;
		fp->state_reset_high =
			pinctrl_lookup_state(fp->pinctrl, "anc_reset_high");
		if (IS_ERR(fp->state_reset_high))
			fp->state_reset_high = NULL;
		fp->state_irq_default =
			pinctrl_lookup_state(fp->pinctrl, "anc_irq_default");
		if (IS_ERR(fp->state_irq_default))
			fp->state_irq_default = NULL;
		/* Start from the stock reset-asserted pin state. */
		s = fp->state_reset_low;
		if (s)
			jiiov_fp_select_state(fp, s, "anc_reset_low");
		s = fp->state_irq_default;
		if (s)
			jiiov_fp_select_state(fp, s, "anc_irq_default");
	}

	fp->irq = spi->irq;
	if (fp->irq <= 0)
		return dev_err_probe(dev, -ENXIO, "no interrupt specified\n");
	ret = devm_request_threaded_irq(dev, fp->irq, NULL,
					jiiov_fp_irq_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"jiiov-fp", fp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	fp->nl_sk = netlink_kernel_create(&init_net, fp->netlink_proto,
					  &nl_cfg);
	if (!fp->nl_sk)
		return dev_err_probe(dev, -ENOMEM,
				     "failed to create netlink socket %u\n",
				     fp->netlink_proto);
	spin_lock_bh(&jiiov_fp_nl_lock);
	jiiov_fp_dev = fp;
	spin_unlock_bh(&jiiov_fp_nl_lock);
	ret = devm_add_action_or_reset(dev, jiiov_fp_nl_release, fp);
	if (ret)
		return ret;

	fp->misc.minor = MISC_DYNAMIC_MINOR;
	fp->misc.name = JIIOV_FP_DEV_NAME;
	fp->misc.fops = &jiiov_fp_fops;
	fp->misc.parent = dev;
	ret = misc_register(&fp->misc);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, jiiov_fp_teardown, fp);
	if (ret)
		return ret;

	if (device_property_read_bool(dev, "jiiov,enable-on-boot") ||
	    enable_on_boot) {
		mutex_lock(&fp->lock);
		ret = jiiov_fp_power_on_locked(fp);
		if (!ret)
			jiiov_fp_irq_enable(fp, true);
		mutex_unlock(&fp->lock);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to power sensor at probe\n");
	}

	dev_info(dev, "irq %d, supply %s, netlink %u, spi %u Hz\n",
		 fp->irq, fp->vdd ? "switched" : "none",
		 fp->netlink_proto, spi->max_speed_hz);

	return 0;
}

static const struct of_device_id jiiov_fp_of_match[] = {
	{ .compatible = "jiiov,fingerprint" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jiiov_fp_of_match);

static const struct spi_device_id jiiov_fp_spi_ids[] = {
	{ "fingerprint", 0 },
	{ "jiiov-fingerprint", 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(spi, jiiov_fp_spi_ids);

static struct spi_driver jiiov_fp_driver = {
	.probe = jiiov_fp_probe,
	.driver = {
		.name = "jiiov-fp",
		.of_match_table = jiiov_fp_of_match,
		.suppress_bind_attrs = true,
	},
	.id_table = jiiov_fp_spi_ids,
};
module_spi_driver(jiiov_fp_driver);

MODULE_DESCRIPTION("JIIOV fingerprint sensor board control");
MODULE_LICENSE("GPL");
