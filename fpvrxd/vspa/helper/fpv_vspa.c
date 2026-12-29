// SPDX-License-Identifier: GPL-2.0
/*
 * fpv_vspa - switch the LA9310 VSPA between the fpv image and the stock image on an
 * unchanged DCS, through la9310rfnm's exported parked-core swap.
 *
 * No change to the
 * deployed la9310shiva / la9310rfnm: this module only calls their GPL exports.
 *
 *   /sys/kernel/fpv_vspa/swap_in    (WO) rfnm_vspa_kernel_swap(0x10)  fpv image (caps 1<<4 only)
 *   /sys/kernel/fpv_vspa/swap_back  (WO) rfnm_vspa_kernel_swap(0x03)  stock STREAMING_BASE|DEEP_DECIM (apm-stock)
 *   /sys/kernel/fpv_vspa/status     (RO) last op, return code, duration, running image has 0x10 / 0x03
 *
 * Any write triggers the op; the write returns the swap's return code (0 = BOOTED), so
 * `echo 1 > swap_in` fails visibly. swap_in refuses (-ENOENT) without touching the radio
 * when no registered image provides 0x10 (register the .eld first), and is a no-op when the
 * running image already provides it. The caps are fixed here on purpose: the fpv image must
 * never be selected for a stock caps set.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/mutex.h>
#include <linux/ktime.h>

#define FPV_CAP		(1u << 4)
#define STOCK_CAPS	0x03u	/* STREAMING_BASE | DEEP_DECIM: what an RX-only apply asks for */

/* la9310rfnm (la9310_rfnm.c, rfnm-la9310-driver a564201 l. 4849) */
extern int rfnm_vspa_kernel_swap(uint32_t required_caps);
/* la9310shiva (la9310_vspa_registry.c) */
extern int rfnm_vspa_registry_has(u32 caps);
extern int rfnm_vspa_running_has(u32 caps);

static DEFINE_MUTEX(fpv_lock);
static struct kobject *fpv_kobj;
static const char *last_op = "none";
static int last_rc;
static s64 last_us;

static int fpv_swap(const char *op, u32 caps)
{
	ktime_t t0;
	int rc;

	if (!rfnm_vspa_registry_has(caps)) {
		pr_err("fpv_vspa: %s: no registered VSPA image provides caps %02x - register it first\n", op, caps);
		return -ENOENT;
	}
	if (rfnm_vspa_running_has(caps)) {
		pr_info("fpv_vspa: %s: running image already provides caps %02x - nothing to do\n", op, caps);
		last_op = op;
		last_rc = 0;
		last_us = 0;
		return 0;
	}
	pr_info("fpv_vspa: %s: rfnm_vspa_kernel_swap(%02x)\n", op, caps);
	t0 = ktime_get();
	rc = rfnm_vspa_kernel_swap(caps);
	last_us = ktime_us_delta(ktime_get(), t0);
	last_op = op;
	last_rc = rc;
	pr_info("fpv_vspa: %s: rc %d after %lld us\n", op, rc, last_us);
	return rc;
}

static ssize_t swap_in_store(struct kobject *k, struct kobj_attribute *a, const char *buf, size_t n)
{
	int rc;

	mutex_lock(&fpv_lock);
	rc = fpv_swap("swap_in", FPV_CAP);
	mutex_unlock(&fpv_lock);
	return rc ? rc : n;
}

static ssize_t swap_back_store(struct kobject *k, struct kobj_attribute *a, const char *buf, size_t n)
{
	int rc;

	mutex_lock(&fpv_lock);
	rc = fpv_swap("swap_back", STOCK_CAPS);
	mutex_unlock(&fpv_lock);
	return rc ? rc : n;
}

static ssize_t status_show(struct kobject *k, struct kobj_attribute *a, char *buf)
{
	ssize_t n;

	mutex_lock(&fpv_lock);
	n = sysfs_emit(buf, "last %s rc %d us %lld running_has_10 %d running_has_03 %d\n",
		       last_op, last_rc, last_us, rfnm_vspa_running_has(FPV_CAP),
		       rfnm_vspa_running_has(STOCK_CAPS));
	mutex_unlock(&fpv_lock);
	return n;
}

static struct kobj_attribute swap_in_attr = __ATTR_WO(swap_in);
static struct kobj_attribute swap_back_attr = __ATTR_WO(swap_back);
static struct kobj_attribute status_attr = __ATTR_RO(status);

static struct attribute *fpv_attrs[] = {
	&swap_in_attr.attr,
	&swap_back_attr.attr,
	&status_attr.attr,
	NULL,
};

static const struct attribute_group fpv_group = {
	.attrs = fpv_attrs,
};

static int __init fpv_vspa_init(void)
{
	int rc;

	fpv_kobj = kobject_create_and_add("fpv_vspa", kernel_kobj);
	if (!fpv_kobj)
		return -ENOMEM;
	rc = sysfs_create_group(fpv_kobj, &fpv_group);
	if (rc) {
		kobject_put(fpv_kobj);
		return rc;
	}
	pr_info("fpv_vspa: loaded (/sys/kernel/fpv_vspa: swap_in caps %02x, swap_back caps %02x)\n",
		FPV_CAP, STOCK_CAPS);
	return 0;
}

static void __exit fpv_vspa_exit(void)
{
	sysfs_remove_group(fpv_kobj, &fpv_group);
	kobject_put(fpv_kobj);
	pr_info("fpv_vspa: unloaded (no swap on unload; the running image stays)\n");
}

module_init(fpv_vspa_init);
module_exit(fpv_vspa_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("fpvrxd: VSPA image swap helper over rfnm_vspa_kernel_swap");
MODULE_SOFTDEP("pre: la9310rfnm");
