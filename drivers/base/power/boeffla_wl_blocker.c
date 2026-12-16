/*
 * Author: andip71, 01.09.2017
 *
 * Version 1.2.0
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

/*
 * Change log:
 *
 * 1.2.0 (2026-08-30)
 *   - Curate the default list for portability across MTK/QCOM
 *   - Match whole ';'-delimited names, not any substring
 *   - Never block a hard wakeup event; restore pm_system_wakeup()
 *   - Blocked events no longer arm the wakeup-source expiry timer
 *   - Split out a side-effect-free predicate for the diagnostic walker
 *   - Fix the active flag, list capacities and terminator bounds
 *
 * 1.1.0 (01.09.2017)
 *   - By default, the following wakelocks are blocked in an own list
 *     qcom_rx_wakelock, wlan, wlan_wow_wl, wlan_extscan_wl, NETLINK
 *
 * 1.0.1 (29.08.2017)
 *   - Add killing wakelock when currently active
 *
 * 1.0.0 (28.08.2017)
 *   - Initial version
 *
 */

#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/device.h>
#include <linux/miscdevice.h>
#include <linux/printk.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include "boeffla_wl_blocker.h"


/*****************************************/
// Variables
/*****************************************/

char list_wl[LENGTH_LIST_WL] = {0};
char list_wl_default[LENGTH_LIST_WL_DEFAULT] = LIST_WL_DEFAULT;
static DEFINE_MUTEX(wl_blocker_lock);


/*****************************************/
// internal functions
/*****************************************/

static int build_search_string(const char *list1, const char *list2)
{
	struct wl_search_buf *next, *old;
	size_t len = strlen(list1) + strlen(list2) + 4;

	next = kzalloc(sizeof(*next) + len, GFP_KERNEL);
	if (!next)
		return -ENOMEM;

	next->dynamic = true;
	scnprintf(next->buf, len, ";%s;%s;", list1, list2);

	old = rcu_replace_pointer(wl_blocker_search, next,
				  lockdep_is_held(&wl_blocker_lock));
	WRITE_ONCE(wl_blocker_active, list1[0] || list2[0]);

	if (old && old->dynamic)
		kfree_rcu(old, rcu);

	return 0;
}


/*****************************************/
// sysfs interface functions
/*****************************************/

// show list of user configured wakelocks
static ssize_t wakelock_blocker_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	ssize_t ret;

	mutex_lock(&wl_blocker_lock);
	ret = sysfs_emit(buf, "%s\n", list_wl);
	mutex_unlock(&wl_blocker_lock);
	return ret;
}


// store list of user configured wakelocks
static ssize_t wakelock_blocker_store(struct device * dev, struct device_attribute *attr,
			     const char * buf, size_t n)
{
	size_t len = strnlen(buf, n);
	const char *nl = memchr(buf, '\n', len);

	if (nl)
		len = nl - buf;

	/* '>=': the terminator below needs the last byte. */
	if (len >= LENGTH_LIST_WL)
		return -EINVAL;

	// store user configured wakelock list and rebuild search string
	mutex_lock(&wl_blocker_lock);
	{
		char *tmp = kstrndup(buf, len, GFP_KERNEL);

		if (!tmp) {
			mutex_unlock(&wl_blocker_lock);
			return -ENOMEM;
		}
		if (build_search_string(list_wl_default, tmp)) {
			kfree(tmp);
			mutex_unlock(&wl_blocker_lock);
			return -ENOMEM;
		}
		memcpy(list_wl, tmp, len + 1);
		kfree(tmp);
	}
	mutex_unlock(&wl_blocker_lock);

	return n;
}


// show list of default, predefined wakelocks
static ssize_t wakelock_blocker_default_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	ssize_t ret;

	mutex_lock(&wl_blocker_lock);
	ret = sysfs_emit(buf, "%s\n", list_wl_default);
	mutex_unlock(&wl_blocker_lock);
	return ret;
}


// store list of default, predefined wakelocks
static ssize_t wakelock_blocker_default_store(struct device * dev, struct device_attribute *attr,
			     const char * buf, size_t n)
{
	size_t len = strnlen(buf, n);
	const char *nl = memchr(buf, '\n', len);

	if (nl)
		len = nl - buf;

	/* '>=': the terminator below needs the last byte. */
	if (len >= LENGTH_LIST_WL_DEFAULT)
		return -EINVAL;

	// store default, predefined wakelock list and rebuild search string
	mutex_lock(&wl_blocker_lock);
	{
		char *tmp = kstrndup(buf, len, GFP_KERNEL);

		if (!tmp) {
			mutex_unlock(&wl_blocker_lock);
			return -ENOMEM;
		}
		if (build_search_string(tmp, list_wl)) {
			kfree(tmp);
			mutex_unlock(&wl_blocker_lock);
			return -ENOMEM;
		}
		memcpy(list_wl_default, tmp, len + 1);
		kfree(tmp);
	}
	mutex_unlock(&wl_blocker_lock);

	return n;
}


// show debug information of driver internals
static ssize_t debug_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct wl_search_buf *cur;
	ssize_t ret;

	mutex_lock(&wl_blocker_lock);
	cur = rcu_dereference_protected(wl_blocker_search,
					lockdep_is_held(&wl_blocker_lock));
	ret = sysfs_emit(buf,
			 "Debug status: %d\n\nUser list: %s\nDefault list: %s\n"
			 "Search list: %s\nActive: %d\n",
			 READ_ONCE(wl_blocker_debug), list_wl, list_wl_default,
			 cur ? cur->buf : "", READ_ONCE(wl_blocker_active));
	mutex_unlock(&wl_blocker_lock);
	return ret;
}


// store debug mode on/off (1/0)
static ssize_t debug_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	WRITE_ONCE(wl_blocker_debug, val);

	return count;
}


static ssize_t version_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	// return version information
	return scnprintf(buf, PAGE_SIZE, "%s\n", BOEFFLA_WL_BLOCKER_VERSION);
}



/*****************************************/
// Initialize sysfs objects
/*****************************************/

// define objects
static DEVICE_ATTR_RW(wakelock_blocker);
static DEVICE_ATTR_RW(wakelock_blocker_default);
static DEVICE_ATTR_RW(debug);
static DEVICE_ATTR_RO(version);

// define attributes
static struct attribute *boeffla_wl_blocker_attributes[] = {
	&dev_attr_wakelock_blocker.attr,
	&dev_attr_wakelock_blocker_default.attr,
	&dev_attr_debug.attr,
	&dev_attr_version.attr,
	NULL
};

// define attribute group
static struct attribute_group boeffla_wl_blocker_control_group = {
	.attrs = boeffla_wl_blocker_attributes,
};

static const struct attribute_group *boeffla_wl_blocker_groups[] = {
	&boeffla_wl_blocker_control_group,
	NULL
};

// define control device
static struct miscdevice boeffla_wl_blocker_control_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "boeffla_wakelock_blocker",
	.groups = boeffla_wl_blocker_groups,
};


/*****************************************/
// Driver init and exit functions
/*****************************************/

static int boeffla_wl_blocker_init(void)
{
	int ret;

	// initialize default search string
	mutex_lock(&wl_blocker_lock);
	build_search_string(list_wl_default, list_wl);
	mutex_unlock(&wl_blocker_lock);

	// register boeffla wakelock blocker control device with attribute groups
	ret = misc_register(&boeffla_wl_blocker_control_device);
	if (ret) {
		pr_err("Boeffla WL blocker: misc_register failed: %d\n", ret);
		return ret;
	}
	pr_info("Boeffla WL blocker: driver version %s started\n", BOEFFLA_WL_BLOCKER_VERSION);

	return 0;
}


static void boeffla_wl_blocker_exit(void)
{
	misc_deregister(&boeffla_wl_blocker_control_device);
	pr_info("Boeffla WL blocker: driver stopped\n");
}


/* define driver entry points */
module_init(boeffla_wl_blocker_init);
module_exit(boeffla_wl_blocker_exit);
