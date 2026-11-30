// SPDX-License-Identifier: GPL-2.0-only
/* Hi3798CV200 resident-monitor suspend and IR-only soft-off (CVPM ABI 2). */
#include <linux/arm-smccc.h>
#include <linux/cpu.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/reboot.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#ifdef CONFIG_HI3798CV200_POWERKEY
#include <linux/input.h>
#include <linux/limits.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/kref.h>
#include <linux/workqueue.h>

#include "hi3798cv200-powerkey.h"
#endif
#include <uapi/linux/psci.h>

#include <asm/barrier.h>
#include <asm/memory.h>
#include <asm/smp_plat.h>
#include <asm/suspend.h>

#define CVPM_FID		0xc2003798
#define CVPM_MAGIC		0x4356504d
#define CVPM_ABI		2
#define CVPM_QUERY		0
#define CVPM_CONFIG		1
#define CVPM_ENTER		2
#define CVPM_LAST_WAKE		3
#define CVPM_CANCEL		4
#define CVPM_CONFIG_POWEROFF	5
#define CVPM_WAKE_IR		BIT(0)
#define CVPM_WAKE_TIMEOUT	BIT(1)
#define CVPM_WAKE_MASK		(CVPM_WAKE_IR | CVPM_WAKE_TIMEOUT)
#define CVPM_SYSTEM_OFF		BIT(2)
#define CVPM_CAPS		(CVPM_WAKE_MASK | CVPM_SYSTEM_OFF)
#define CVPM_TIMEOUT_DISABLED	U32_MAX

struct cvpm_config {
	u32 mask;
	u32 timeout;
	u32 ir_low;
	u32 ir_high;
};

struct cvpm_stats {
	u64 attempts;
	u64 resumes;
	u64 aborted;
	int last_error;
	int cancel_error;
	int wake_error;
	bool wake_valid;
	bool time_injected;
	u32 cause;
	u32 seconds;
	u32 ir_low;
	u32 ir_high;
};

struct cvpm {
	/* All state shared with sysfs is protected, including noirq updates. */
	spinlock_t lock;
	struct device *dev;
	u32 caps;
	struct cvpm_config config;
	struct cvpm_stats stats;
	bool active;
	bool prepared;
	bool resumed;
	bool poweroff;
	bool off_prepared;
	int off_error;
};

/* Suspend and sys-off callbacks and their owner outlive device unbinding. */
static struct cvpm cv200_pm = {
	.lock = __SPIN_LOCK_UNLOCKED(cv200_pm.lock),
};
static DEFINE_MUTEX(cvpm_probe_lock);

#ifdef CONFIG_HI3798CV200_POWERKEY
enum cvpm_key_action {
	CVPM_KEY_IGNORE,
	CVPM_KEY_SUSPEND,
	CVPM_KEY_POWEROFF,
};

struct cvpm_key {
	struct input_handle handle;
	struct list_head node;
	struct kref ref;
	struct delayed_work hold_work;
	struct cvpm_key_state state;
	u64 generation;
	bool connected;
};

/*
 * cv200_pm.lock protects policy, device states and the single action slot.
 * Lock order: input dev->mutex -> dev->event_lock -> cv200_pm.lock. Never
 * take either input lock with the policy lock held. Only a pending action
 * owns a key/device reference; committed PM work is controller-owned and
 * holds no input reference. Disconnect never waits for system sleep.
 */
static struct {
	struct list_head devices;
	struct workqueue_struct *wq;
	struct work_struct action_work;
	struct cvpm_key *job;
	struct task_struct *task;
	u64 job_generation;
	u64 generation;
	u64 dispatch_generation;
	enum cvpm_key_action job_action;
	enum cvpm_key_action short_action;
	enum cvpm_key_action long_action;
	u32 hold_ms;
	bool userspace;
	bool suspend_disabled;
	bool ready;
	bool blocked;
	bool shutdown;
	bool executing;
	u64 short_presses;
	u64 long_presses;
	u64 suspend_requests;
	u64 poweroff_requests;
	u64 attach_errors;
	int last_attach_error;
	int last_suspend_error;
} cvpm_keys;

static const char * const cvpm_key_actions[] = {
	[CVPM_KEY_IGNORE] = "ignore",
	[CVPM_KEY_SUSPEND] = "suspend",
	[CVPM_KEY_POWEROFF] = "poweroff",
};

static void cvpm_key_free(struct kref *ref)
{
	struct cvpm_key *key = container_of(ref, struct cvpm_key, ref);

	input_put_device(key->handle.dev);
	kfree(key);
}

static bool cvpm_key_enabled(void)
{
	return cvpm_keys.ready && !cvpm_keys.userspace &&
	       !cvpm_keys.blocked && !cvpm_keys.shutdown && !cvpm_keys.executing &&
	       system_state == SYSTEM_RUNNING && !cv200_pm.active &&
	       !cv200_pm.prepared && !cv200_pm.poweroff;
}

static void cvpm_key_invalidate(struct cvpm_key *key)
{
	key->generation++;
	cvpm_key_cancel(&key->state);
	cancel_delayed_work(&key->hold_work);
}

static void cvpm_keys_invalidate(void)
{
	struct cvpm_key *key;

	cvpm_keys.generation++;
	list_for_each_entry(key, &cvpm_keys.devices, node)
		cvpm_key_invalidate(key);
}

static void cvpm_key_queue(struct cvpm_key *key, enum cvpm_key_edge edge)
{
	enum cvpm_key_action action;

	if (edge == CVPM_KEY_NONE)
		return;
	if (edge == CVPM_KEY_LONG) {
		cvpm_keys.long_presses++;
		action = cvpm_keys.long_action;
	} else {
		cvpm_keys.short_presses++;
		action = cvpm_keys.short_action;
	}
	if (action == CVPM_KEY_IGNORE || cvpm_keys.job ||
	    !key->connected || !cvpm_key_enabled())
		return;
	kref_get(&key->ref);
	cvpm_keys.job = key;
	cvpm_keys.job_generation = key->generation;
	cvpm_keys.job_action = action;
	queue_work(cvpm_keys.wq, &cvpm_keys.action_work);
}

static bool cvpm_key_filter(struct input_handle *handle, unsigned int type,
			    unsigned int code, int value)
{
	struct cvpm_key *key = handle->private;
	struct input_dev *dev = handle->dev;
	enum cvpm_key_edge edge;
	bool passthrough, was_down, enabled;

	if (type != EV_KEY || code != KEY_POWER)
		return false;
	/* Input core holds event_lock and has already updated dev->key. */
	spin_lock(&cv200_pm.lock);
	was_down = key->state.down;
	passthrough = was_down ? key->state.passthrough :
		!cvpm_keys.ready || cvpm_keys.userspace;
	enabled = key->connected && cvpm_key_enabled() && !cvpm_keys.job &&
		  !dev->going_away && !dev->inhibited && !rcu_access_pointer(dev->grab);
	if (!enabled)
		cvpm_key_cancel(&key->state);
	edge = cvpm_key_event(&key->state, value, passthrough, enabled,
			      jiffies, msecs_to_jiffies(cvpm_keys.hold_ms));
	if (!value)
		cancel_delayed_work(&key->hold_work);
	else if (!was_down && value == 1 && !key->state.consumed)
		mod_delayed_work(cvpm_keys.wq, &key->hold_work,
				 msecs_to_jiffies(cvpm_keys.hold_ms));
	cvpm_key_queue(key, edge);
	spin_unlock(&cv200_pm.lock);
	return !passthrough;
}

static void cvpm_key_hold(struct work_struct *work)
{
	struct cvpm_key *key = container_of(to_delayed_work(work),
					  struct cvpm_key, hold_work);
	struct input_dev *dev = key->handle.dev;
	unsigned long flags, now;

	mutex_lock(&dev->mutex);
	spin_lock_irqsave(&dev->event_lock, flags);
	spin_lock(&cv200_pm.lock);
	now = jiffies;
	if (!key->connected || !cvpm_key_enabled() || dev->going_away ||
	    dev->inhibited || rcu_access_pointer(dev->grab)) {
		cvpm_key_invalidate(key);
	} else if (!cvpm_keys.job && test_bit(KEY_POWER, dev->key) &&
		   key->state.down && !key->state.consumed) {
		/* A buffered release is classified by the filter, not cancelled. */
		if (time_before(now, key->state.deadline))
			mod_delayed_work(cvpm_keys.wq, &key->hold_work,
					 key->state.deadline - now);
		else
			cvpm_key_queue(key, cvpm_key_expire(&key->state, now));
	}
	spin_unlock(&cv200_pm.lock);
	spin_unlock_irqrestore(&dev->event_lock, flags);
	mutex_unlock(&dev->mutex);
}

static void cvpm_key_action_work(struct work_struct *work)
{
	struct cvpm_key *key;
	struct input_dev *dev;
	enum cvpm_key_action action;
	unsigned long flags;
	bool execute = false;
	int error = 0;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	key = cvpm_keys.job;
	action = cvpm_keys.job_action;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	dev = key->handle.dev;
	mutex_lock(&dev->mutex);
	spin_lock_irqsave(&dev->event_lock, flags);
	spin_lock(&cv200_pm.lock);
	if (key->connected && cvpm_key_enabled() && !dev->going_away &&
	    !dev->inhibited && !rcu_access_pointer(dev->grab) &&
	    key->generation == cvpm_keys.job_generation) {
		/* Commit against grabs/disconnect; later requests cannot retract it. */
		cvpm_keys.executing = true;
		cvpm_keys.task = current;
		cvpm_keys.dispatch_generation = cvpm_keys.generation;
		execute = true;
		if (action == CVPM_KEY_SUSPEND)
			cvpm_keys.suspend_requests++;
		else
			cvpm_keys.poweroff_requests++;
	}
	cvpm_keys.job = NULL;
	spin_unlock(&cv200_pm.lock);
	spin_unlock_irqrestore(&dev->event_lock, flags);
	mutex_unlock(&dev->mutex);
	kref_put(&key->ref, cvpm_key_free);
	if (!execute)
		return;

	/* This queue is deliberately non-freezable; no input/policy lock held. */
	if (action == CVPM_KEY_SUSPEND)
		/* PM core serializes sleep; no logind inhibitors/sleep hooks. */
		error = pm_suspend(PM_SUSPEND_MEM);
	else
		/* An asynchronous request, not evidence of successful shutdown. */
		orderly_poweroff(false);
	spin_lock_irqsave(&cv200_pm.lock, flags);
	if (action == CVPM_KEY_SUSPEND)
		cvpm_keys.last_suspend_error = error;
	cvpm_keys.executing = false;
	cvpm_keys.task = NULL;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	if (error)
		dev_warn(cv200_pm.dev, "power-key suspend failed: %d\n", error);
}

static void cvpm_key_start(struct input_handle *handle)
{
	struct cvpm_key *key = handle->private;
	unsigned long flags;

	/* Also called after EVIOCGRAB release: all missed events are stale. */
	spin_lock_irqsave(&handle->dev->event_lock, flags);
	spin_lock(&cv200_pm.lock);
	cvpm_key_invalidate(key);
	if (!key->state.down)
		key->state.passthrough = !key->connected || !cvpm_keys.ready ||
					 cvpm_keys.userspace;
	key->state.down = test_bit(KEY_POWER, handle->dev->key);
	spin_unlock(&cv200_pm.lock);
	spin_unlock_irqrestore(&handle->dev->event_lock, flags);
}

static bool cvpm_key_match(struct input_handler *handler, struct input_dev *dev)
{
	struct device *parent;

	for (parent = dev->dev.parent; parent; parent = parent->parent)
		if (of_device_is_compatible(parent->of_node,
					    "hisilicon,hi3798cv200-ir"))
			return true;
	return false;
}

static int cvpm_key_connect(struct input_handler *handler, struct input_dev *dev,
			    const struct input_device_id *id)
{
	struct cvpm_key *key;
	unsigned long flags;
	int error;

	key = kzalloc(sizeof(*key), GFP_KERNEL);
	if (!key) {
		error = -ENOMEM;
		goto record_error;
	}
	kref_init(&key->ref);
	INIT_DELAYED_WORK(&key->hold_work, cvpm_key_hold);
	key->handle.dev = input_get_device(dev);
	key->handle.handler = handler;
	key->handle.name = "cvpm-powerkey";
	key->handle.private = key;
	spin_lock_irqsave(&cv200_pm.lock, flags);
	list_add_tail(&key->node, &cvpm_keys.devices);
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	error = input_register_handle(&key->handle);
	if (error)
		goto remove_key;
	error = input_open_device(&key->handle);
	if (error)
		goto unregister_handle;
	spin_lock_irqsave(&cv200_pm.lock, flags);
	key->connected = true;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	return 0;

unregister_handle:
	input_unregister_handle(&key->handle);
remove_key:
	spin_lock_irqsave(&cv200_pm.lock, flags);
	list_del(&key->node);
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	kref_put(&key->ref, cvpm_key_free);
record_error:
	spin_lock_irqsave(&cv200_pm.lock, flags);
	cvpm_keys.attach_errors++;
	cvpm_keys.last_attach_error = error;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	dev_err(cv200_pm.dev, "cannot attach power-key filter to %s: %d; input core cannot block unattached devices\n",
		dev_name(&dev->dev), error);
	return error;
}

static void cvpm_key_disconnect(struct input_handle *handle)
{
	struct cvpm_key *key = handle->private;
	unsigned long flags;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	key->connected = false;
	cvpm_key_invalidate(key);
	list_del(&key->node);
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	input_close_device(handle);
	input_unregister_handle(handle);
	/* Only the bounded hold callback is drained, never controller PM work. */
	cancel_delayed_work_sync(&key->hold_work);
	kref_put(&key->ref, cvpm_key_free);
}

static const struct input_device_id cvpm_key_ids[] = {
	{
		/* Keymaps may acquire KEY_POWER after input registration. */
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_KEY) },
	},
	{ },
};

static struct input_handler cvpm_key_handler = {
	.filter = cvpm_key_filter,
	.match = cvpm_key_match,
	.connect = cvpm_key_connect,
	.disconnect = cvpm_key_disconnect,
	.start = cvpm_key_start,
	.name = "cvpm-powerkey",
	.id_table = cvpm_key_ids,
};

static int cvpm_key_pm_notify(struct notifier_block *nb,
			      unsigned long action, void *unused)
{
	unsigned long flags;
	int error = 0;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	switch (action) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		/* An external complete PM cycle may beat our pm_suspend() call. */
		if (current == cvpm_keys.task &&
		    (cvpm_keys.shutdown ||
		     cvpm_keys.generation != cvpm_keys.dispatch_generation)) {
			error = -ECANCELED;
			break;
		}
		cvpm_keys.blocked = true;
		cvpm_keys_invalidate();
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		cvpm_keys_invalidate();
		cvpm_keys.blocked = false;
		break;
	}
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	/* Never wait on action_work: this may be that work's own PM notifier. */
	return notifier_from_errno(error);
}

static struct notifier_block cvpm_key_pm_notifier = {
	.notifier_call = cvpm_key_pm_notify,
	.priority = INT_MAX,
};

static int cvpm_key_reboot_notify(struct notifier_block *nb,
				  unsigned long action, void *unused)
{
	unsigned long flags;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	cvpm_keys.shutdown = true;
	cvpm_keys_invalidate();
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	return NOTIFY_DONE;
}

static struct notifier_block cvpm_key_reboot_notifier = {
	.notifier_call = cvpm_key_reboot_notify,
	.priority = INT_MAX,
};

static ssize_t power_key_policy_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	unsigned long flags;
	ssize_t count;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	count = sysfs_emit(buf, "%s %s %s %u\n",
			   cvpm_keys.userspace ? "userspace" : "kernel",
			   cvpm_key_actions[cvpm_keys.short_action],
			   cvpm_key_actions[cvpm_keys.long_action], cvpm_keys.hold_ms);
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	return count;
}

static ssize_t power_key_policy_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct cvpm_key *key;
	unsigned long flags;
	char owner[10], short_name[9], long_name[9], threshold[12], extra;
	u32 hold_ms;
	bool userspace;
	int short_action, long_action, error;

	if (memchr(buf, '\0', count) ||
	    sscanf(buf, "%9s %8s %8s %11s %c", owner, short_name,
		   long_name, threshold, &extra) != 4)
		return -EINVAL;
	if (!strcmp(owner, "kernel"))
		userspace = false;
	else if (!strcmp(owner, "userspace"))
		userspace = true;
	else
		return -EINVAL;
	short_action = match_string(cvpm_key_actions, ARRAY_SIZE(cvpm_key_actions), short_name);
	long_action = match_string(cvpm_key_actions, ARRAY_SIZE(cvpm_key_actions), long_name);
	if (short_action < 0 || long_action < 0)
		return -EINVAL;
	error = kstrtou32(threshold, 10, &hold_ms);
	if (error)
		return error;
	if (hold_ms < 500 || hold_ms > 60000)
		return -ERANGE;
	if (cvpm_keys.suspend_disabled &&
	    (short_action == CVPM_KEY_SUSPEND || long_action == CVPM_KEY_SUSPEND))
		return -EOPNOTSUPP;
	spin_lock_irqsave(&cv200_pm.lock, flags);
	if (!cvpm_keys.ready || cvpm_keys.job || cvpm_keys.executing || cvpm_keys.blocked ||
	    cvpm_keys.shutdown || cv200_pm.active || cv200_pm.prepared ||
	    cv200_pm.poweroff) {
		error = -EBUSY;
		goto unlock;
	}
	list_for_each_entry(key, &cvpm_keys.devices, node) {
		/* Include presses hidden by EVIOCGRAB, which bypasses filters. */
		if (key->state.down || test_bit(KEY_POWER, key->handle.dev->key)) {
			error = -EBUSY;
			goto unlock;
		}
	}
	cvpm_keys_invalidate();
	cvpm_keys.userspace = userspace;
	cvpm_keys.short_action = short_action;
	cvpm_keys.long_action = long_action;
	cvpm_keys.hold_ms = hold_ms;
	error = 0;
unlock:
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	return error ? error : count;
}
static DEVICE_ATTR(power_key_policy, 0600, power_key_policy_show, power_key_policy_store);

static ssize_t power_key_stats_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct cvpm_key *key;
	unsigned long flags;
	unsigned int connected = 0;
	ssize_t count;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	list_for_each_entry(key, &cvpm_keys.devices, node)
		connected += key->connected;
	count = sysfs_emit(buf,
		"ready=%u connected=%u available=%u blocked=%u pending=%u executing=%u short=%llu long=%llu suspend_requests=%llu poweroff_requests=%llu last_suspend_error=%d attach_errors=%llu last_attach_error=%d\n",
		cvpm_keys.ready, connected, cvpm_keys.ready && connected,
		cvpm_keys.blocked || cvpm_keys.shutdown,
		!!cvpm_keys.job, cvpm_keys.executing, cvpm_keys.short_presses,
		cvpm_keys.long_presses, cvpm_keys.suspend_requests,
		cvpm_keys.poweroff_requests, cvpm_keys.last_suspend_error,
		cvpm_keys.attach_errors, cvpm_keys.last_attach_error);
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	return count;
}
static DEVICE_ATTR(power_key_stats, 0400, power_key_stats_show, NULL);

static int cvpm_powerkey_init(bool suspend_disabled)
{
	unsigned long flags;
	int error;

	memset(&cvpm_keys, 0, sizeof(cvpm_keys));
	INIT_LIST_HEAD(&cvpm_keys.devices);
	INIT_WORK(&cvpm_keys.action_work, cvpm_key_action_work);
	cvpm_keys.short_action = suspend_disabled ? CVPM_KEY_IGNORE : CVPM_KEY_SUSPEND;
	cvpm_keys.long_action = CVPM_KEY_POWEROFF;
	cvpm_keys.hold_ms = 5000;
	cvpm_keys.suspend_disabled = suspend_disabled;
	cvpm_keys.wq = alloc_ordered_workqueue("cvpm-powerkey", WQ_MEM_RECLAIM);
	if (!cvpm_keys.wq)
		return -ENOMEM;
	error = register_pm_notifier(&cvpm_key_pm_notifier);
	if (error)
		goto destroy_queue;
	error = register_reboot_notifier(&cvpm_key_reboot_notifier);
	if (error)
		goto unregister_pm;
	error = input_register_handler(&cvpm_key_handler);
	if (error)
		goto unregister_reboot;
	/* Input core otherwise silently succeeds despite connect() failures. */
	spin_lock_irqsave(&cv200_pm.lock, flags);
	error = cvpm_keys.last_attach_error;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	if (!error)
		return 0;
	input_unregister_handler(&cvpm_key_handler);
unregister_reboot:
	unregister_reboot_notifier(&cvpm_key_reboot_notifier);
unregister_pm:
	unregister_pm_notifier(&cvpm_key_pm_notifier);
destroy_queue:
	destroy_workqueue(cvpm_keys.wq);
	return error;
}

static void cvpm_powerkey_enable(void)
{
	unsigned long flags;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	cvpm_keys.ready = true;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
}

static void cvpm_powerkey_exit(void)
{
	/* Probe unwind only: ready was never published, so no action can run. */
	input_unregister_handler(&cvpm_key_handler);
	unregister_reboot_notifier(&cvpm_key_reboot_notifier);
	unregister_pm_notifier(&cvpm_key_pm_notifier);
	destroy_workqueue(cvpm_keys.wq);
}
#else
static int cvpm_powerkey_init(bool suspend_disabled) { return 0; }
static void cvpm_powerkey_enable(void) { }
static void cvpm_powerkey_exit(void) { }
#endif

static void cvpm_call(u32 op, unsigned long x2, unsigned long x3,
		      unsigned long x4, unsigned long x5,
		      struct arm_smccc_1_2_regs *res)
{
	struct arm_smccc_1_2_regs args = {
		.a0 = CVPM_FID,
		.a1 = op,
		.a2 = x2,
		.a3 = x3,
		.a4 = x4,
		.a5 = x5,
	};

	/* The register block is local: no pointer is passed to the monitor. */
	arm_smccc_1_2_smc(&args, res);
}

static int cvpm_status(unsigned long status)
{
	if (!status)
		return 0;
	if (IS_ERR_VALUE(status))
		return (long)status;
	return -EPROTO;
}

static void cvpm_error(int error)
{
	unsigned long flags;

	if (!error)
		return;
	spin_lock_irqsave(&cv200_pm.lock, flags);
	if (!cv200_pm.stats.last_error)
		cv200_pm.stats.last_error = error;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
}

static int cvpm_validate(const struct cvpm_config *config, u32 caps)
{
	if (!config->mask || config->mask & ~CVPM_WAKE_MASK ||
	    config->mask & ~caps)
		return -EINVAL;
	if (config->mask & CVPM_WAKE_TIMEOUT) {
		if (!config->timeout || config->timeout == CVPM_TIMEOUT_DISABLED)
			return -ERANGE;
	} else if (config->timeout) {
		return -EINVAL;
	}
	return 0;
}

static int cvpm_cancel_prepared(void)
{
	struct arm_smccc_1_2_regs res;
	unsigned long flags;
	bool prepared;
	int error;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	prepared = cv200_pm.prepared;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	if (!prepared)
		return 0;

	cvpm_call(CVPM_CANCEL, 0, 0, 0, 0, &res);
	error = cvpm_status(res.a0);
	spin_lock_irqsave(&cv200_pm.lock, flags);
	cv200_pm.stats.cancel_error = error;
	if (!error)
		cv200_pm.prepared = false;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	/* A failed CANCEL keeps configuration frozen, including after .end. */
	cvpm_error(error);
	if (error)
		dev_err(cv200_pm.dev, "firmware CANCEL failed: %d; configuration remains frozen\n",
			error);
	return error;
}

static void cvpm_cancel(void)
{
	cvpm_cancel_prepared();
}

static int cvpm_begin(suspend_state_t state)
{
	unsigned long flags;
	int error = 0;

	if (state != PM_SUSPEND_MEM)
		return -EINVAL;
	spin_lock_irqsave(&cv200_pm.lock, flags);
	if (cv200_pm.active || cv200_pm.prepared || cv200_pm.poweroff) {
		error = -EBUSY;
	} else {
		error = cvpm_validate(&cv200_pm.config, cv200_pm.caps);
		if (!error) {
			cv200_pm.active = true;
			cv200_pm.resumed = false;
			cv200_pm.stats.attempts++;
			cv200_pm.stats.last_error = 0;
			cv200_pm.stats.cancel_error = 0;
			cv200_pm.stats.wake_error = -ENODATA;
			cv200_pm.stats.wake_valid = false;
			cv200_pm.stats.time_injected = false;
		}
	}
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	return error;
}

static int cvpm_prepare(void)
{
	struct arm_smccc_1_2_regs res;
	struct cvpm_config config;
	unsigned long flags;
	int error;

	/* This runs before secondary CPU offlining, with interrupts enabled. */
	spin_lock_irqsave(&cv200_pm.lock, flags);
	if (cv200_pm.poweroff) {
		spin_unlock_irqrestore(&cv200_pm.lock, flags);
		return -EBUSY;
	}
	config = cv200_pm.config;
	/* Even a partially failed CONFIG must be cancelled on the unwind. */
	cv200_pm.prepared = true;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	cvpm_call(CVPM_CONFIG, config.ir_low, config.ir_high,
		  config.mask & CVPM_WAKE_TIMEOUT ? config.timeout :
		  CVPM_TIMEOUT_DISABLED, config.mask, &res);
	error = cvpm_status(res.a0);
	cvpm_error(error);
	return error;
}

static int cvpm_finisher(unsigned long unused)
{
	struct arm_smccc_1_2_regs res;

	cvpm_call(CVPM_ENTER, __pa_symbol(cpu_resume), 0, 0, 0, &res);
	/* Success can only return via cpu_resume, never through this SMC. */
	return res.a0 ? cvpm_status(res.a0) : -EPROTO;
}

static int cvpm_read_wake(void)
{
	struct arm_smccc_1_2_regs res;
	unsigned long flags;
	int error;

	/* Exactly one read per actual resume, before CANCEL or another CONFIG. */
	cvpm_call(CVPM_LAST_WAKE, 0, 0, 0, 0, &res);
	error = cvpm_status(res.a0);
	if (!error && (res.a1 > 5 || res.a2 > U32_MAX ||
		       res.a3 > U32_MAX || res.a4 > U32_MAX))
		error = -EPROTO;
	spin_lock_irqsave(&cv200_pm.lock, flags);
	cv200_pm.stats.wake_error = error;
	cv200_pm.stats.wake_valid = !error;
	if (!error) {
		cv200_pm.stats.cause = res.a1;
		cv200_pm.stats.seconds = res.a2;
		cv200_pm.stats.ir_low = res.a3;
		cv200_pm.stats.ir_high = res.a4;
	}
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	return error;
}

static int cvpm_enter(suspend_state_t state)
{
	unsigned long flags;
	bool prepared;
	int error;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	prepared = cv200_pm.prepared && !cv200_pm.poweroff;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	if (state != PM_SUSPEND_MEM || !prepared) {
		error = -EINVAL;
		goto out;
	}
	/* PSCI, not this driver, owns secondary CPU hotplug and power-off. */
	if (smp_processor_id() != 0 || cpu_logical_map(0) != 0 ||
	    num_online_cpus() != 1) {
		error = -EBUSY;
		goto out;
	}
	/* System sleep's cpu_pm syscore callback already brackets this call
	 * with CPU and cluster notifications. They are not nestable.
	 */

	error = cpu_suspend(0, cvpm_finisher);
	/* Read firmware-owned wake registers before any MCU cancellation. */
	if (!error) {
		spin_lock_irqsave(&cv200_pm.lock, flags);
		cv200_pm.resumed = true;
		cv200_pm.stats.resumes++;
		spin_unlock_irqrestore(&cv200_pm.lock, flags);
		error = cvpm_read_wake();
	}
out:
	cvpm_error(error);
	/* Preserve the wake snapshot but propagate a failed disarm to PM core. */
	if (!error)
		error = cvpm_cancel_prepared();
	else
		cvpm_cancel_prepared();
	return error;
}

static void cvpm_wake(void)
{
	struct timespec64 delta = { };
	unsigned long flags;
	bool valid;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	valid = cv200_pm.resumed && cv200_pm.stats.wake_valid;
	delta.tv_sec = cv200_pm.stats.seconds;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	/*
	 * platform .wake runs after timekeeping's syscore resume and before
	 * device/RTC resume. Prefer the nonstop or persistent clock if it
	 * already accounted sleep; otherwise use the MCU's whole seconds.
	 * This API also tells RTC resume not to inject the interval again.
	 */
	if (valid && !timekeeping_rtc_skipresume()) {
		timekeeping_inject_sleeptime64(&delta);
		spin_lock_irqsave(&cv200_pm.lock, flags);
		cv200_pm.stats.time_injected = true;
		spin_unlock_irqrestore(&cv200_pm.lock, flags);
	}
	cvpm_cancel();
}

static void cvpm_end(void)
{
	unsigned long flags;

	/* Also handles failures before .prepare and PM debug/test unwinds. */
	cvpm_cancel();
	spin_lock_irqsave(&cv200_pm.lock, flags);
	if (cv200_pm.active && !cv200_pm.resumed)
		cv200_pm.stats.aborted++;
	cv200_pm.active = false;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
}

static const struct platform_suspend_ops cvpm_suspend_ops = {
	.valid = suspend_valid_only_mem,
	.begin = cvpm_begin,
	.prepare = cvpm_prepare,
	.enter = cvpm_enter,
	.wake = cvpm_wake,
	.finish = cvpm_cancel,
	.recover = cvpm_cancel,
	.end = cvpm_end,
};

static int cvpm_reject_suspend(struct notifier_block *nb,
			       unsigned long action, void *unused)
{
	if (action != PM_SUSPEND_PREPARE)
		return NOTIFY_DONE;

	dev_warn(cv200_pm.dev, "system suspend disabled for this board\n");
	return notifier_from_errno(-EOPNOTSUPP);
}

static struct notifier_block cvpm_suspend_blocker = {
	.notifier_call = cvpm_reject_suspend,
};

static int cvpm_poweroff_prepare(struct sys_off_data *data)
{
	struct arm_smccc_1_2_regs res;
	struct cvpm_config config;
	unsigned long flags;
	int error;

	/* Freeze policy before taking its snapshot; never inherit timer wake. */
	spin_lock_irqsave(&cv200_pm.lock, flags);
	if (cv200_pm.poweroff) {
		spin_unlock_irqrestore(&cv200_pm.lock, flags);
		return NOTIFY_DONE;
	}
	cv200_pm.poweroff = true;
	cv200_pm.off_error = -EINPROGRESS;
	config = cv200_pm.config;
	if (cv200_pm.active || cv200_pm.prepared)
		error = -EBUSY;
	else if (!(cv200_pm.caps & CVPM_SYSTEM_OFF))
		error = -EOPNOTSUPP;
	else if (!(config.mask & CVPM_WAKE_IR))
		error = -ENOKEY;
	else
		error = 0;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);

	/* Only this transition loads/verifies C51; probe performs QUERY only. */
	if (!error) {
		cvpm_call(CVPM_CONFIG_POWEROFF, config.ir_low, config.ir_high,
			  CVPM_TIMEOUT_DISABLED, CVPM_WAKE_IR, &res);
		error = cvpm_status(res.a0);
	}
	spin_lock_irqsave(&cv200_pm.lock, flags);
	cv200_pm.off_error = error;
	cv200_pm.off_prepared = !error;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	if (error)
		pr_emerg("CVPM: IR-only power-off preparation failed: %d%s; final power-off will halt, not return or restart\n",
			 error, error == -ENOKEY ? " (no configured IR wake key)" : "");
	/* Other prepare handlers still run; the final callback owns failure. */
	return NOTIFY_DONE;
}

static void __noreturn cvpm_poweroff_halt(int error)
{
	local_irq_disable();
	WRITE_ONCE(cv200_pm.off_error, error);
	pr_emerg("CVPM: power-off failed (%d); terminal halt, system is NOT powered off\n",
		 error);
	dsb(sy);
	for (;;)
		wfi();
}

static int cvpm_poweroff(struct sys_off_data *data)
{
	struct arm_smccc_res res;
	bool prepared;
	int error;

	/* ARM64 machine_power_off has stopped the secondary CPUs already. */
	local_irq_disable();
	/*
	 * PREPARE published this state before smp_send_stop; no lock owner
	 * may be awaited once the other CPUs have been stopped.
	 */
	prepared = READ_ONCE(cv200_pm.off_prepared);
	error = READ_ONCE(cv200_pm.off_error);
	if (!prepared || error)
		cvpm_poweroff_halt(error ? error : -ENODATA);

	/* No DDR retention, CVPM_ENTER, cpu_suspend or Linux resume address. */
	arm_smccc_smc(PSCI_0_2_FN_SYSTEM_OFF, 0, 0, 0, 0, 0, 0, 0, &res);
	/* Even a zero status is a protocol failure: SYSTEM_OFF must not return. */
	error = cvpm_status(res.a0);
	cvpm_poweroff_halt(error ? error : -EPROTO);
}

/* Four base-0 numbers: enabled_mask timeout_seconds raw_ir_low raw_ir_high. */
static ssize_t wakeup_config_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct cvpm_config config;
	unsigned long flags;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	config = cv200_pm.config;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	return sysfs_emit(buf, "0x%x %u 0x%08x 0x%08x\n", config.mask,
			  config.timeout, config.ir_low, config.ir_high);
}

static ssize_t wakeup_config_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct cvpm_config config;
	unsigned long flags;
	char **args;
	int argc, error;

	args = argv_split(GFP_KERNEL, buf, &argc);
	if (!args)
		return -ENOMEM;
	if (argc != 4) {
		error = -EINVAL;
		goto free_args;
	}
	error = kstrtou32(args[0], 0, &config.mask);
	if (!error)
		error = kstrtou32(args[1], 0, &config.timeout);
	if (!error)
		error = kstrtou32(args[2], 0, &config.ir_low);
	if (!error)
		error = kstrtou32(args[3], 0, &config.ir_high);
	if (error)
		goto free_args;
	error = cvpm_validate(&config, cv200_pm.caps);
	if (error)
		goto free_args;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	if (cv200_pm.active || cv200_pm.prepared || cv200_pm.poweroff)
		error = -EBUSY;
	else
		cv200_pm.config = config;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
free_args:
	argv_free(args);
	return error ? error : count;
}
static DEVICE_ATTR(wakeup_config, 0600, wakeup_config_show, wakeup_config_store);

static ssize_t last_wake_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	static const char * const causes[] = {
		"ir", "key", "timeout", "ethernet", "usb", "gpio",
	};
	struct cvpm_stats stats;
	unsigned long flags;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	stats = cv200_pm.stats;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	if (!stats.wake_valid)
		return sysfs_emit(buf, "unavailable error=%d\n", stats.wake_error);
	return sysfs_emit(buf, "cause=%u (%s) seconds=%u ir_low=0x%08x ir_high=0x%08x\n",
			  stats.cause, causes[stats.cause], stats.seconds,
			  stats.ir_low, stats.ir_high);
}
static DEVICE_ATTR(last_wake, 0400, last_wake_show, NULL);

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct cvpm_stats stats;
	unsigned long flags;
	bool active, prepared, poweroff, off_prepared;
	int off_error;

	spin_lock_irqsave(&cv200_pm.lock, flags);
	stats = cv200_pm.stats;
	active = cv200_pm.active;
	prepared = cv200_pm.prepared;
	poweroff = cv200_pm.poweroff;
	off_prepared = cv200_pm.off_prepared;
	off_error = cv200_pm.off_error;
	spin_unlock_irqrestore(&cv200_pm.lock, flags);
	return sysfs_emit(buf,
		"attempts=%llu resumes=%llu aborted=%llu active=%u armed=%u last_error=%d cancel_error=%d wake_error=%d time_injected=%u poweroff=%u off_prepared=%u off_error=%d\n",
		stats.attempts, stats.resumes, stats.aborted, active, prepared,
		stats.last_error, stats.cancel_error, stats.wake_error,
		stats.time_injected, poweroff, off_prepared, off_error);
}
static DEVICE_ATTR(stats, 0400, stats_show, NULL);

static ssize_t firmware_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	return sysfs_emit(buf, "abi=%u capabilities=0x%x\n", CVPM_ABI,
			  cv200_pm.caps);
}
static DEVICE_ATTR(firmware, 0400, firmware_show, NULL);

static struct attribute *cvpm_attrs[] = {
	&dev_attr_wakeup_config.attr,
	&dev_attr_last_wake.attr,
	&dev_attr_stats.attr,
	&dev_attr_firmware.attr,
#ifdef CONFIG_HI3798CV200_POWERKEY
	&dev_attr_power_key_policy.attr,
	&dev_attr_power_key_stats.attr,
#endif
	NULL,
};
ATTRIBUTE_GROUPS(cvpm);

static int cvpm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct arm_smccc_1_2_regs res;
	struct arm_smccc_res psci_res;
	struct sys_off_handler *off_handler, *prepare_handler;
	struct cvpm_config config = {
		.mask = CVPM_WAKE_TIMEOUT,
		.timeout = 30,
	};
	bool suspend_disabled;
	u32 ir[2];
	int error;

	if (!of_machine_is_compatible("hisilicon,hi3798cv200") ||
	    !of_property_read_bool(dev->of_node, "system-power-controller"))
		return -ENODEV;
	if (arm_smccc_1_1_get_conduit() != SMCCC_CONDUIT_SMC ||
	    !psci_ops.cpu_on || !psci_ops.cpu_off || !psci_ops.affinity_info)
		return dev_err_probe(dev, -EOPNOTSUPP, "SMC PSCI CPU lifecycle required\n");

	suspend_disabled = of_property_read_bool(dev->of_node,
						"hisilicon,suspend-disabled");

	mutex_lock(&cvpm_probe_lock);
	if (cv200_pm.dev) {
		error = -EBUSY;
		goto unlock;
	}
	cvpm_call(CVPM_QUERY, 0, 0, 0, 0, &res);
	if (res.a0 != CVPM_MAGIC || res.a1 != CVPM_ABI ||
	    res.a2 != CVPM_CAPS || res.a3 || res.a4) {
		error = dev_err_probe(dev, -EOPNOTSUPP, "CVPM ABI 2 IR/timer/SYSTEM_OFF monitor unavailable\n");
		goto unlock;
	}
	cv200_pm.caps = res.a2;
	/* Never displace the standard PSCI SYSTEM_SUSPEND implementation. */
	arm_smccc_smc(PSCI_1_0_FN_PSCI_FEATURES,
		      PSCI_1_0_FN64_SYSTEM_SUSPEND, 0, 0, 0, 0, 0, 0,
		      &psci_res);
	if ((int)psci_res.a0 != PSCI_RET_NOT_SUPPORTED) {
		error = dev_err_probe(dev, -EBUSY, "PSCI owns system suspend\n");
		goto unlock;
	}
	if (of_find_property(dev->of_node, "hisilicon,wakeup-timeout-sec", NULL)) {
		error = of_property_read_u32(dev->of_node,
					     "hisilicon,wakeup-timeout-sec",
					     &config.timeout);
		if (error)
			goto unlock;
		if (!config.timeout)
			config.mask &= ~CVPM_WAKE_TIMEOUT;
	}
	if (of_find_property(dev->of_node, "hisilicon,ir-power-key", NULL)) {
		if (of_property_count_u32_elems(dev->of_node,
						"hisilicon,ir-power-key") != 2) {
			error = -EINVAL;
			goto unlock;
		}
		error = of_property_read_u32_array(dev->of_node,
						   "hisilicon,ir-power-key", ir, 2);
		if (error)
			goto unlock;
		config.ir_low = ir[0];
		config.ir_high = ir[1];
		config.mask |= CVPM_WAKE_IR;
	}
	error = cvpm_validate(&config, cv200_pm.caps);
	if (error) {
		dev_err(dev, "invalid or unsupported wake configuration: %d\n", error);
		goto unlock;
	}
	cv200_pm.config = config;
	cv200_pm.stats.wake_error = -ENODATA;
	cv200_pm.off_error = -ENODATA;
	cv200_pm.dev = dev;
	error = cvpm_powerkey_init(suspend_disabled);
	if (error)
		goto clear_owner;
	error = sysfs_create_groups(&dev->kobj, cvpm_groups);
	if (error)
		goto unregister_powerkey;
	/* Firmware priority runs before the default-priority legacy PSCI hook. */
	off_handler = register_sys_off_handler(SYS_OFF_MODE_POWER_OFF,
					       SYS_OFF_PRIO_FIRMWARE,
					       cvpm_poweroff, NULL);
	if (IS_ERR(off_handler)) {
		error = PTR_ERR(off_handler);
		goto remove_sysfs;
	}
	prepare_handler = register_sys_off_handler(SYS_OFF_MODE_POWER_OFF_PREPARE,
						   SYS_OFF_PRIO_FIRMWARE,
						   cvpm_poweroff_prepare, NULL);
	if (IS_ERR(prepare_handler)) {
		error = PTR_ERR(prepare_handler);
		goto unregister_off;
	}
	/* Acquire suspend policy last; both paths keep the sys-off handlers. */
	if (suspend_disabled)
		/* No deep entry, and no unsafe fallback to suspend-to-idle. */
		error = register_pm_notifier(&cvpm_suspend_blocker);
	else
		error = suspend_set_ops_if_unset(&cvpm_suspend_ops);
	if (error)
		goto unregister_prepare;
	/* No remove/module-exit path: global platform callbacks are permanent. */
	get_device(dev);
	platform_set_drvdata(pdev, &cv200_pm);
	cvpm_powerkey_enable();
	dev_info(dev, "CVPM ABI 2 %s, IR-only reset-on-wake soft-off, wake mask %#x, timeout %u s (suspend only)\n",
		 suspend_disabled ? "system suspend disabled" : "deep suspend",
		 config.mask, config.timeout);
	goto unlock;
unregister_prepare:
	unregister_sys_off_handler(prepare_handler);
unregister_off:
	unregister_sys_off_handler(off_handler);
remove_sysfs:
	sysfs_remove_groups(&dev->kobj, cvpm_groups);
unregister_powerkey:
	cvpm_powerkey_exit();
clear_owner:
	cv200_pm.dev = NULL;
unlock:
	mutex_unlock(&cvpm_probe_lock);
	return error;
}

static const struct of_device_id cvpm_of_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-pm" },
	{ }
};

static struct platform_driver cvpm_driver = {
	.probe = cvpm_probe,
	.driver = {
		.name = "hi3798cv200-pm",
		.of_match_table = cvpm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(cvpm_driver);
MODULE_DESCRIPTION("HiSilicon Hi3798CV200 deep suspend and IR-only soft-off");
MODULE_LICENSE("GPL");
