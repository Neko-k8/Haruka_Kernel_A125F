// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#define pr_fmt(fmt) "[ktch]"fmt

#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/notifier.h>
#include <linux/slab.h>
#include <linux/kthread.h>
#include <linux/input.h>
#include <linux/mutex.h>

#include "tchbst.h"
#include "boost_ctrl.h"
#include "mtk_perfmgr_internal.h"

#ifdef CONFIG_MTK_GPU_SUPPORT
#include <mt-plat/mtk_gpu_utility.h>
#endif



#define MAX_CORE (8)
#define MAX_FREQ (20000000)
#define TARGET_CORE (-1)
#define TARGET_FREQ (1183000)
/* Keep the big cluster responsive for UI bursts during touch interaction. */
#define TOUCH_BOOST_FREQ_BIG (1617000)
#define MAX_CLUSTERS (4)

struct boost {
	spinlock_t touch_lock;
	struct mutex apply_lock;
	wait_queue_head_t wq;
	struct task_struct *thread;
	struct hrtimer touch_timer;
	int touch_event;
	bool release_pending;
	atomic_t event;
};

/*--------------------------------------------*/

static struct boost ktchboost;

static int ktch_mgr_enable = 1;
static int ktch_mgr_core = 1;
static int ktch_mgr_freq = 1;
static int ktch_mgr_clstr = 1;

/*--------------------FUNCTION----------------*/
int ktch_get_target_core(void)
{
	return TARGET_CORE;
}

int ktch_get_target_freq(void)
{
	return TARGET_FREQ;
}

void set_freq(int enable, int core, int freq)
{
	struct cpu_ctrl_data freq_to_set[MAX_CLUSTERS];
	int i, min_clu, max_clu;

	if (perfmgr_clusters <= 0 || perfmgr_clusters > MAX_CLUSTERS)
		return;

	min_clu = get_min_clstr_cap();
	max_clu = get_max_clstr_cap();

	for (i = 0; i < perfmgr_clusters; i++) {
		freq_to_set[i].min = -1;
		freq_to_set[i].max = -1;
	}

	if (enable) {
		if (min_clu >= 0 && min_clu < perfmgr_clusters)
			freq_to_set[min_clu].min = freq;

		if (max_clu >= 0 && max_clu < perfmgr_clusters) {
			if (max_clu == min_clu)
				freq_to_set[max_clu].min = freq;
			else
				freq_to_set[max_clu].min =
					MAX(freq, TOUCH_BOOST_FREQ_BIG);
		}
	}

	update_userlimit_cpu_freq(CPU_KIR_PERFTOUCH,
			perfmgr_clusters, freq_to_set);
}

static enum hrtimer_restart ktch_touch_timeout(struct hrtimer *timer)
{
	struct boost *b = container_of(timer, struct boost, touch_timer);
	unsigned long flags;
	bool wake = false;

	spin_lock_irqsave(&b->touch_lock, flags);
	if (b->touch_event && b->release_pending) {
		b->touch_event = 0;
		b->release_pending = 0;
		atomic_set(&b->event, 1);
		wake = true;
	}
	spin_unlock_irqrestore(&b->touch_lock, flags);

	if (wake)
		wake_up(&b->wq);

	return HRTIMER_NORESTART;
}

static int ktchboost_thread(void *ptr)
{
	int event, core, freq;
	unsigned long flags;

	set_user_nice(current, -10);

	while (!kthread_should_stop()) {

		while (!atomic_read(&ktchboost.event) &&
		       !kthread_should_stop())
			wait_event(ktchboost.wq,
				   atomic_read(&ktchboost.event) ||
				   kthread_should_stop());

		if (kthread_should_stop())
			break;

		atomic_set(&ktchboost.event, 0);

		mutex_lock(&ktchboost.apply_lock);
		spin_lock_irqsave(&ktchboost.touch_lock, flags);
		event = ktchboost.touch_event && ktch_mgr_enable;
		core = ktch_mgr_core;
		freq = ktch_mgr_freq;
		spin_unlock_irqrestore(&ktchboost.touch_lock, flags);
		pr_debug("%s\n", __func__);
		set_freq(event, core, freq);
		update_eas_uclamp_min(EAS_UCLAMP_KIR_TOUCH, CGROUP_TA,
				      event ? TOUCH_BOOST_EAS : 0);
#ifdef CONFIG_MTK_GPU_SUPPORT
		if (event)
			mtk_boost_gpu_freq();
#endif
		mutex_unlock(&ktchboost.apply_lock);
	}
	return 0;
}

static ssize_t perfmgr_tb_enable_write(struct file *filp, const char *ubuf,
		size_t cnt, loff_t *data)
{
	char buf[64];
	unsigned long val;
	int ret;
	unsigned long flags;

	if (cnt >= sizeof(buf))
		return -EINVAL;

	if (copy_from_user(buf, ubuf, cnt))
		return -EFAULT;
	buf[cnt] = 0;
	ret = kstrtoul(buf, 10, &val);
	if (ret < 0)
		return ret;

	if (val > 1)
		return -1;

	spin_lock_irqsave(&ktchboost.touch_lock, flags);
	ktch_mgr_enable = val;
	if (!val) {
		ktchboost.touch_event = 0;
		ktchboost.release_pending = 0;
		atomic_set(&ktchboost.event, 1);
	}
	spin_unlock_irqrestore(&ktchboost.touch_lock, flags);
	if (!val) {
		hrtimer_try_to_cancel(&ktchboost.touch_timer);
		wake_up(&ktchboost.wq);
		mutex_lock(&ktchboost.apply_lock);
		set_freq(0, 0, 0);
		update_eas_uclamp_min(EAS_UCLAMP_KIR_TOUCH, CGROUP_TA, 0);
		mutex_unlock(&ktchboost.apply_lock);
	}

	return cnt;
}

static int perfmgr_tb_enable_show(struct seq_file *m, void *v)
{
	if (m)
		seq_printf(m, "%d\n", ktch_mgr_enable);
	return 0;
}

static int perfmgr_tb_enable_open(struct inode *inode, struct file *file)
{
	return single_open(file, perfmgr_tb_enable_show, inode->i_private);
}

static const struct file_operations perfmgr_tb_enable_fops = {
	.open = perfmgr_tb_enable_open,
	.write = perfmgr_tb_enable_write,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static ssize_t perfmgr_tb_core_write(struct file *filp, const char *ubuf,
		size_t cnt, loff_t *data)
{
	char buf[64];
	unsigned long val;
	int ret;
	unsigned long flags;

	if (cnt >= sizeof(buf))
		return -EINVAL;

	if (copy_from_user(buf, ubuf, cnt))
		return -EFAULT;
	buf[cnt] = 0;
	ret = kstrtoul(buf, 10, &val);
	if (ret < 0)
		return ret;

	if (val > MAX_CORE)
		return -1;

	spin_lock_irqsave(&ktchboost.touch_lock, flags);
	ktch_mgr_core = val;
	spin_unlock_irqrestore(&ktchboost.touch_lock, flags);

	return cnt;
}

static int perfmgr_tb_core_show(struct seq_file *m, void *v)
{
	if (m)
		seq_printf(m, "%d\n", ktch_mgr_core);
	return 0;
}

static int perfmgr_tb_core_open(struct inode *inode, struct file *file)
{
	return single_open(file, perfmgr_tb_core_show, inode->i_private);
}

static const struct file_operations perfmgr_tb_core_fops = {
	.open = perfmgr_tb_core_open,
	.write = perfmgr_tb_core_write,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static ssize_t perfmgr_tb_freq_write(struct file *filp, const char *ubuf,
		size_t cnt, loff_t *data)
{
	char buf[64];
	unsigned long val;
	int ret;
	unsigned long flags;

	if (cnt >= sizeof(buf))
		return -EINVAL;

	if (copy_from_user(buf, ubuf, cnt))
		return -EFAULT;
	buf[cnt] = 0;
	ret = kstrtoul(buf, 10, &val);
	if (ret < 0)
		return ret;

	if (val > MAX_FREQ)
		return -1;

	spin_lock_irqsave(&ktchboost.touch_lock, flags);
	ktch_mgr_freq = val;
	spin_unlock_irqrestore(&ktchboost.touch_lock, flags);

	return cnt;
}

static int perfmgr_tb_freq_show(struct seq_file *m, void *v)
{
	if (m)
		seq_printf(m, "%d\n", ktch_mgr_freq);
	return 0;
}

static int perfmgr_tb_freq_open(struct inode *inode, struct file *file)
{
	return single_open(file, perfmgr_tb_freq_show, inode->i_private);
}

static const struct file_operations perfmgr_tb_freq_fops = {
	.open = perfmgr_tb_freq_open,
	.write = perfmgr_tb_freq_write,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};
static int perfmgr_tb_clstr_show(struct seq_file *m, void *v)
{
	if (m)
		seq_printf(m, "%d\n", ktch_mgr_clstr);
	return 0;
}

static int perfmgr_tb_clstr_open(struct inode *inode, struct file *file)
{
	return single_open(file, perfmgr_tb_clstr_show, inode->i_private);
}

static const struct file_operations perfmgr_tb_clstr_fops = {
	.open = perfmgr_tb_clstr_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};
static void dbs_input_event(struct input_handle *handle, unsigned int type,
		unsigned int code, int value)
{
	unsigned long flags;
	bool wake = false, start_timer = false;

	if ((type != EV_KEY) || (code != BTN_TOUCH))
		return;

	pr_debug("input cb, type:%d, code:%d, value:%d\n",
			type, code, value);

	spin_lock_irqsave(&ktchboost.touch_lock, flags);
	if (!ktch_mgr_enable) {
		spin_unlock_irqrestore(&ktchboost.touch_lock, flags);
		return;
	}

	if (value) {
		ktchboost.release_pending = 0;
		ktchboost.touch_event = 1;
		atomic_set(&ktchboost.event, 1);
		wake = true;
	} else if (ktchboost.touch_event) {
		/* Keep the boost for a short while after the finger is lifted. */
		ktchboost.release_pending = 1;
		start_timer = true;
	}
	spin_unlock_irqrestore(&ktchboost.touch_lock, flags);

	if (value) {
		hrtimer_try_to_cancel(&ktchboost.touch_timer);
	} else if (start_timer) {
		hrtimer_start(&ktchboost.touch_timer,
			      ns_to_ktime(TOUCH_TIMEOUT_NSEC),
			      HRTIMER_MODE_REL);
	}

	if (wake)
		wake_up(&ktchboost.wq);
}

static int dbs_input_connect(struct input_handler *handler,
		struct input_dev *dev,
		const struct input_device_id *id)
{
	struct input_handle *handle;
	int error;

	handle = kzalloc(sizeof(struct input_handle), GFP_KERNEL);

	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "perfmgr";

	error = input_register_handle(handle);

	if (error)
		goto err2;

	error = input_open_device(handle);

	if (error)
		goto err1;

	return 0;
err1:
	input_unregister_handle(handle);
err2:
	kfree(handle);
	return error;
}

static void dbs_input_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id dbs_ids[] = {
	{.driver_info = 1},
	{},
};

static struct input_handler dbs_input_handler = {
	.event = dbs_input_event,
	.connect = dbs_input_connect,
	.disconnect = dbs_input_disconnect,
	.name = "cpufreq_ond",
	.id_table = dbs_ids,
};

/*--------------------INIT------------------------*/

int init_ktch(struct proc_dir_entry *parent)
{
	struct proc_dir_entry *ktch_root = NULL;
	struct proc_dir_entry *tbe_dir, *tbc_dir, *tbf_dir, *tbclstr_dir;
	int handle, ret;

	pr_debug("init_ktch_touch\n");

	spin_lock_init(&ktchboost.touch_lock);
	init_waitqueue_head(&ktchboost.wq);
	mutex_init(&ktchboost.apply_lock);
	hrtimer_init(&ktchboost.touch_timer, CLOCK_MONOTONIC,
		     HRTIMER_MODE_REL);
	ktchboost.touch_timer.function = ktch_touch_timeout;
	ktchboost.touch_event = 0;
	ktchboost.release_pending = false;
	atomic_set(&ktchboost.event, 0);

	ktch_mgr_core = ktch_get_target_core();
	ktch_mgr_freq = ktch_get_target_freq();
	ktch_mgr_clstr = perfmgr_clusters;

	/*create kernel touch root file*/
	ktch_root = proc_mkdir("kernel", parent);

	if (!ktch_root)
		pr_debug("ktch_root not create\n");
	/* touch */
	tbe_dir = proc_create("tb_enable", 0644, ktch_root,
			&perfmgr_tb_enable_fops);
	if (!tbe_dir)
		pr_debug("tbe_dir not create\n");
	tbc_dir = proc_create("tb_core", 0644, ktch_root,
			&perfmgr_tb_core_fops);
	if (!tbc_dir)
		pr_debug("tbc_dir not create\n");

	tbf_dir = proc_create("tb_freq", 0644, ktch_root,
			&perfmgr_tb_freq_fops);
	if (!tbf_dir)
		pr_debug("tbf_dir not create\n");
	tbclstr_dir = proc_create("tb_clstr", 0644, ktch_root,
			&perfmgr_tb_clstr_fops);
	if (!tbclstr_dir)
		pr_debug("tbclstr_dir not create\n");

	ktchboost.thread = (struct task_struct *)kthread_run(ktchboost_thread,
			&ktchboost, "touch_boost");
	if (IS_ERR(ktchboost.thread)) {
		ret = PTR_ERR(ktchboost.thread);
		ktchboost.thread = NULL;
		return ret;
	}

	handle = input_register_handler(&dbs_input_handler);
	if (handle) {
		hrtimer_cancel(&ktchboost.touch_timer);
		wake_up(&ktchboost.wq);
		kthread_stop(ktchboost.thread);
		ktchboost.thread = NULL;
		return handle;
	}

	return 0;
}

int ktch_suspend(void)
{
	unsigned long flags;

	/*pr_debug(TAG"perfmgr_touch_suspend\n");*/

	spin_lock_irqsave(&ktchboost.touch_lock, flags);
	ktchboost.touch_event = 0;
	ktchboost.release_pending = 0;
	atomic_set(&ktchboost.event, 1);
	spin_unlock_irqrestore(&ktchboost.touch_lock, flags);
	hrtimer_try_to_cancel(&ktchboost.touch_timer);
	wake_up(&ktchboost.wq);

	mutex_lock(&ktchboost.apply_lock);
	set_freq(0, 0, 0);
	update_eas_uclamp_min(EAS_UCLAMP_KIR_TOUCH, CGROUP_TA, 0);
	mutex_unlock(&ktchboost.apply_lock);

	return 0;
}
