// SPDX-License-Identifier: GPL-2.0
/*
 * CPUFreq governor based on scheduler-provided CPU utilization data.
 *
 * Copyright (C) 2016, Intel Corporation
 * Author: Rafael J. Wysocki <rafael.j.wysocki@intel.com>
 *
 * Modify: SM8150 power‑balance schedutil, mid‑frequency preference
 * Optimized: Balanced power-saving with smooth UI, fixed cpu_lp_mask
 */
#include <linux/cpufreq.h>
#include <linux/kthread.h>
#include <uapi/linux/sched/types.h>
#include <linux/cpumask.h>
#include "sched.h"

#define IOWAIT_BOOST_MIN	(SCHED_CAPACITY_SCALE / 8)

/* sysfs global boost: 100 = 1.0x, default balance; lower = more power saving */
static unsigned int schedutil_boost_pct = 1;

/* headroom fraction num/den */
struct cluster_headroom {
	unsigned int num;
	unsigned int den;
};

/*
 * SM8150 cluster topology (Snapdragon 855):
 * cpu0-3:  Little (Cortex-A55)  - 4 cores
 * cpu4-6:  perf (Cortex-A76)   - 3 cores
 * cpu7:    prime   (Cortex-A76)   - 1 core (gold+)
 */

/*
 * Headroom tables - tuned for balanced power-saving:
 * - Lower headroom at low/mid freq = stay lower longer (save power)
 * - Slightly higher at mid = prefer mid freq for smooth UI
 * - Lower at high = don't ramp aggressively
 *
 * Little cluster (18 steps): conservative at low, prefer mid, conservative high
 */
static const struct cluster_headroom lp_headroom_table[] = {
	{105,100}, {105,100}, {105,100}, {105,100},  /* low: 1.05x - stay low */
	{110,100}, {110,100}, {115,100}, {115,100},  /* low-mid: 1.10-1.15x */
	{120,100}, {120,100}, {118,100}, {118,100},  /* mid: 1.20x - prefer stay mid for smoothness */
	{115,100}, {115,100}, {112,100}, {110,100},  /* mid-high: taper down */
	{108,100}, {108,100},                           /* high: 1.08x - don't overshoot */
};

/* perf cluster (17 steps): similar but slightly higher headroom for responsiveness */
static const struct cluster_headroom perf_headroom_table[] = {
	{108,100}, {108,100}, {108,100}, {108,100},  /* low: 1.08x */
	{112,100}, {115,100}, {115,100}, {115,100},  /* low-mid: 1.12-1.15x */
	{118,100}, {118,100}, {118,100}, {115,100},  /* mid: 1.18x - smooth UI */
	{112,100}, {110,100}, {108,100}, {108,100},  /* high: taper */
	{105,100},                                    /* max: 1.05x */
};

/* prime cluster (21 steps): more aggressive for single-thread burst */
static const struct cluster_headroom prime_headroom_table[] = {
	{108,100}, {108,100}, {108,100}, {108,100},  /* low: 1.08x */
	{110,100}, {115,100}, {115,100}, {115,100},  /* low-mid */
	{118,100}, {118,100}, {118,100}, {118,100},  /* mid: 1.18x */
	{115,100}, {112,100}, {110,100}, {108,100},  /* mid-high */
	{108,100}, {108,100}, {108,100}, {108,100},  /* high */
	{105,100}, {105,100},                          /* max: 1.05x */
};

static const struct cluster_headroom *
sugov_headroom_table(int cpu, unsigned int *count)
{
	if (cpumask_test_cpu(cpu, cpu_lp_mask)) {
		*count = ARRAY_SIZE(lp_headroom_table);
		return lp_headroom_table;
	}
	if (cpumask_test_cpu(cpu, cpu_perf_mask)) {
		*count = ARRAY_SIZE(perf_headroom_table);
		return perf_headroom_table;
	}
	if (cpumask_test_cpu(cpu, cpu_prime_mask)) {
		*count = ARRAY_SIZE(prime_headroom_table);
		return prime_headroom_table;
	}
	/* Fallback: treat as little */
	*count = ARRAY_SIZE(lp_headroom_table);
	return lp_headroom_table;
}

/* get headroom ratio by relative index of current freq in freq‑table */
static unsigned long sugov_headroom_ratio(int cpu, unsigned int cur_freq_khz)
{
	const struct cluster_headroom *tbl;
	unsigned int count, slot;
	struct cpufreq_policy *policy;
	unsigned int idx;

	tbl = sugov_headroom_table(cpu, &count);
	if (!count)
		return (105UL << 23)/100UL; /* fallback 1.05x */

	policy = cpufreq_cpu_get(cpu);
	if (!policy || !policy->freq_table) {
		cpufreq_cpu_put(policy);
		return (105UL << 23)/100UL;
	}
	idx = cpufreq_frequency_table_target(policy, cur_freq_khz, CPUFREQ_RELATION_L);
	cpufreq_cpu_put(policy);

	slot = idx;
	if (slot >= count)
		slot = count - 1;

	return ((unsigned long)tbl[slot].num << 23) / tbl[slot].den;
}

struct sugov_tunables {
	struct gov_attr_set	attr_set;
	unsigned int		rate_limit_us;
	unsigned int		hispeed_load;
	unsigned int		hispeed_freq;
	bool			pl;
};

struct sugov_policy {
	struct cpufreq_policy	*policy;
	struct sugov_tunables	*tunables;
	struct list_head	tunables_hook;
	raw_spinlock_t		update_lock;
	u64			last_freq_update_time;
	s64			freq_update_delay_ns;
	unsigned int		next_freq;
	unsigned int		cached_raw_freq;
	unsigned int		hispeed_util;
	/* The next fields are only needed if fast switch cannot be used: */
	struct			irq_work irq_work;
	struct			kthread_work work;
	struct			mutex work_lock;
	struct			kthread_worker worker;
	struct task_struct	*thread;
	bool			work_in_progress;
	bool			limits_changed;
	bool			need_freq_update;
};

struct sugov_cpu {
	struct update_util_data	update_util;
	struct sugov_policy	*sg_policy;
	unsigned int		cpu;
	bool			iowait_boost_pending;
	unsigned int		iowait_boost;
	u64			last_update;
	unsigned long		util;
	unsigned long		bw_min;
};

static DEFINE_PER_CPU(struct sugov_cpu, sugov_cpu);

/************************ Governor internals ***********************/

static bool sugov_should_rate_limit(struct sugov_policy *sg_policy, u64 time)
{
	s64 delta_ns = time - sg_policy->last_freq_update_time;
	return delta_ns < sg_policy->freq_update_delay_ns;
}

static bool sugov_should_update_freq(struct sugov_policy *sg_policy, u64 time)
{
	if (!cpufreq_this_cpu_can_update(sg_policy->policy))
		return false;
	if (unlikely(sg_policy->limits_changed)) {
		sg_policy->limits_changed = false;
		sg_policy->need_freq_update = true;
		return true;
	}
	if (arch_scale_freq_invariant())
		return true;
	if (sg_policy->work_in_progress)
		return true;
	return !sugov_should_rate_limit(sg_policy, time);
}

static bool sugov_update_next_freq(struct sugov_policy *sg_policy, u64 time,
				   unsigned int next_freq)
{
	if (sg_policy->need_freq_update) {
		sg_policy->need_freq_update = false;
		if (cpufreq_driver_test_flags(CPUFREQ_NEED_UPDATE_LIMITS))
			goto must_update;
	}
	if (next_freq == sg_policy->next_freq ||
	    (next_freq < sg_policy->next_freq &&
	     sugov_should_rate_limit(sg_policy, time)))
		return false;
must_update:
	sg_policy->next_freq = next_freq;
	sg_policy->last_freq_update_time = time;
	return true;
}

static void sugov_deferred_update(struct sugov_policy *sg_policy)
{
	if (!sg_policy->work_in_progress) {
		sg_policy->work_in_progress = true;
		irq_work_queue(&sg_policy->irq_work);
	}
}

static unsigned long freq_to_util(struct sugov_policy *sg_policy, unsigned int freq)
{
	struct cpufreq_policy *policy = sg_policy->policy;
	return mult_frac(arch_scale_cpu_capacity(0), freq, policy->cpuinfo.max_freq);
}

/**
 * get_next_freq - Compute a new frequency for a given cpufreq policy.
 */
static unsigned int get_next_freq(struct sugov_policy *sg_policy,
				  unsigned long util, unsigned long max)
{
	struct cpufreq_policy *policy = sg_policy->policy;
	unsigned int freq;
	unsigned int idx, l_freq, h_freq;

	if (arch_scale_freq_invariant())
		freq = policy->cpuinfo.max_freq;
	else
		freq = policy->cur + (policy->cur >> 2);

	freq = map_util_freq(util, freq, max);

	/* apply global boost (1% default = slight power saving) */
	freq = (freq * schedutil_boost_pct) / 100;

	/* hispeed_freq floor */
	if (sg_policy->tunables && sg_policy->tunables->hispeed_freq &&
	    sg_policy->tunables->hispeed_freq > freq)
		freq = sg_policy->tunables->hispeed_freq;

	if (freq == sg_policy->cached_raw_freq && !sg_policy->need_freq_update)
		return sg_policy->next_freq;

	sg_policy->cached_raw_freq = freq;
	l_freq = cpufreq_driver_resolve_freq(policy, freq);
	idx = cpufreq_frequency_table_target(policy, freq, CPUFREQ_RELATION_H);
	h_freq = policy->freq_table[idx].frequency;
	h_freq = clamp(h_freq, policy->min, policy->max);

	if (l_freq <= h_freq || l_freq == policy->min)
		return l_freq;

	/* Hysteresis: prefer lower freq if close (20% threshold) */
	if (mult_frac(100, freq - h_freq, l_freq - h_freq) < 20)
		return h_freq;
	return l_freq;
}

static __always_inline
unsigned long apply_dvfs_headroom(int cpu, unsigned long util)
{
	unsigned long headroom;
	struct cpufreq_policy *policy;
	unsigned int cur_khz = 0;

	if (!util)
		return util;

	policy = cpufreq_cpu_get(cpu);
	if (policy) {
		cur_khz = policy->cur;
		cpufreq_cpu_put(policy);
	}

	headroom = (util * sugov_headroom_ratio(cpu, cur_khz)) >> 23;
	return headroom;
}

unsigned long sugov_effective_cpu_perf(int cpu, unsigned long actual,
				 unsigned long min,
				 unsigned long max)
{
	actual = apply_dvfs_headroom(cpu, actual);
	if (actual < max)
		max = actual;
	return max(min, max);
}

static void sugov_get_util(struct sugov_cpu *sg_cpu, unsigned long boost)
{
	unsigned long min, max, util = cpu_util_cfs(cpu_rq(sg_cpu->cpu));
	util = effective_cpu_util(sg_cpu->cpu, util, &min, &max);
	util = max(util, boost);
	sg_cpu->bw_min = min;
	sg_cpu->util = sugov_effective_cpu_perf(sg_cpu->cpu, util, min, max);
}

/**
 * sugov_iowait_reset() - Reset the IO boost status of a CPU.
 */
static bool sugov_iowait_reset(struct sugov_cpu *sg_cpu, u64 time,
			       bool set_iowait_boost)
{
	s64 delta_ns = time - sg_cpu->last_update;
	if (delta_ns <= TICK_NSEC)
		return false;
	sg_cpu->iowait_boost = set_iowait_boost ? IOWAIT_BOOST_MIN : 0;
	sg_cpu->iowait_boost_pending = set_iowait_boost;
	return true;
}

static void sugov_iowait_boost(struct sugov_cpu *sg_cpu, u64 time,
			       unsigned int flags)
{
	bool set_iowait_boost = flags & SCHED_CPUFREQ_IOWAIT;
	if (sg_cpu->iowait_boost &&
	    sugov_iowait_reset(sg_cpu, time, set_iowait_boost))
		return;
	if (!set_iowait_boost)
		return;
	if (sg_cpu->iowait_boost_pending)
		return;
	sg_cpu->iowait_boost_pending = true;
	if (sg_cpu->iowait_boost) {
		sg_cpu->iowait_boost =
			min_t(unsigned int, sg_cpu->iowait_boost << 1, SCHED_CAPACITY_SCALE);
		return;
	}
	sg_cpu->iowait_boost = IOWAIT_BOOST_MIN;
}

static unsigned long sugov_iowait_apply(struct sugov_cpu *sg_cpu, u64 time,
			       unsigned long max_cap)
{
	if (!sg_cpu->iowait_boost)
		return 0;
	if (sugov_iowait_reset(sg_cpu, time, false))
		return 0;
	if (!sg_cpu->iowait_boost_pending) {
		sg_cpu->iowait_boost >>= 1;
		if (sg_cpu->iowait_boost < IOWAIT_BOOST_MIN) {
			sg_cpu->iowait_boost = 0;
			return 0;
		}
	}
	sg_cpu->iowait_boost_pending = false;
	return (sg_cpu->iowait_boost * max_cap) >> SCHED_CAPACITY_SHIFT;
}

static inline void ignore_dl_rate_limit(struct sugov_cpu *sg_cpu)
{
	if (cpu_bw_dl(cpu_rq(sg_cpu->cpu)) > sg_cpu->bw_min)
		sg_cpu->sg_policy->limits_changed = true;
}

static inline bool sugov_update_single_common(struct sugov_cpu *sg_cpu,
					      u64 time, unsigned long max_cap,
					      unsigned int flags)
{
	unsigned long boost;
	sugov_iowait_boost(sg_cpu, time, flags);
	sg_cpu->last_update = time;
	ignore_dl_rate_limit(sg_cpu);
	if (!sugov_should_update_freq(sg_cpu->sg_policy, time))
		return false;
	boost = sugov_iowait_apply(sg_cpu, time, max_cap);
	sugov_get_util(sg_cpu, boost);
	return true;
}

static void sugov_update_single_freq(struct update_util_data *hook, u64 time,
				     unsigned int flags)
{
	struct sugov_cpu *sg_cpu = container_of(hook, struct sugov_cpu, update_util);
	struct sugov_policy *sg_policy = sg_cpu->sg_policy;
	unsigned long max_cap;
	unsigned int next_f;
	max_cap = arch_scale_cpu_capacity(sg_cpu->cpu);
	if (!sugov_update_single_common(sg_cpu, time, max_cap, flags))
		return;
	next_f = get_next_freq(sg_policy, sg_cpu->util, max_cap);
	if (!sugov_update_next_freq(sg_policy, time, next_f))
		return;
	if (sg_policy->policy->fast_switch_enabled) {
		cpufreq_driver_fast_switch(sg_policy->policy, next_f);
	} else {
		raw_spin_lock(&sg_policy->update_lock);
		sugov_deferred_update(sg_policy);
		raw_spin_unlock(&sg_policy->update_lock);
	}
}

static void sugov_update_single_perf(struct update_util_data *hook, u64 time,
				     unsigned int flags)
{
	struct sugov_cpu *sg_cpu = container_of(hook, struct sugov_cpu, update_util);
	unsigned long max_cap;
	if (!arch_scale_freq_invariant()) {
		sugov_update_single_freq(hook, time, flags);
		return;
	}
	max_cap = arch_scale_cpu_capacity(sg_cpu->cpu);
	if (!sugov_update_single_common(sg_cpu, time, max_cap, flags))
		return;
	cpufreq_driver_adjust_perf(sg_cpu->cpu, sg_cpu->bw_min,
				   sg_cpu->util, max_cap);
	sg_cpu->sg_policy->last_freq_update_time = time;
}

static unsigned int sugov_next_freq_shared(struct sugov_cpu *sg_cpu, u64 time)
{
	struct sugov_policy *sg_policy = sg_cpu->sg_policy;
	struct cpufreq_policy *policy = sg_policy->policy;
	unsigned long util = 0, max_cap;
	unsigned int j;
	max_cap = arch_scale_cpu_capacity(sg_cpu->cpu);
	for_each_cpu(j, policy->cpus) {
		struct sugov_cpu *j_sg_cpu = &per_cpu(sugov_cpu, j);
		unsigned long boost;
		boost = sugov_iowait_apply(j_sg_cpu, time, max_cap);
		sugov_get_util(j_sg_cpu, boost);
		util = max(j_sg_cpu->util, util);
	}
	return get_next_freq(sg_policy, util, max_cap);
}

static void
sugov_update_shared(struct update_util_data *hook, u64 time, unsigned int flags)
{
	struct sugov_cpu *sg_cpu = container_of(hook, struct sugov_cpu, update_util);
	struct sugov_policy *sg_policy = sg_cpu->sg_policy;
	unsigned int next_f;
	raw_spin_lock(&sg_policy->update_lock);
	sugov_iowait_boost(sg_cpu, time, flags);
	sg_cpu->last_update = time;
	ignore_dl_rate_limit(sg_cpu);
	if (sugov_should_update_freq(sg_policy, time)) {
		next_f = sugov_next_freq_shared(sg_cpu, time);
		if (!sugov_update_next_freq(sg_policy, time, next_f))
			goto unlock;
		if (sg_policy->policy->fast_switch_enabled)
			cpufreq_driver_fast_switch(sg_policy->policy, next_f);
		else
			sugov_deferred_update(sg_policy);
	}
unlock:
	raw_spin_unlock(&sg_policy->update_lock);
}

static void sugov_work(struct kthread_work *work)
{
	struct sugov_policy *sg_policy = container_of(work, struct sugov_policy, work);
	unsigned int freq;
	unsigned long flags;
	raw_spin_lock_irqsave(&sg_policy->update_lock, flags);
	freq = sg_policy->next_freq;
	sg_policy->work_in_progress = false;
	raw_spin_unlock_irqrestore(&sg_policy->update_lock, flags);
	mutex_lock(&sg_policy->work_lock);
	__cpufreq_driver_target(sg_policy->policy, freq, CPUFREQ_RELATION_L);
	mutex_unlock(&sg_policy->work_lock);
}

static void sugov_irq_work(struct irq_work *irq_work)
{
	struct sugov_policy *sg_policy;
	sg_policy = container_of(irq_work, struct sugov_policy, irq_work);
	kthread_queue_work(&sg_policy->worker, &sg_policy->work);
}

/************************** sysfs interface ************************/
static struct sugov_tunables *global_tunables;
static DEFINE_MUTEX(global_tunables_lock);

static inline struct sugov_tunables *to_sugov_tunables(struct gov_attr_set *attr_set)
{
	return container_of(attr_set, struct sugov_tunables, attr_set);
}

static ssize_t boost_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", schedutil_boost_pct);
}

static ssize_t boost_store(struct gov_attr_set *attr_set, const char *buf, size_t count)
{
	unsigned int val;
	if (kstrtouint(buf, 10, &val))
		return -EINVAL;
	schedutil_boost_pct = clamp(val, 1U, 120U); /* Allow 0.1x - 1.2x */
	return count;
}

static ssize_t rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	struct sugov_tunables *tunables = to_sugov_tunables(attr_set);
	return sprintf(buf, "%u\n", tunables->rate_limit_us);
}

static ssize_t
rate_limit_us_store(struct gov_attr_set *attr_set, const char *buf, size_t count)
{
	struct sugov_tunables *tunables = to_sugov_tunables(attr_set);
	struct sugov_policy *sg_policy;
	unsigned int rate_limit_us;
	if (kstrtouint(buf, 10, &rate_limit_us))
		return -EINVAL;
	tunables->rate_limit_us = rate_limit_us;
	list_for_each_entry(sg_policy, &attr_set->policy_list, tunables_hook)
		sg_policy->freq_update_delay_ns = rate_limit_us * NSEC_PER_USEC;
	return count;
}

static ssize_t hispeed_load_show(struct gov_attr_set *attr_set, char *buf)
{
	struct sugov_tunables *tunables = to_sugov_tunables(attr_set);
	return scnprintf(buf, PAGE_SIZE, "%u\n", tunables->hispeed_load);
}

static ssize_t hispeed_load_store(struct gov_attr_set *attr_set, const char *buf, size_t count)
{
	struct sugov_tunables *tunables = to_sugov_tunables(attr_set);
	unsigned int val;
	if (kstrtouint(buf, 10, &val))
		return -EINVAL;
	tunables->hispeed_load = min(100U, val);
	return count;
}

static ssize_t hispeed_freq_show(struct gov_attr_set *attr_set, char *buf)
{
	struct sugov_tunables *tunables = to_sugov_tunables(attr_set);
	return scnprintf(buf, PAGE_SIZE, "%u\n", tunables->hispeed_freq);
}

static ssize_t hispeed_freq_store(struct gov_attr_set *attr_set, const char *buf, size_t count)
{
	struct sugov_tunables *tunables = to_sugov_tunables(attr_set);
	struct sugov_policy *sg_policy;
	unsigned int val, hs_util;
	unsigned long flags;
	if (kstrtouint(buf, 10, &val))
		return -EINVAL;
	tunables->hispeed_freq = val;
	list_for_each_entry(sg_policy, &attr_set->policy_list, tunables_hook) {
		raw_spin_lock_irqsave(&sg_policy->update_lock, flags);
		hs_util = freq_to_util(sg_policy, tunables->hispeed_freq);
		raw_spin_unlock_irqrestore(&sg_policy->update_lock, flags);
	}
	return count;
}

static ssize_t pl_show(struct gov_attr_set *attr_set, char *buf)
{
	struct sugov_tunables *tunables = to_sugov_tunables(attr_set);
	return scnprintf(buf, PAGE_SIZE, "%u\n", tunables->pl);
}

static ssize_t pl_store(struct gov_attr_set *attr_set, const char *buf, size_t count)
{
	struct sugov_tunables *tunables = to_sugov_tunables(attr_set);
	if (kstrtobool(buf, &tunables->pl))
		return -EINVAL;
	return count;
}

static struct governor_attr boost_attr = __ATTR_RW(boost);
static struct governor_attr rate_limit_us  = __ATTR_RW(rate_limit_us);
static struct governor_attr hispeed_load    = __ATTR_RW(hispeed_load);
static struct governor_attr hispeed_freq    = __ATTR_RW(hispeed_freq);
static struct governor_attr pl_attr         = __ATTR_RW(pl);

static struct attribute *sugov_attributes[] = {
	&boost_attr.attr,
	&rate_limit_us.attr,
	&hispeed_load.attr,
	&hispeed_freq.attr,
	&pl_attr.attr,
	NULL
};

static void sugov_tunables_free(struct kobject *kobj)
{
	struct gov_attr_set *attr_set = to_gov_attr_set(kobj);
	kfree(to_sugov_tunables(attr_set));
}

static struct kobj_type sugov_tunables_ktype = {
	.default_attrs = sugov_attributes,
	.sysfs_ops = &governor_sysfs_ops,
	.release = &sugov_tunables_free,
};

/********************** cpufreq governor interface *********************/
static struct cpufreq_governor schedutil_gov;

static struct sugov_policy *sugov_policy_alloc(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy;
	sg_policy = kzalloc(sizeof(*sg_policy), GFP_KERNEL);
	if (!sg_policy)
		return NULL;
	sg_policy->policy = policy;
	raw_spin_lock_init(&sg_policy->update_lock);
	return sg_policy;
}

static void sugov_policy_free(struct sugov_policy *sg_policy)
{
	kfree(sg_policy);
}

static int sugov_kthread_create(struct sugov_policy *sg_policy)
{
	struct sugov_tunables *tunables;
	struct task_struct *thread;
	struct sched_attr attr = {
		.size		= sizeof(struct sched_attr),
		.sched_policy	= SCHED_DEADLINE,
		.sched_flags	= SCHED_FLAG_SUGOV,
		.sched_nice	= 0,
		.sched_priority	= 0,
		.sched_runtime	=  1000000,
		.sched_deadline = 10000000,
		.sched_period	= 10000000,
	};
	struct cpufreq_policy *policy = sg_policy->policy;
	int ret;
	if (policy->fast_switch_enabled)
		return 0;
	kthread_init_work(&sg_policy->work, sugov_work);
	kthread_init_worker(&sg_policy->worker);
	thread = kthread_create(kthread_worker_fn, &sg_policy->worker,
				"sugov:%d",
				cpumask_first(policy->related_cpus));
	if (IS_ERR(thread)) {
		pr_err("failed to create sugov thread: %ld\n", PTR_ERR(thread));
		return PTR_ERR(thread);
	}
	ret = sched_setattr_nocheck(thread, &attr);
	if (ret) {
		kthread_stop(thread);
		pr_warn("%s: failed to set SCHED_DEADLINE\n", __func__);
		return ret;
	}
	sg_policy->thread = thread;
	if (!policy->dvfs_possible_from_any_cpu)
		kthread_bind_mask(thread, policy->related_cpus);
	init_irq_work(&sg_policy->irq_work, sugov_irq_work);
	mutex_init(&sg_policy->work_lock);
	wake_up_process(thread);
	return 0;
}

static void sugov_kthread_stop(struct sugov_policy *sg_policy)
{
	if (sg_policy->policy->fast_switch_enabled)
		return;
	kthread_flush_worker(&sg_policy->worker);
	kthread_stop(sg_policy->thread);
	mutex_destroy(&sg_policy->work_lock);
}

static struct sugov_tunables *sugov_tunables_alloc(struct sugov_policy *sg_policy)
{
	struct sugov_tunables *tunables;
	tunables = kzalloc(sizeof(*tunables), GFP_KERNEL);
	if (tunables) {
		gov_attr_set_init(&tunables->attr_set, &sg_policy->tunables_hook);
		if (!have_governor_per_policy())
			global_tunables = tunables;
	}
	return tunables;
}

static void sugov_clear_global_tunables(void)
{
	if (!have_governor_per_policy())
		global_tunables = NULL;
}

static int sugov_init(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy;
	struct sugov_tunables *tunables;
	int ret = 0;

	if (policy->governor_data)
		return -EBUSY;

	cpufreq_enable_fast_switch(policy);
	sg_policy = sugov_policy_alloc(policy);
	if (!sg_policy) {
		ret = -ENOMEM;
		goto disable_fast_switch;
	}
	ret = sugov_kthread_create(sg_policy);
	if (ret)
		goto free_sg_policy;
	mutex_lock(&global_tunables_lock);
	if (global_tunables) {
		if (WARN_ON(have_governor_per_policy())) {
			ret = -EINVAL;
			goto stop_kthread;
		}
		policy->governor_data = sg_policy;
		sg_policy->tunables = global_tunables;
		gov_attr_set_get(&global_tunables->attr_set, &sg_policy->tunables_hook);
		goto out;
	}
	tunables = sugov_tunables_alloc(sg_policy);
	if (!tunables) {
		ret = -ENOMEM;
		goto stop_kthread;
	}
	/* Tuned defaults for balanced power-saving + smooth UI */
	tunables->rate_limit_us = 3000;   /* 3ms rate limit (was 2ms) - less frequent switching */
	tunables->hispeed_load  = 85;     /* 85% load threshold (was 90) - ramp up slightly earlier for smoothness */
	tunables->hispeed_freq  = 0;
	tunables->pl            = false;

	policy->governor_data = sg_policy;
	sg_policy->tunables = tunables;
	ret = kobject_init_and_add(&tunables->attr_set.kobj, &sugov_tunables_ktype,
				   get_governor_parent_kobj(policy), "%s",
				   schedutil_gov.name);
	if (ret)
		goto fail;
out:
	mutex_unlock(&global_tunables_lock);
	return 0;
fail:
	kobject_put(&tunables->attr_set.kobj);
	policy->governor_data = NULL;
	sugov_clear_global_tunables();
stop_kthread:
	sugov_kthread_stop(sg_policy);
	mutex_unlock(&global_tunables_lock);
free_sg_policy:
	sugov_policy_free(sg_policy);
disable_fast_switch:
	cpufreq_disable_fast_switch(policy);
	pr_err("initialization failed (error %d)\n", ret);
	return ret;
}

static void sugov_exit(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy = policy->governor_data;
	struct sugov_tunables *tunables = sg_policy->tunables;
	unsigned int count;
	mutex_lock(&global_tunables_lock);
	count = gov_attr_set_put(&tunables->attr_set, &sg_policy->tunables_hook);
	policy->governor_data = NULL;
	if (!count)
		sugov_clear_global_tunables();
	mutex_unlock(&global_tunables_lock);
	sugov_kthread_stop(sg_policy);
	sugov_policy_free(sg_policy);
	cpufreq_disable_fast_switch(policy);
}

static int sugov_start(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy = policy->governor_data;
	void (*uu)(struct update_util_data *data, u64 time, unsigned int flags);
	unsigned int cpu;

	sg_policy->freq_update_delay_ns	= sg_policy->tunables->rate_limit_us * NSEC_PER_USEC;
	sg_policy->last_freq_update_time	= 0;
	sg_policy->next_freq			= 0;
	sg_policy->work_in_progress		= false;
	sg_policy->limits_changed		= false;
	sg_policy->cached_raw_freq		= 0;
	sg_policy->need_freq_update = cpufreq_driver_test_flags(CPUFREQ_NEED_UPDATE_LIMITS);

	for_each_cpu(cpu, policy->cpus) {
		struct sugov_cpu *sg_cpu = &per_cpu(sugov_cpu, cpu);
		memset(sg_cpu, 0, sizeof(*sg_cpu));
		sg_cpu->cpu			= cpu;
		sg_cpu->sg_policy		= sg_policy;
	}

	if (policy_is_shared(policy))
		uu = sugov_update_shared;
	else if (policy->fast_switch_enabled && cpufreq_driver_has_adjust_perf())
		uu = sugov_update_single_perf;
	else
		uu = sugov_update_single_freq;

	for_each_cpu(cpu, policy->cpus) {
		struct sugov_cpu *sg_cpu = &per_cpu(sugov_cpu, cpu);
		cpufreq_add_update_util_hook(cpu, &sg_cpu->update_util, uu);
	}
	return 0;
}

static void sugov_stop(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy = policy->governor_data;
	unsigned int cpu;
	for_each_cpu(cpu, policy->cpus)
		cpufreq_remove_update_util_hook(cpu);
	synchronize_rcu();
	if (!policy->fast_switch_enabled) {
		irq_work_sync(&sg_policy->irq_work);
		kthread_cancel_work_sync(&sg_policy->work);
	}
}

static void sugov_limits(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy = policy->governor_data;
	unsigned long flags, now;
	unsigned int freq;
	if (!policy->fast_switch_enabled) {
		mutex_lock(&sg_policy->work_lock);
		cpufreq_policy_apply_limits(policy);
		mutex_unlock(&sg_policy->work_lock);
	} else {
		raw_spin_lock_irqsave(&sg_policy->update_lock, flags);
		now = ktime_get_ns();
		freq = policy->cur;
		freq = cpufreq_driver_resolve_freq(policy, freq);
		if (sugov_update_next_freq(sg_policy, now, freq)) {
			sg_policy->cached_raw_freq = freq;
			cpufreq_driver_fast_switch(sg_policy->policy, freq);
		}
		raw_spin_unlock_irqrestore(&sg_policy->update_lock, flags);
	}
	sg_policy->limits_changed = true;
}

static struct cpufreq_governor schedutil_gov = {
	.name			= "schedutil",
	.owner			= THIS_MODULE,
	.dynamic_switching	= true,
	.init			= sugov_init,
	.exit			= sugov_exit,
	.start			= sugov_start,
	.stop			= sugov_stop,
	.limits			= sugov_limits,
};

#ifdef CONFIG_CPU_FREQ_DEFAULT_GOV_SCHEDUTIL
struct cpufreq_governor *cpufreq_default_governor(void)
{
	return &schedutil_gov;
}
#endif
cpufreq_governor_init(schedutil_gov);
