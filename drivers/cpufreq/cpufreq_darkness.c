/*
 * drivers/cpufreq/cpufreq_darkness.c
 *
 * Copyright (C) 2010-2014 The Linux Foundation. All rights reserved.
 * Copyright (C) 2014 Alucard24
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
 * The 'darkness' governor is a demand based switching governor derived
 * from the classic 'ondemand' algorithm with the tuning knobs that mobile
 * kernels need:
 *
 *   - up_threshold / down_differential: load window in which the current
 *     frequency is kept, i.e. explicit hysteresis against ping-pong,
 *   - freq_step: the size of a step as a percentage of the maximum
 *     frequency, so little and big clusters step proportionally,
 *   - hispeed_load / hispeed_freq: jump straight to a known good
 *     frequency instead of walking up the table,
 *   - boost / boostpulse: a userspace driven (Power HAL) override.
 *
 * The sampling and locking model is the one this tree already ships for
 * 'interactive' (per-cpu deferrable timer, enable_sem write lock around
 * every timer start/stop, policy->rwsem around the actual transition and
 * a single RT kthread doing the writes). That model is hotplug safe for a
 * big.LITTLE cluster that can be powered off as a whole by MTK HPS: the
 * timer of an offline CPU can never apply a transition that raced with
 * CPUFREQ_GOV_STOP, because the writer holds enable_sem and the callback
 * only ever takes it with down_read_trylock().
 */

#include <linux/cpu.h>
#include <linux/cpumask.h>
#include <linux/cpufreq.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kernel_stat.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/rwsem.h>
#include <linux/sched.h>
#include <linux/sched/rt.h>
#include <linux/slab.h>
#include <linux/time.h>
#include <linux/timer.h>

/* never sample faster than this, several drivers are slower to transition */
#define MIN_SAMPLING_RATE_US	(10 * USEC_PER_MSEC)

struct cpufreq_darkness_cpuinfo {
	struct timer_list cpu_timer;
	spinlock_t load_lock; /* protects the load accounting fields */
	u64 time_in_idle;
	u64 time_in_idle_timestamp;
	u64 time_in_nice;
	unsigned int prev_load;
	spinlock_t target_freq_lock; /* protects target freq */
	unsigned int target_freq;
	struct cpufreq_policy *policy;
	struct cpufreq_frequency_table *freq_table;
	struct rw_semaphore enable_sem;
	int governor_enabled;
};

static DEFINE_PER_CPU(struct cpufreq_darkness_cpuinfo, cpuinfo);

/* realtime thread handles frequency scaling */
static struct task_struct *speedchange_task;
static cpumask_t speedchange_cpumask;
static spinlock_t speedchange_cpumask_lock;
static struct mutex gov_lock;

struct cpufreq_darkness_tunables {
	int usage_count;
	/* sample period in usec */
#define DEFAULT_SAMPLING_RATE (100 * USEC_PER_MSEC)
	unsigned int sampling_rate;
	/* go up when the sampled load is at or above this percentage */
#define DEFAULT_UP_THRESHOLD 90
	unsigned int up_threshold;
	/* stay put while the load is above up_threshold - this */
#define DEFAULT_DOWN_DIFFERENTIAL 5
	unsigned int down_differential;
	/* one step, as a percentage of the maximum frequency */
#define DEFAULT_FREQ_STEP 5
	unsigned int freq_step;
	/* jump to hispeed_freq as soon as the load reaches this */
#define DEFAULT_HISPEED_LOAD 90
	unsigned int hispeed_load;
	unsigned int hispeed_freq;
#define DEFAULT_IGNORE_NICE_LOAD 0
	unsigned int ignore_nice_load;
#define DEFAULT_IO_IS_BUSY 0
	unsigned int io_is_busy;
	/* userspace driven boost */
	unsigned int boost;
#define DEFAULT_BOOSTPULSE_DURATION (100 * USEC_PER_MSEC)
	unsigned int boostpulse_duration;
	u64 boostpulse_endtime;
};

/* For cases where we have single governor instance for system */
static struct cpufreq_darkness_tunables *common_tunables;

static struct attribute_group *get_sysfs_attr(void);

static void cpufreq_darkness_timer_resched(
	struct cpufreq_darkness_cpuinfo *pcpu, int cpu)
{
	struct cpufreq_darkness_tunables *tunables =
		pcpu->policy->governor_data;

	pcpu->cpu_timer.expires = jiffies +
		usecs_to_jiffies(tunables->sampling_rate);
	add_timer_on(&pcpu->cpu_timer, cpu);
}

static void cpufreq_darkness_timer_start(
	struct cpufreq_darkness_tunables *tunables, int cpu)
{
	struct cpufreq_darkness_cpuinfo *pcpu = &per_cpu(cpuinfo, cpu);
	unsigned long flags;

	spin_lock_irqsave(&pcpu->load_lock, flags);
	pcpu->time_in_idle =
		get_cpu_idle_time(cpu, &pcpu->time_in_idle_timestamp,
				  tunables->io_is_busy);
	pcpu->time_in_nice = kcpustat_cpu(cpu).cpustat[CPUTIME_NICE];
	pcpu->prev_load = 0;
	spin_unlock_irqrestore(&pcpu->load_lock, flags);

	pcpu->cpu_timer.expires = jiffies +
		usecs_to_jiffies(tunables->sampling_rate);
	add_timer_on(&pcpu->cpu_timer, cpu);
}

/*
 * Sample the load of @cpu since the previous sample. Returns the load in
 * percent and leaves the accounting fields ready for the next sample.
 */
static unsigned int cpufreq_darkness_sample_load(int cpu)
{
	struct cpufreq_darkness_cpuinfo *pcpu = &per_cpu(cpuinfo, cpu);
	struct cpufreq_darkness_tunables *tunables =
		pcpu->policy->governor_data;
	u64 now, now_idle;
	unsigned int delta_idle, delta_time, load;
	u64 cur_nice;
	unsigned long cur_nice_jiffies;

	now_idle = get_cpu_idle_time(cpu, &now, tunables->io_is_busy);

	delta_idle = (unsigned int)(now_idle - pcpu->time_in_idle);
	delta_time = (unsigned int)(now - pcpu->time_in_idle_timestamp);

	if (tunables->ignore_nice_load) {
		cur_nice = kcpustat_cpu(cpu).cpustat[CPUTIME_NICE] -
			pcpu->time_in_nice;
		cur_nice_jiffies = (unsigned long)
			cputime64_to_jiffies64(cur_nice);
		pcpu->time_in_nice = kcpustat_cpu(cpu).cpustat[CPUTIME_NICE];
		delta_idle += jiffies_to_usecs(cur_nice_jiffies);
	}

	pcpu->time_in_idle = now_idle;
	pcpu->time_in_idle_timestamp = now;

	if (!delta_time || delta_time <= delta_idle)
		return 0;

	/*
	 * The deferrable timer does not fire while the CPU sleeps, so an
	 * unusually long sample means the CPU just woke up. Reuse the load
	 * of the previous window once, otherwise a task that woke up on an
	 * idle CPU would be served at the minimum frequency.
	 */
	if (delta_time > 2 * tunables->sampling_rate && pcpu->prev_load) {
		load = pcpu->prev_load;
		pcpu->prev_load = 0;
		return load;
	}

	load = (unsigned int)(100 * (u64)(delta_time - delta_idle) / delta_time);
	pcpu->prev_load = load;

	return load;
}

/*
 * io_is_busy changes what get_cpu_idle_time() counts as idle and
 * ignore_nice_load changes the nice baseline, so both invalidate the stored
 * per-cpu baseline. Re-read it, the same way the ondemand store handlers do,
 * otherwise the next sample is the difference of two different accounting
 * bases and reports a bogus load.
 */
static void cpufreq_darkness_resync_idle(
		struct cpufreq_darkness_tunables *tunables)
{
	struct cpufreq_darkness_cpuinfo *pcpu;
	unsigned int j;
	unsigned long flags;

	for_each_online_cpu(j) {
		pcpu = &per_cpu(cpuinfo, j);
		if (!pcpu->policy)
			continue;

		spin_lock_irqsave(&pcpu->load_lock, flags);
		pcpu->time_in_idle =
			get_cpu_idle_time(j, &pcpu->time_in_idle_timestamp,
					  tunables->io_is_busy);
		pcpu->time_in_nice = kcpustat_cpu(j).cpustat[CPUTIME_NICE];
		spin_unlock_irqrestore(&pcpu->load_lock, flags);
	}
}

static unsigned int cpufreq_darkness_step(struct cpufreq_darkness_tunables
					  *tunables, unsigned int freq)
{
	unsigned int step = (unsigned int)((u64)freq * tunables->freq_step / 100);

	return step ? step : 1;
}

/*
 * Decide the next frequency for one CPU. The result is a raw frequency that
 * is translated into a table entry by the caller.
 */
static unsigned int cpufreq_darkness_target_freq(
	struct cpufreq_darkness_cpuinfo *pcpu, unsigned int load,
	bool *scale_up)
{
	struct cpufreq_policy *policy = pcpu->policy;
	struct cpufreq_darkness_tunables *tunables = policy->governor_data;
	unsigned int max_f = policy->max;
	unsigned int min_f = policy->min;
	unsigned int stay_load;
	unsigned int step;
	unsigned int freq_next;
	bool boosted;

	boosted = tunables->boost ||
		ktime_to_us(ktime_get()) < tunables->boostpulse_endtime;

	if (boosted) {
		freq_next = max(tunables->hispeed_freq, policy->cur);
		*scale_up = true;
		goto out;
	}

	if (load >= tunables->hispeed_load) {
		freq_next = max(tunables->hispeed_freq, policy->cur);
		*scale_up = freq_next > policy->cur;
		goto out;
	}

	step = cpufreq_darkness_step(tunables, max_f);
	stay_load = tunables->up_threshold > tunables->down_differential ?
		tunables->up_threshold - tunables->down_differential : 0;

	if (load >= tunables->up_threshold) {
		freq_next = policy->cur + step;
		*scale_up = true;
	} else if (load > stay_load) {
		freq_next = policy->cur;
		*scale_up = true;
	} else {
		freq_next = policy->cur > step ? policy->cur - step : min_f;
		*scale_up = false;
	}

out:
	if (freq_next > max_f)
		freq_next = max_f;
	if (freq_next < min_f)
		freq_next = min_f;

	return freq_next;
}

static void cpufreq_darkness_timer(unsigned long data)
{
	struct cpufreq_darkness_cpuinfo *pcpu = &per_cpu(cpuinfo, data);
	struct cpufreq_darkness_tunables *tunables;
	unsigned int load, new_freq, index;
	bool scale_up = true;
	unsigned long flags;

	if (!down_read_trylock(&pcpu->enable_sem))
		return;
	if (!pcpu->governor_enabled)
		goto exit;

	tunables = pcpu->policy->governor_data;

	spin_lock_irqsave(&pcpu->load_lock, flags);
	load = cpufreq_darkness_sample_load(data);
	spin_unlock_irqrestore(&pcpu->load_lock, flags);

	spin_lock_irqsave(&pcpu->target_freq_lock, flags);
	new_freq = cpufreq_darkness_target_freq(pcpu, load, &scale_up);

	if (cpufreq_frequency_table_target(pcpu->policy, pcpu->freq_table,
					   new_freq,
					   scale_up ? CPUFREQ_RELATION_L :
						      CPUFREQ_RELATION_H,
					   &index)) {
		spin_unlock_irqrestore(&pcpu->target_freq_lock, flags);
		goto rearm;
	}

	new_freq = pcpu->freq_table[index].frequency;

	if (pcpu->target_freq == new_freq) {
		spin_unlock_irqrestore(&pcpu->target_freq_lock, flags);
		goto rearm;
	}

	pcpu->target_freq = new_freq;
	spin_unlock_irqrestore(&pcpu->target_freq_lock, flags);

	spin_lock_irqsave(&speedchange_cpumask_lock, flags);
	cpumask_set_cpu(data, &speedchange_cpumask);
	spin_unlock_irqrestore(&speedchange_cpumask_lock, flags);
	wake_up_process(speedchange_task);

rearm:
	if (!timer_pending(&pcpu->cpu_timer))
		cpufreq_darkness_timer_resched(pcpu, (int)data);

exit:
	up_read(&pcpu->enable_sem);
}

static void cpufreq_darkness_adjust_policy(struct cpufreq_policy *policy)
{
	struct cpufreq_darkness_cpuinfo *pcpu;
	unsigned int max_freq = 0;
	unsigned int i;

	/*
	 * One transition per policy: the highest request of the cluster
	 * wins, which is the semantic 'ondemand' gets from max_load over
	 * policy->cpus, without letting two timers race on the same policy.
	 */
	for_each_cpu(i, policy->cpus) {
		pcpu = &per_cpu(cpuinfo, i);
		max_freq = max(max_freq, pcpu->target_freq);
	}

	if (max_freq && max_freq != policy->cur)
		__cpufreq_driver_target(policy, max_freq, CPUFREQ_RELATION_H);
}

static int cpufreq_darkness_speedchange_task(void *data)
{
	unsigned int cpu;
	cpumask_t tmp_mask;
	unsigned long flags;
	struct cpufreq_darkness_cpuinfo *pcpu;

	while (1) {
		set_current_state(TASK_INTERRUPTIBLE);
		spin_lock_irqsave(&speedchange_cpumask_lock, flags);

		if (cpumask_empty(&speedchange_cpumask)) {
			spin_unlock_irqrestore(&speedchange_cpumask_lock,
					       flags);
			schedule();

			if (kthread_should_stop())
				break;

			spin_lock_irqsave(&speedchange_cpumask_lock, flags);
		}

		set_current_state(TASK_RUNNING);
		tmp_mask = speedchange_cpumask;
		cpumask_clear(&speedchange_cpumask);
		spin_unlock_irqrestore(&speedchange_cpumask_lock, flags);

		for_each_cpu(cpu, &tmp_mask) {
			pcpu = &per_cpu(cpuinfo, cpu);

			down_write(&pcpu->policy->rwsem);

			if (likely(down_read_trylock(&pcpu->enable_sem))) {
				if (likely(pcpu->governor_enabled))
					cpufreq_darkness_adjust_policy(
						pcpu->policy);
				up_read(&pcpu->enable_sem);
			}

			up_write(&pcpu->policy->rwsem);
		}
	}

	return 0;
}

static void cpufreq_darkness_boost(
	struct cpufreq_darkness_tunables *tunables)
{
	int i;
	int anyboost = 0;
	unsigned long flags[2];
	struct cpufreq_darkness_cpuinfo *pcpu;

	spin_lock_irqsave(&speedchange_cpumask_lock, flags[0]);

	for_each_online_cpu(i) {
		pcpu = &per_cpu(cpuinfo, i);

		if (!down_read_trylock(&pcpu->enable_sem))
			continue;

		if (!pcpu->governor_enabled) {
			up_read(&pcpu->enable_sem);
			continue;
		}

		if (tunables != pcpu->policy->governor_data) {
			up_read(&pcpu->enable_sem);
			continue;
		}

		spin_lock_irqsave(&pcpu->target_freq_lock, flags[1]);
		if (pcpu->target_freq < tunables->hispeed_freq) {
			pcpu->target_freq = tunables->hispeed_freq;
			cpumask_set_cpu(i, &speedchange_cpumask);
			anyboost = 1;
		}
		spin_unlock_irqrestore(&pcpu->target_freq_lock, flags[1]);

		up_read(&pcpu->enable_sem);
	}

	spin_unlock_irqrestore(&speedchange_cpumask_lock, flags[0]);

	if (anyboost)
		wake_up_process(speedchange_task);
}

static ssize_t show_sampling_rate(struct cpufreq_darkness_tunables *tunables,
		char *buf)
{
	return sprintf(buf, "%u\n", tunables->sampling_rate);
}

static ssize_t store_sampling_rate(struct cpufreq_darkness_tunables *tunables,
		const char *buf, size_t count)
{
	int ret;
	unsigned int val;

	/*
	 * kstrtouint, not kstrtoul: an unsigned long that does not fit into the
	 * unsigned int field below would silently become 0, and a zero
	 * sampling rate arms the timer at "now" on every run.
	 */
	ret = kstrtouint(buf, 0, &val);
	if (ret < 0)
		return ret;
	if (val < MIN_SAMPLING_RATE_US)
		val = MIN_SAMPLING_RATE_US;

	tunables->sampling_rate = val;
	return count;
}

static ssize_t show_up_threshold(struct cpufreq_darkness_tunables *tunables,
		char *buf)
{
	return sprintf(buf, "%u\n", tunables->up_threshold);
}

static ssize_t store_up_threshold(struct cpufreq_darkness_tunables *tunables,
		const char *buf, size_t count)
{
	int ret;
	unsigned long val;

	ret = kstrtoul(buf, 0, &val);
	if (ret < 0)
		return ret;
	if (val < 1 || val > 100)
		return -EINVAL;

	tunables->up_threshold = val;
	return count;
}

static ssize_t show_down_differential(
	struct cpufreq_darkness_tunables *tunables, char *buf)
{
	return sprintf(buf, "%u\n", tunables->down_differential);
}

static ssize_t store_down_differential(
	struct cpufreq_darkness_tunables *tunables, const char *buf,
	size_t count)
{
	int ret;
	unsigned long val;

	ret = kstrtoul(buf, 0, &val);
	if (ret < 0)
		return ret;
	/*
	 * stay_load = up_threshold - down_differential saturates at 0 once the
	 * differential exceeds the threshold, which turns the "keep the
	 * frequency" window into "step up on any load".
	 */
	if (val > tunables->up_threshold)
		return -EINVAL;

	tunables->down_differential = val;
	return count;
}

static ssize_t show_freq_step(struct cpufreq_darkness_tunables *tunables,
		char *buf)
{
	return sprintf(buf, "%u\n", tunables->freq_step);
}

static ssize_t store_freq_step(struct cpufreq_darkness_tunables *tunables,
		const char *buf, size_t count)
{
	int ret;
	unsigned long val;

	ret = kstrtoul(buf, 0, &val);
	if (ret < 0)
		return ret;
	if (val < 1 || val > 100)
		return -EINVAL;

	tunables->freq_step = val;
	return count;
}

static ssize_t show_hispeed_load(struct cpufreq_darkness_tunables *tunables,
		char *buf)
{
	return sprintf(buf, "%u\n", tunables->hispeed_load);
}

static ssize_t store_hispeed_load(struct cpufreq_darkness_tunables *tunables,
		const char *buf, size_t count)
{
	int ret;
	unsigned long val;

	ret = kstrtoul(buf, 0, &val);
	if (ret < 0)
		return ret;
	/*
	 * A zero hispeed_load makes "load >= hispeed_load" true for every
	 * sample, and hispeed_freq defaults to policy->max, so the cluster
	 * would stay pinned at its maximum and up_threshold / freq_step would
	 * never be reached.
	 */
	if (val < 1 || val > 100)
		return -EINVAL;

	tunables->hispeed_load = val;
	return count;
}

static ssize_t show_hispeed_freq(struct cpufreq_darkness_tunables *tunables,
		char *buf)
{
	return sprintf(buf, "%u\n", tunables->hispeed_freq);
}

static ssize_t store_hispeed_freq(struct cpufreq_darkness_tunables *tunables,
		const char *buf, size_t count)
{
	int ret;
	unsigned long val;

	ret = kstrtoul(buf, 0, &val);
	if (ret < 0)
		return ret;
	/*
	 * START only fills hispeed_freq when it is still 0, so storing 0 while
	 * the governor runs would leave the hispeed branch returning the
	 * current frequency and the governor could never ramp up again.
	 */
	if (!val)
		return -EINVAL;

	tunables->hispeed_freq = val;
	return count;
}

static ssize_t show_ignore_nice_load(struct cpufreq_darkness_tunables
		*tunables, char *buf)
{
	return sprintf(buf, "%u\n", tunables->ignore_nice_load);
}

static ssize_t store_ignore_nice_load(struct cpufreq_darkness_tunables
		*tunables, const char *buf, size_t count)
{
	int ret;
	unsigned long val;

	ret = kstrtoul(buf, 0, &val);
	if (ret < 0)
		return ret;

	if (tunables->ignore_nice_load != !!val) {
		tunables->ignore_nice_load = !!val;
		cpufreq_darkness_resync_idle(tunables);
	}
	return count;
}

static ssize_t show_io_is_busy(struct cpufreq_darkness_tunables *tunables,
		char *buf)
{
	return sprintf(buf, "%u\n", tunables->io_is_busy);
}

static ssize_t store_io_is_busy(struct cpufreq_darkness_tunables *tunables,
		const char *buf, size_t count)
{
	int ret;
	unsigned long val;

	ret = kstrtoul(buf, 0, &val);
	if (ret < 0)
		return ret;

	if (tunables->io_is_busy != !!val) {
		tunables->io_is_busy = !!val;
		cpufreq_darkness_resync_idle(tunables);
	}
	return count;
}

static ssize_t show_boost(struct cpufreq_darkness_tunables *tunables,
			  char *buf)
{
	return sprintf(buf, "%u\n", tunables->boost);
}

static ssize_t store_boost(struct cpufreq_darkness_tunables *tunables,
			   const char *buf, size_t count)
{
	int ret;
	unsigned long val;

	ret = kstrtoul(buf, 0, &val);
	if (ret < 0)
		return ret;

	tunables->boost = !!val;
	if (tunables->boost) {
		cpufreq_darkness_boost(tunables);
	} else {
		tunables->boostpulse_endtime = ktime_to_us(ktime_get());
	}

	return count;
}

static ssize_t store_boostpulse(struct cpufreq_darkness_tunables *tunables,
				const char *buf, size_t count)
{
	int ret;
	unsigned long val;

	ret = kstrtoul(buf, 0, &val);
	if (ret < 0)
		return ret;

	tunables->boostpulse_endtime = ktime_to_us(ktime_get()) +
		tunables->boostpulse_duration;
	cpufreq_darkness_boost(tunables);

	return count;
}

static ssize_t show_boostpulse_duration(struct cpufreq_darkness_tunables
		*tunables, char *buf)
{
	return sprintf(buf, "%u\n", tunables->boostpulse_duration);
}

static ssize_t store_boostpulse_duration(struct cpufreq_darkness_tunables
		*tunables, const char *buf, size_t count)
{
	int ret;
	unsigned int val;

	ret = kstrtouint(buf, 0, &val);
	if (ret < 0)
		return ret;

	tunables->boostpulse_duration = val;
	return count;
}

/*
 * Create show/store routines
 * - sys: One governor instance for complete SYSTEM
 * - pol: One governor instance per struct cpufreq_policy
 */
#define show_gov_pol_sys(file_name)					\
static ssize_t show_##file_name##_gov_sys				\
(struct kobject *kobj, struct kobj_attribute *attr, char *buf)		\
{									\
	return show_##file_name(common_tunables, buf);			\
}									\
									\
static ssize_t show_##file_name##_gov_pol				\
(struct cpufreq_policy *policy, char *buf)				\
{									\
	return show_##file_name(policy->governor_data, buf);		\
}

#define store_gov_pol_sys(file_name)					\
static ssize_t store_##file_name##_gov_sys				\
(struct kobject *kobj, struct kobj_attribute *attr, const char *buf,	\
	size_t count)							\
{									\
	return store_##file_name(common_tunables, buf, count);		\
}									\
									\
static ssize_t store_##file_name##_gov_pol				\
(struct cpufreq_policy *policy, const char *buf, size_t count)		\
{									\
	return store_##file_name(policy->governor_data, buf, count);	\
}

#define show_store_gov_pol_sys(file_name)				\
show_gov_pol_sys(file_name);						\
store_gov_pol_sys(file_name)

show_store_gov_pol_sys(sampling_rate);
show_store_gov_pol_sys(up_threshold);
show_store_gov_pol_sys(down_differential);
show_store_gov_pol_sys(freq_step);
show_store_gov_pol_sys(hispeed_load);
show_store_gov_pol_sys(hispeed_freq);
show_store_gov_pol_sys(ignore_nice_load);
show_store_gov_pol_sys(io_is_busy);
show_store_gov_pol_sys(boost);
store_gov_pol_sys(boostpulse);
show_store_gov_pol_sys(boostpulse_duration);

#define gov_sys_attr_rw(_name)						\
static struct kobj_attribute _name##_gov_sys =				\
__ATTR(_name, 0644, show_##_name##_gov_sys, store_##_name##_gov_sys)

#define gov_pol_attr_rw(_name)						\
static struct freq_attr _name##_gov_pol =				\
__ATTR(_name, 0644, show_##_name##_gov_pol, store_##_name##_gov_pol)

#define gov_sys_pol_attr_rw(_name)					\
	gov_sys_attr_rw(_name);						\
	gov_pol_attr_rw(_name)

gov_sys_pol_attr_rw(sampling_rate);
gov_sys_pol_attr_rw(up_threshold);
gov_sys_pol_attr_rw(down_differential);
gov_sys_pol_attr_rw(freq_step);
gov_sys_pol_attr_rw(hispeed_load);
gov_sys_pol_attr_rw(hispeed_freq);
gov_sys_pol_attr_rw(ignore_nice_load);
gov_sys_pol_attr_rw(io_is_busy);
gov_sys_pol_attr_rw(boost);
gov_sys_pol_attr_rw(boostpulse_duration);

static struct kobj_attribute boostpulse_gov_sys =
	__ATTR(boostpulse, 0200, NULL, store_boostpulse_gov_sys);

static struct freq_attr boostpulse_gov_pol =
	__ATTR(boostpulse, 0200, NULL, store_boostpulse_gov_pol);

static struct attribute *darkness_attributes_gov_sys[] = {
	&sampling_rate_gov_sys.attr,
	&up_threshold_gov_sys.attr,
	&down_differential_gov_sys.attr,
	&freq_step_gov_sys.attr,
	&hispeed_load_gov_sys.attr,
	&hispeed_freq_gov_sys.attr,
	&ignore_nice_load_gov_sys.attr,
	&io_is_busy_gov_sys.attr,
	&boost_gov_sys.attr,
	&boostpulse_gov_sys.attr,
	&boostpulse_duration_gov_sys.attr,
	NULL,
};

static struct attribute_group darkness_attr_group_gov_sys = {
	.attrs = darkness_attributes_gov_sys,
	.name = "darkness",
};

static struct attribute *darkness_attributes_gov_pol[] = {
	&sampling_rate_gov_pol.attr,
	&up_threshold_gov_pol.attr,
	&down_differential_gov_pol.attr,
	&freq_step_gov_pol.attr,
	&hispeed_load_gov_pol.attr,
	&hispeed_freq_gov_pol.attr,
	&ignore_nice_load_gov_pol.attr,
	&io_is_busy_gov_pol.attr,
	&boost_gov_pol.attr,
	&boostpulse_gov_pol.attr,
	&boostpulse_duration_gov_pol.attr,
	NULL,
};

static struct attribute_group darkness_attr_group_gov_pol = {
	.attrs = darkness_attributes_gov_pol,
	.name = "darkness",
};

static struct attribute_group *get_sysfs_attr(void)
{
	if (have_governor_per_policy())
		return &darkness_attr_group_gov_pol;
	else
		return &darkness_attr_group_gov_sys;
}

static int cpufreq_governor_darkness(struct cpufreq_policy *policy,
		unsigned int event)
{
	int rc;
	unsigned int j;
	struct cpufreq_darkness_cpuinfo *pcpu;
	struct cpufreq_frequency_table *freq_table;
	struct cpufreq_darkness_tunables *tunables;
	unsigned long flags;

	if (have_governor_per_policy())
		tunables = policy->governor_data;
	else
		tunables = common_tunables;

	WARN_ON(!tunables && (event != CPUFREQ_GOV_POLICY_INIT));

	switch (event) {
	case CPUFREQ_GOV_POLICY_INIT:
		if (have_governor_per_policy()) {
			WARN_ON(tunables);
		} else if (tunables) {
			tunables->usage_count++;
			policy->governor_data = tunables;
			return 0;
		}

		tunables = kzalloc(sizeof(*tunables), GFP_KERNEL);
		if (!tunables) {
			pr_err("%s: POLICY_INIT: kzalloc failed\n", __func__);
			return -ENOMEM;
		}

		tunables->usage_count = 1;
		tunables->sampling_rate = DEFAULT_SAMPLING_RATE;
		tunables->up_threshold = DEFAULT_UP_THRESHOLD;
		tunables->down_differential = DEFAULT_DOWN_DIFFERENTIAL;
		tunables->freq_step = DEFAULT_FREQ_STEP;
		tunables->hispeed_load = DEFAULT_HISPEED_LOAD;
		tunables->ignore_nice_load = DEFAULT_IGNORE_NICE_LOAD;
		tunables->io_is_busy = DEFAULT_IO_IS_BUSY;
		tunables->boostpulse_duration = DEFAULT_BOOSTPULSE_DURATION;
		tunables->boost = 0;
		tunables->boostpulse_endtime = 0;

		policy->governor_data = tunables;
		if (!have_governor_per_policy()) {
			common_tunables = tunables;
		}

		rc = sysfs_create_group(get_governor_parent_kobj(policy),
				get_sysfs_attr());
		if (rc) {
			kfree(tunables);
			policy->governor_data = NULL;
			if (!have_governor_per_policy()) {
				common_tunables = NULL;
			}
			return rc;
		}

		break;

	case CPUFREQ_GOV_POLICY_EXIT:
		if (!--tunables->usage_count) {
			sysfs_remove_group(get_governor_parent_kobj(policy),
					get_sysfs_attr());

			kfree(tunables);
			common_tunables = NULL;
		}

		policy->governor_data = NULL;
		break;

	case CPUFREQ_GOV_START:
		mutex_lock(&gov_lock);

		freq_table = cpufreq_frequency_get_table(policy->cpu);
		if (tunables && !tunables->hispeed_freq)
			tunables->hispeed_freq = policy->max;

		for_each_cpu(j, policy->cpus) {
			pcpu = &per_cpu(cpuinfo, j);
			pcpu->policy = policy;
			pcpu->freq_table = freq_table;
			pcpu->target_freq = policy->cur;
			down_write(&pcpu->enable_sem);
			del_timer_sync(&pcpu->cpu_timer);
			cpufreq_darkness_timer_start(tunables, j);
			pcpu->governor_enabled = 1;
			up_write(&pcpu->enable_sem);
		}

		mutex_unlock(&gov_lock);
		break;

	case CPUFREQ_GOV_STOP:
		mutex_lock(&gov_lock);
		for_each_cpu(j, policy->cpus) {
			pcpu = &per_cpu(cpuinfo, j);
			down_write(&pcpu->enable_sem);
			pcpu->governor_enabled = 0;
			del_timer_sync(&pcpu->cpu_timer);
			up_write(&pcpu->enable_sem);
		}

		mutex_unlock(&gov_lock);
		break;

	case CPUFREQ_GOV_LIMITS:
		if (policy->max < policy->cur)
			__cpufreq_driver_target(policy,
					policy->max, CPUFREQ_RELATION_H);
		else if (policy->min > policy->cur)
			__cpufreq_driver_target(policy,
					policy->min, CPUFREQ_RELATION_L);
		for_each_cpu(j, policy->cpus) {
			pcpu = &per_cpu(cpuinfo, j);

			down_read(&pcpu->enable_sem);
			if (pcpu->governor_enabled == 0) {
				up_read(&pcpu->enable_sem);
				continue;
			}

			spin_lock_irqsave(&pcpu->target_freq_lock, flags);
			if (policy->max < pcpu->target_freq)
				pcpu->target_freq = policy->max;
			else if (policy->min > pcpu->target_freq)
				pcpu->target_freq = policy->min;

			spin_unlock_irqrestore(&pcpu->target_freq_lock, flags);
			up_read(&pcpu->enable_sem);
		}
		break;
	}
	return 0;
}

#ifndef CONFIG_CPU_FREQ_DEFAULT_GOV_DARKNESS
static
#endif
struct cpufreq_governor cpufreq_gov_darkness = {
	.name = "darkness",
	.governor = cpufreq_governor_darkness,
	.max_transition_latency = 10000000,
	.owner = THIS_MODULE,
};

static int __init cpufreq_darkness_init(void)
{
	unsigned int i;
	struct cpufreq_darkness_cpuinfo *pcpu;
	struct sched_param param = { .sched_priority = MAX_RT_PRIO-1 };
	int ret;

	/* Initalize per-cpu timers */
	for_each_possible_cpu(i) {
		pcpu = &per_cpu(cpuinfo, i);
		init_timer_deferrable(&pcpu->cpu_timer);
		pcpu->cpu_timer.function = cpufreq_darkness_timer;
		pcpu->cpu_timer.data = i;
		spin_lock_init(&pcpu->load_lock);
		spin_lock_init(&pcpu->target_freq_lock);
		init_rwsem(&pcpu->enable_sem);
	}

	spin_lock_init(&speedchange_cpumask_lock);
	mutex_init(&gov_lock);
	speedchange_task =
		kthread_create(cpufreq_darkness_speedchange_task, NULL,
			       "cfdarkness");
	if (IS_ERR(speedchange_task))
		return PTR_ERR(speedchange_task);

	sched_setscheduler_nocheck(speedchange_task, SCHED_FIFO, &param);
	get_task_struct(speedchange_task);

	/* NB: wake up so the thread does not look hung to the freezer */
	wake_up_process(speedchange_task);

	ret = cpufreq_register_governor(&cpufreq_gov_darkness);
	if (ret) {
		/* no exit path runs for a bool config, do not leak the thread */
		kthread_stop(speedchange_task);
		put_task_struct(speedchange_task);
	}

	return ret;
}

#ifdef CONFIG_CPU_FREQ_DEFAULT_GOV_DARKNESS
fs_initcall(cpufreq_darkness_init);
#else
module_init(cpufreq_darkness_init);
#endif

static void __exit cpufreq_darkness_exit(void)
{
	cpufreq_unregister_governor(&cpufreq_gov_darkness);
	kthread_stop(speedchange_task);
	put_task_struct(speedchange_task);
}

module_exit(cpufreq_darkness_exit);

MODULE_AUTHOR("Alucard24");
MODULE_DESCRIPTION("'cpufreq_darkness' - A demand based cpufreq governor");
MODULE_LICENSE("GPL");
