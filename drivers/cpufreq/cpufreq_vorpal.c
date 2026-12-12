// SPDX-License-Identifier: GPL-2.0
/*
 * Vorpal CPUFreq Governor v2.4 — Heterogeneous multi-core governor for Linux.
 * Supports daily (gaming_mode=0) and gaming (gaming_mode=1) profiles via sysfs.
 * Author: Templar Dev (Steambot12)
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/kthread.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/sched/topology.h>
#include <linux/rcupdate.h>
#include <linux/sched/rt.h>
#include <linux/sched/cpufreq.h>
#include <uapi/linux/sched/types.h>
#include <linux/tick.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/irq_work.h>
#include <linux/percpu.h>
#include <linux/spinlock.h>
#include <linux/mutex.h>
#include <linux/kobject.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <linux/atomic.h>
#include <linux/list.h>
#include <linux/suspend.h>
#include <linux/thermal.h>
#include <linux/power_supply.h>
#ifdef CONFIG_INPUT
#include <linux/input.h>
#endif

#define CREATE_TRACE_POINTS
#include <trace/events/vorpal.h>

#define CPUFREQ_VORPAL_NAME	"vorpal"
#define CPUFREQ_VORPAL_VERSION	"2.4"
#define CPUFREQ_VORPAL_AUTHOR	"Templar Dev"

#ifndef SCHED_FLAG_SUGOV
#define SCHED_FLAG_SUGOV	0x10000000
#endif

/* Weak linkage allows standalone compilation without out-of-tree sched exports */
extern void rfx_get_util_gki510(int cpu, unsigned long boost,
				unsigned long *util, unsigned long *bwmin) __attribute__((weak));
extern bool rfx_dl_bw_exceeded_gki510(int cpu, unsigned long bwmin) __attribute__((weak));
extern int rfx_setattr_sugov_gki510(struct task_struct *t) __attribute__((weak));

enum schedutil_type {
	FREQUENCY_UTIL,
	ENERGY_UTIL,
};
extern unsigned long schedutil_cpu_util(int cpu, unsigned long util_cfs,
					unsigned long max, enum schedutil_type type,
					struct task_struct *p);

#define RFX_LITTLE_CAP_THRESHOLD	614

/* Daily profile (gaming_mode=0) */
#define RFX_LITTLE_RATE_US		2000
#define RFX_LITTLE_UP_US		500
#define RFX_LITTLE_DOWN_US		3000

#define RFX_BIG_RATE_US			2000
#define RFX_BIG_UP_US			500
#define RFX_BIG_DOWN_US			4000

#define RFX_D_IDLE_EVAL_US		8000
#define RFX_D_DORMANT_EVAL_US		10000
#define RFX_D_DORMANT_ENTER_NS		(60 * NSEC_PER_MSEC)
#define RFX_D_LIGHT_EVAL_OPP_PCT	30
#define RFX_D_LIGHT_EVAL_US		4000
#define RFX_D_PARK_ENTER_EVALS		4

#define RFX_D_LITTLE_CAP_PCT		68
#define RFX_D_LITTLE_SUSTAINED_CAP_PCT	80
#define RFX_D_LITTLE_LIFT_PCT		50
#define RFX_D_LITTLE_DROP_PCT		35

#define RFX_D_BIG_CAP_PCT		76
#define RFX_D_BIG_SUSTAINED_CAP_PCT	86
#define RFX_D_BIG_LIFT_PCT		50
#define RFX_D_BIG_DROP_PCT		34

#define RFX_D_PRIME_CAP_PCT		62
#define RFX_D_PRIME_SUSTAINED_CAP_PCT	78
#define RFX_D_PRIME_LIFT_PCT		56
#define RFX_D_PRIME_DROP_PCT		38

#define RFX_D_LITTLE_FLOOR_PCT		32
#define RFX_D_LITTLE_FLOOR_ARM_PCT	18
#define RFX_D_LITTLE_FLOOR_REARM_PCT	8
#define RFX_D_LITTLE_FLOOR_NS		(55 * NSEC_PER_MSEC)
#define RFX_D_TOUCH_MS			180

#define RFX_D_ENERGY_AWARE		1
#define RFX_D_ENERGY_AWARE_MIN_PCT	20
#define RFX_D_LITTLE_MIN_SAMPLE_US	4000
#define RFX_D_BIG_MIN_SAMPLE_US		6000

/* Gaming profile (gaming_mode=1) */
#define RFX_FAST_RATE_US		500
#define RFX_GAMING_UP_US		0
#define RFX_GAMING_DOWN_US		10000
#define RFX_GAMING_DOWN_PCT_PER_2MS	1
#define RFX_G_MIN_SAMPLE_US_DEFAULT	18000

#define RFX_G_PRIME_FLOOR_PCT		46
#define RFX_G_BIG_FLOOR_PCT		50
#define RFX_G_LITTLE_FLOOR_PCT		40
#define RFX_G_IDLE_FLOOR_PCT		22
#define RFX_G_WARMUP_FLOOR_PCT		68

#define RFX_G_LITTLE_CAP_PCT		100
#define RFX_G_PRIME_CAP_PCT		100
#define RFX_G_BIG_CAP_PCT		100

#define RFX_G_THERMAL_ACCUM_PCT		76
#define RFX_G_THERMAL_ACC_MAX		2400000

#define RFX_G_THERM_POLL_MS		1000
#define RFX_D_THERM_POLL_MS		3000
#define RFX_D_THERM_IDLE_POLL_MS	10000
#define RFX_G_TEMP_PREBRAKE_MC		41000
#define RFX_G_TEMP_SOFT_MC		42500
#define RFX_G_TEMP_COOL_EXIT_MC		42500
#define RFX_G_TEMP_TARGET_MC		43500
#define RFX_G_TEMP_COOL_ENTER_MC	43800
#define RFX_G_TEMP_CEIL_MC		44500
#define RFX_G_TEMP_MAX_MC		45500
#define RFX_G_TEMP_CHARGE_OFFSET_MC	1000
#define RFX_G_TEMP_CHARGE_START_MC	38500
#define RFX_G_TEMP_RISE_FAST_MC		500
#define RFX_G_TEMP_INT_MAX_PCT		6
#define RFX_G_TEMP_VALID_MIN_MC		10000
#define RFX_G_TEMP_VALID_MAX_MC		80000

#define RFX_G_TAP_WAKE_COOLDOWN_US	250
#define RFX_G_HISPEED_PCT_DEFAULT	68
#define RFX_G_GO_HISPEED_PCT_DEFAULT	54
#define RFX_G_HISPEED_HOLD_US_DEFAULT	22000
#define RFX_G_TOUCH_PCT_DEFAULT		58
#define RFX_G_TOUCH_DRAG_PCT_DEFAULT	54
#define RFX_G_TOUCH_COOL_PCT_DEFAULT	48
#define RFX_G_LITTLE_TOUCH_PCT_DEFAULT	46
#define RFX_G_LITTLE_DRAG_PCT_DEFAULT	42
#define RFX_G_LITTLE_COOL_PCT_DEFAULT	38
#define RFX_G_TOUCH_MS_DEFAULT		180

#define RFX_G_FLOOR_GATE_PCT		15
#define RFX_G_FLOOR_GATE_EXIT_PCT	28
#define RFX_G_GATE_DWELL_MS		250
#define RFX_G_GATE_EXIT_DWELL_MS	16

#define RFX_WARMUP_RAMP_DOWN_MS		60
#define RFX_WARMUP_REARM_RAMP_DOWN_MS	300
#define RFX_GAMING_WARMUP_NS		(400 * NSEC_PER_MSEC)
#define RFX_GAMING_WARMUP_MAX_NS	(2000 * NSEC_PER_MSEC)
#define RFX_GAMING_WARMUP_TRIGGER_PCT	50
#define RFX_GAMING_WARMUP_EXTEND_PCT	68
#define RFX_GAMING_WARMUP_RELEASE_PCT	32
#define RFX_GAMING_WARMUP_RELEASE_NS	(100 * NSEC_PER_MSEC)
#define RFX_GAMING_WARMUP_HARD_CANCEL_PCT	86
#define RFX_GAMING_WARMUP_HARD_CANCEL_EVALS	6
#define RFX_GAMING_REARM_QUIET_NS	(3000 * NSEC_PER_MSEC)

#define RFX_G_RISK_ARM_PCT		80
#define RFX_G_RISK_CLEAR_PCT		42
#define RFX_G_RISK_BOOST_NS		(120 * NSEC_PER_MSEC)
#define RFX_G_DESCEND_DROP_PCT		10
#define RFX_G_DESCEND_FROM_PCT		45
#define RFX_G_DESCEND_HOLD_NS		(20 * NSEC_PER_MSEC)
#define RFX_G_SPIKE_MIN_PCT		54
#define RFX_G_SPIKE_JUMP_PCT		18
#define RFX_G_SPIKE_HOLD_NS		(24 * NSEC_PER_MSEC)

#define RFX_G_COOL_ENTER_PCT		75
#define RFX_G_COOL_EXIT_PCT		82
#define RFX_G_COOL_STEADY_FLOOR_PCT	40
#define RFX_G_COOL_DEEP_PCT		55
#define RFX_G_COOL_PRIME_CAP_PCT	82

/* Gaming performance lock: hold active cluster flat at eff_cap */
#define RFX_G_LOCK_DEMAND_PCT		20
#define RFX_G_LOCK_HOLD_NS		(500 * NSEC_PER_MSEC)

#define RFX_EMA_DECAY_PERIOD_NS		250000
#define RFX_EMA_GAMING_DIVISOR		160
#define RFX_EMA_DAILY_DIVISOR		12
#define RFX_EMA_MAX_STEPS		40

#define RFX_HEADROOM_DAILY_HIGH		18
#define RFX_HEADROOM_DAILY_GATE_LITTLE	10
#define RFX_HEADROOM_DAILY_GATE_BIG	12
#define RFX_HEADROOM_GAMING		25
#define RFX_HEADROOM_GAMING_GATE	5
#define RFX_SAT_TO_MAX_GAMING_PCT	78
#define RFX_SAT_TO_MAX_DAILY_PCT	88

#define RFX_CEIL_RISE_PCT_PER_2MS	2
#define RFX_CEIL_FALL_DWELL_NS		(15 * NSEC_PER_MSEC)
#define RFX_CEIL_FALL_BYPASS_PCT	8

#define IOWAIT_BOOST_MIN		(SCHED_CAPACITY_SCALE / 8)

static atomic_t rfx_gaming = ATOMIC_INIT(0);
static atomic64_t rfx_input_ts = ATOMIC64_INIT(0);
static atomic_t rfx_finger_down = ATOMIC_INIT(0);
static atomic64_t rfx_tap_ts = ATOMIC64_INIT(0);
static atomic_t rfx_dev_temp_mc = ATOMIC_INIT(0);
static atomic_t rfx_temp_rise_trim = ATOMIC_INIT(0);
static atomic_t rfx_therm_int_q8 = ATOMIC_INIT(0);
static atomic_t rfx_charging = ATOMIC_INIT(0);
static int rfx_prev_temp_mc;
static const char *rfx_therm_zone_name;

static const char * const rfx_therm_zone_candidates[] = {
	"battery",
	"batt-therm",
	"battery-therm",
	"bms",
	"mtktsbattery",
	"skin-therm",
	"quiet-therm",
};

static LIST_HEAD(rfx_policy_list);
static DEFINE_SPINLOCK(rfx_policy_list_lock);
static atomic_t rfx_active_policies = ATOMIC_INIT(0);

static inline bool rfx_gaming_enabled(void)
{
	return atomic_read(&rfx_gaming) != 0;
}

/* Add +1.0C offset when charging >= RFX_G_TEMP_CHARGE_START_MC */
static inline int rfx_effective_temp_mc(void)
{
	int temp_mc = atomic_read(&rfx_dev_temp_mc);

	if (temp_mc >= RFX_G_TEMP_CHARGE_START_MC && atomic_read(&rfx_charging))
		temp_mc += RFX_G_TEMP_CHARGE_OFFSET_MC;
	return temp_mc;
}

static void rfx_therm_poll_workfn(struct work_struct *work);
static DECLARE_DELAYED_WORK(rfx_therm_work, rfx_therm_poll_workfn);

static bool rfx_read_psy_temp_by_name(const char *name, int *out_mc)
{
	struct power_supply *psy;
	union power_supply_propval val;
	int temp_mc;

	psy = power_supply_get_by_name(name);
	if (!psy)
		return false;
	if (power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val)) {
		power_supply_put(psy);
		return false;
	}
	power_supply_put(psy);

	/* POWER_SUPPLY_PROP_TEMP is reported in tenths of a degree Celsius */
	temp_mc = val.intval * 100;
	if (temp_mc < RFX_G_TEMP_VALID_MIN_MC || temp_mc > RFX_G_TEMP_VALID_MAX_MC)
		return false;
	*out_mc = temp_mc;
	return true;
}

static bool rfx_read_zone_temp(const char *name, int *out_mc)
{
	struct thermal_zone_device *tz;
	int temp = 0;

	tz = thermal_zone_get_zone_by_name(name);
	if (IS_ERR_OR_NULL(tz))
		return false;
	if (thermal_zone_get_temp(tz, &temp))
		return false;
	if (temp < RFX_G_TEMP_VALID_MIN_MC || temp > RFX_G_TEMP_VALID_MAX_MC)
		return false;
	*out_mc = temp;
	return true;
}

static void rfx_therm_poll_workfn(struct work_struct *work)
{
	int temp_mc = 0;
	int eff_mc = 0;
	bool valid = false;
	unsigned int poll_ms = RFX_G_THERM_POLL_MS;

	if (!atomic_read(&rfx_active_policies))
		return;

	/* Prefer battery/bms power_supply; fall back to battery/skin thermal zones only */
	valid = rfx_read_psy_temp_by_name("battery", &temp_mc) ||
		rfx_read_psy_temp_by_name("bms", &temp_mc);

	if (valid) {
		WRITE_ONCE(rfx_therm_zone_name, NULL);
	} else {
		const char *zone = READ_ONCE(rfx_therm_zone_name);

		if (zone) {
			valid = rfx_read_zone_temp(zone, &temp_mc);
			if (!valid)
				WRITE_ONCE(rfx_therm_zone_name, NULL);
		}
		if (!valid) {
			int i;

			for (i = 0; i < (int)ARRAY_SIZE(rfx_therm_zone_candidates); i++) {
				if (rfx_read_zone_temp(rfx_therm_zone_candidates[i],
						       &temp_mc)) {
					WRITE_ONCE(rfx_therm_zone_name,
						   rfx_therm_zone_candidates[i]);
					valid = true;
					break;
				}
			}
		}
	}

	atomic_set(&rfx_charging,
		   power_supply_is_system_supplied() > 0 ? 1 : 0);

	if (valid) {
		int prev = rfx_prev_temp_mc;
		int rise_trim = atomic_read(&rfx_temp_rise_trim);
		int int_q8 = atomic_read(&rfx_therm_int_q8);
		int int_max = RFX_G_TEMP_INT_MAX_PCT << 8;

		atomic_set(&rfx_dev_temp_mc, temp_mc);
		eff_mc = rfx_effective_temp_mc();

		if (prev > 0 && eff_mc >= RFX_G_TEMP_PREBRAKE_MC &&
		    temp_mc - prev >= RFX_G_TEMP_RISE_FAST_MC)
			rise_trim = min(rise_trim + 2, 6);
		else if (rise_trim > 0 && (prev <= 0 || temp_mc <= prev))
			rise_trim = max(rise_trim - 1, 0);

		if (eff_mc >= RFX_G_TEMP_CEIL_MC)
			int_q8 += 256;
		else if (eff_mc >= RFX_G_TEMP_TARGET_MC)
			int_q8 += 96;
		else if (eff_mc <= 41500)
			int_q8 -= 256;
		else if (eff_mc <= RFX_G_TEMP_SOFT_MC)
			int_q8 -= 64;

		rfx_prev_temp_mc = temp_mc;
		atomic_set(&rfx_temp_rise_trim, rise_trim);
		atomic_set(&rfx_therm_int_q8, clamp(int_q8, 0, int_max));
	} else {
		rfx_prev_temp_mc = 0;
		atomic_set(&rfx_temp_rise_trim, 0);
		atomic_set(&rfx_therm_int_q8, 0);
		atomic_set(&rfx_dev_temp_mc, 0);
	}

	if (!rfx_gaming_enabled() && eff_mc < RFX_G_TEMP_PREBRAKE_MC) {
		u64 ts = (u64)atomic64_read(&rfx_input_ts);
		s64 idle_ns = ts ? (s64)(sched_clock() - ts) : (s64)(6000ULL * NSEC_PER_MSEC);

		poll_ms = (ts && idle_ns >= 0 && (u64)idle_ns < 5000ULL * NSEC_PER_MSEC) ?
			  RFX_D_THERM_POLL_MS : RFX_D_THERM_IDLE_POLL_MS;
	}

	if (atomic_read(&rfx_active_policies) > 0)
		schedule_delayed_work(&rfx_therm_work,
				      msecs_to_jiffies(poll_ms));
}

static void rfx_therm_monitor_start(void)
{
	if (!atomic_read(&rfx_active_policies))
		return;
	mod_delayed_work(system_wq, &rfx_therm_work, 0);
}

static void rfx_therm_monitor_stop(void)
{
	cancel_delayed_work_sync(&rfx_therm_work);
	rfx_prev_temp_mc = 0;
	WRITE_ONCE(rfx_therm_zone_name, NULL);
	atomic_set(&rfx_temp_rise_trim, 0);
	atomic_set(&rfx_therm_int_q8, 0);
	atomic_set(&rfx_dev_temp_mc, 0);
	atomic_set(&rfx_charging, 0);
}

/* Piecewise-linear thermal pressure (0..100%) across PREBRAKE..MAX */
static unsigned int rfx_temp_pressure_pct(int temp_mc)
{
	if (temp_mc <= RFX_G_TEMP_PREBRAKE_MC)
		return 0;
	if (temp_mc <= RFX_G_TEMP_SOFT_MC)
		return (unsigned int)((temp_mc - RFX_G_TEMP_PREBRAKE_MC) * 35 /
				      (RFX_G_TEMP_SOFT_MC - RFX_G_TEMP_PREBRAKE_MC));
	if (temp_mc <= RFX_G_TEMP_TARGET_MC)
		return 35U + (unsigned int)((temp_mc - RFX_G_TEMP_SOFT_MC) * 35 /
					    (RFX_G_TEMP_TARGET_MC - RFX_G_TEMP_SOFT_MC));
	if (temp_mc <= RFX_G_TEMP_CEIL_MC)
		return 70U + (unsigned int)((temp_mc - RFX_G_TEMP_TARGET_MC) * 20 /
					    (RFX_G_TEMP_CEIL_MC - RFX_G_TEMP_TARGET_MC));
	if (temp_mc < RFX_G_TEMP_MAX_MC)
		return 90U + (unsigned int)((temp_mc - RFX_G_TEMP_CEIL_MC) * 10 /
					    (RFX_G_TEMP_MAX_MC - RFX_G_TEMP_CEIL_MC));
	return 100U;
}

struct rfx_tunables {
	struct gov_attr_set attr_set;
	unsigned int rate_limit_us;
	unsigned int up_rate_limit_us;
	unsigned int down_rate_limit_us;
};

struct rfx_policy {
	struct cpufreq_policy *policy;
	struct rfx_tunables *tunables;
	struct list_head tunables_hook;
	struct list_head gov_node;

	raw_spinlock_t update_lock;

	u64 last_upfreq_time;
	u64 last_downfreq_time;
	u64 last_eval_time;
	s64 freq_update_delay_ns;
	s64 up_rate_delay_ns;
	s64 down_rate_delay_ns;

	unsigned int next_freq;
	unsigned int cached_raw_freq;
	unsigned int pending_raw_freq;
	unsigned int max_seen;
	unsigned int last_fceil;
	unsigned int last_eff_cap;

	struct irq_work irq_work;
	struct kthread_work work;
	struct mutex work_lock;
	struct kthread_worker worker;
	struct task_struct *thread;
	bool work_in_progress;

	bool limits_changed;
	bool need_freq_update;

	bool is_prime;
	bool is_little;
	bool gaming_attr;

	/* Warmup ramp tracking */
	unsigned int warmup_ramp_pct;
	u64 warmup_ramp_last_ns;
	u64 gaming_warmup_end_ns;
	u64 gaming_warmup_start_ns;
	bool gaming_warmup_pending;
	bool warmup_pending_entry;
	bool gaming_warmup_entry;
	u64 quiet_since_ns;

	/* Policy-wide smoothed utilization */
	unsigned long filt_util;
	u64 last_ema_ns;

	/* Gaming state flags */
	bool floor_gated;
	u64 gate_low_since_ns;
	u64 gate_exit_since_ns;
	unsigned int sat_consecutive;
	bool thermal_cooling;
	bool risk_high;
	u64 warmup_low_demand_since_ns;
	u64 descend_hold_end_ns;
	u64 spike_boost_end_ns;
	unsigned int prev_demand_pct;
	u64 hispeed_hold_end_ns;
	u64 lock_hold_end_ns;
	s64 min_sample_ns;

	/* Daily state flags */
	bool little_cap_lifted;
	u64 little_floor_end_ns;
	unsigned int little_prev_demand;
	bool big_cap_lifted;
	unsigned int big_unpark_count;
	bool parked;
	bool dormant;
	unsigned int park_enter_count;
	u64 park_since_ns;

	/* Ceiling filter & thermal accumulator */
	unsigned int ceil_rise_pct;
	u64 ceil_rise_ref_ns;
	u64 ceil_fall_ns;
	u64 thermal_energy_acc;
	u64 last_acc_time;

	/* Deep quiescent state */
	bool quiescent;
	u64 quiescent_since_ns;

	/* Diagnostic fields */
	unsigned int dbg_demand_pct;
	unsigned int dbg_fceil_pct;
};

struct rfx_cpu {
	struct update_util_data update_util;
	struct rfx_policy *rfx_policy;
	unsigned int cpu;

	bool iowait_boost_pending;
	unsigned int iowait_boost;
	u64 last_update;

	unsigned long util;
	unsigned long bwmin;
#ifdef CONFIG_NO_HZ_COMMON
	unsigned long saved_idle_calls;
	bool idle_calls_valid;
#endif
};

static DEFINE_PER_CPU(struct rfx_cpu, rfx_cpu);

static inline struct rfx_tunables *to_rfx_tunables(struct gov_attr_set *attr_set)
{
	return container_of(attr_set, struct rfx_tunables, attr_set);
}

static inline struct gov_attr_set *rfx_to_gov_attr_set(struct kobject *kobj)
{
	return container_of(kobj, struct gov_attr_set, kobj);
}

/* Topology and thermal headroom tracking */

static int rfx_ntiers(unsigned long *out_min, unsigned long *out_max)
{
	unsigned long caps[4];
	unsigned long min_c = ULONG_MAX, max_c = 0;
	int n = 0, cpu, i;

	for_each_possible_cpu(cpu) {
		unsigned long c = arch_scale_cpu_capacity(cpu);

		if (c < min_c)
			min_c = c;
		if (c > max_c)
			max_c = c;

		for (i = 0; i < n; i++) {
			if (caps[i] == c)
				break;
		}
		if (i == n && n < (int)ARRAY_SIZE(caps))
			caps[n++] = c;
	}

	*out_min = min_c;
	*out_max = max_c;
	return n;
}

static inline bool rfx_cap_is_little(unsigned long cap)
{
	unsigned long min_c, max_c;

	if (rfx_ntiers(&min_c, &max_c) < 2)
		return false;
	if (min_c >= RFX_LITTLE_CAP_THRESHOLD &&
	    min_c * 100 > max_c * 75)
		return false;
	return cap == min_c;
}

static inline bool rfx_cap_is_prime(unsigned long cap)
{
	unsigned long min_c, max_c;

	if (rfx_ntiers(&min_c, &max_c) < 3)
		return false;
	return cap == max_c;
}

static inline unsigned int rfx_pct(unsigned int fmax, unsigned int pct)
{
	return (unsigned int)((u64)fmax * pct / 100);
}

static inline u64 rfx_elapsed(u64 time, u64 stamp)
{
	s64 delta = (s64)(time - stamp);

	return delta > 0 ? (u64)delta : 0;
}

/* Compute available headroom (%) under thermal pressure and policy->max */
static unsigned int rfx_thermal_headroom_pct(struct rfx_policy *p,
					     unsigned long max_cap,
					     unsigned int *baseline,
					     bool gaming)
{
	struct cpufreq_policy *pol = p->policy;
	unsigned int press_pct = 100, clamp_pct = 100;
	unsigned int pmax = READ_ONCE(pol->max);
	unsigned long press;

	if (pmax > p->max_seen)
		p->max_seen = pmax;
	*baseline = pol->cpuinfo.max_freq ? pol->cpuinfo.max_freq :
		    (p->max_seen ? p->max_seen : pmax);

	/*
	 * In gaming_mode=1, let hardware LMh/DCVS regulate transient die
	 * current/thermal limits directly without Vorpal lowering its own
	 * requested OPP and slowing recovery. Only honor policy->max and
	 * Vorpal's closed-loop battery thermal cap (eff_cap).
	 */
	press = gaming ? 0 : arch_scale_thermal_pressure(cpumask_first(pol->related_cpus));
	if (max_cap && press) {
		if (press >= max_cap) {
			press_pct = 0;
		} else {
			/*
			 * Express thermal pressure relative to *baseline without
			 * double-penalizing when p->max_seen was captured below
			 * cpuinfo.max_freq.
			 */
			unsigned long hw_max = pol->cpuinfo.max_freq ?
					       pol->cpuinfo.max_freq : *baseline;
			unsigned int f_press = (unsigned int)(((u64)hw_max *
						(max_cap - press)) / max_cap);

			if (*baseline > f_press)
				press_pct = (unsigned int)(((u64)f_press * 100 +
							    *baseline - 1) / *baseline);
		}
	}

	if (pmax && pmax < *baseline)
		clamp_pct = (unsigned int)(((u64)pmax * 100 + *baseline - 1) /
					   *baseline);

	return min(press_pct, clamp_pct);
}

/* Paced rise filter for thermal recovery and dwell-filtered shallow falls */
static unsigned int rfx_ceil_rise_filter(struct rfx_policy *p,
					 unsigned int pct, u64 time)
{
	u64 budget;

	if (pct <= p->ceil_rise_pct) {
		if (pct == p->ceil_rise_pct) {
			p->ceil_fall_ns = 0;
			return pct;
		}
		if (p->ceil_rise_pct - pct >= RFX_CEIL_FALL_BYPASS_PCT) {
			p->ceil_rise_pct = pct;
			p->ceil_rise_ref_ns = time;
			p->ceil_fall_ns = 0;
			return pct;
		}
		if (!p->ceil_fall_ns)
			p->ceil_fall_ns = time;
		if (rfx_elapsed(time, p->ceil_fall_ns) < RFX_CEIL_FALL_DWELL_NS)
			return p->ceil_rise_pct;
		p->ceil_rise_pct = pct;
		p->ceil_rise_ref_ns = time;
		p->ceil_fall_ns = 0;
		return pct;
	}

	p->ceil_fall_ns = 0;

	budget = rfx_elapsed(time, p->ceil_rise_ref_ns) / (2 * NSEC_PER_MSEC);
	if (!budget)
		return p->ceil_rise_pct;
	budget *= RFX_CEIL_RISE_PCT_PER_2MS;

	if (budget >= pct - p->ceil_rise_pct) {
		p->ceil_rise_pct = pct;
		p->ceil_rise_ref_ns = time;
	} else {
		p->ceil_rise_pct += budget;
		p->ceil_rise_ref_ns += (budget / RFX_CEIL_RISE_PCT_PER_2MS) *
				       (2 * NSEC_PER_MSEC);
	}
	return p->ceil_rise_pct;
}

/* Directional EMA: instant rise, time-normalized decay */
static unsigned long rfx_ema(unsigned long old, unsigned long val, u64 time,
			     u64 *last_ns, bool gaming)
{
	u64 delta_ns, idle_reset_ns;
	unsigned long diff;
	unsigned int steps, max_steps, div;

	if (!old || val >= old) {
		*last_ns = time;
		return val;
	}

	if (unlikely(!*last_ns))
		*last_ns = time - RFX_EMA_DECAY_PERIOD_NS;
	delta_ns = rfx_elapsed(time, *last_ns);

	/* Keep constant 50ms/20ms idle reset regardless of temp */
	idle_reset_ns = (gaming ? 50 : 20) * NSEC_PER_MSEC;
	if (delta_ns >= idle_reset_ns) {
		*last_ns = time;
		return val;
	}

	max_steps = gaming ? RFX_EMA_MAX_STEPS : 64;
	steps = (unsigned int)min_t(u64, delta_ns / RFX_EMA_DECAY_PERIOD_NS,
				    max_steps);
	if (!steps)
		return old;

	if (steps < max_steps)
		*last_ns += (u64)steps * RFX_EMA_DECAY_PERIOD_NS;
	else
		*last_ns = time;

	div = gaming ? RFX_EMA_GAMING_DIVISOR : RFX_EMA_DAILY_DIVISOR;

	while (steps--) {
		diff = old - val;
		if (!diff)
			break;
		old -= max_t(unsigned long, diff / div, 1);
	}

	return max(old, val);
}

static unsigned long rfx_apply_headroom(unsigned long util, unsigned long max_cap,
					bool gaming, bool little)
{
	unsigned int upct, gate;

	if (!max_cap || util >= max_cap)
		return max_cap;

	upct = (unsigned int)(util * 100 / max_cap);

	if (gaming) {
		unsigned long boosted;
		unsigned int hr_pct = RFX_HEADROOM_GAMING;
		unsigned int temp_p;
		int temp_mc = rfx_effective_temp_mc();

		if (upct >= RFX_SAT_TO_MAX_GAMING_PCT)
			return max_cap;

		if (upct <= RFX_HEADROOM_GAMING_GATE)
			return util;

		temp_p = rfx_temp_pressure_pct(temp_mc);
		if (temp_p > 50U)
			hr_pct -= (RFX_HEADROOM_GAMING - 22U) * (temp_p - 50U) / 50U;

		if (upct < RFX_HEADROOM_GAMING_GATE + 8)
			hr_pct = hr_pct * (upct - RFX_HEADROOM_GAMING_GATE) / 8;

		boosted = util + util * hr_pct / 100;

		return min(boosted, max_cap);
	}

	if (upct >= RFX_SAT_TO_MAX_DAILY_PCT)
		return max_cap;

	gate = little ? RFX_HEADROOM_DAILY_GATE_LITTLE : RFX_HEADROOM_DAILY_GATE_BIG;
	if (upct <= gate)
		return util;

	return min(util + (unsigned long)(((u64)max_cap * RFX_HEADROOM_DAILY_HIGH *
					  (upct - gate) + (((100 - gate) * 100) / 2)) /
					  ((100 - gate) * 100)),
		   max_cap);
}

static inline bool rfx_ts_active(atomic64_t *stamp, u64 time, unsigned int window_ms)
{
	u64 ts = (u64)atomic64_read(stamp);

	return ts && rfx_elapsed(time, ts) < (u64)window_ms * NSEC_PER_MSEC;
}

static inline bool rfx_is_touch_active(u64 time, unsigned int window_ms)
{
	return rfx_ts_active(&rfx_input_ts, time, window_ms);
}

static inline bool rfx_is_tap_active(u64 time, unsigned int window_ms)
{
	return rfx_ts_active(&rfx_tap_ts, time, window_ms);
}

#ifdef CONFIG_NO_HZ_COMMON
static bool rfx_cpu_is_busy(struct rfx_cpu *rfx_c)
{
	unsigned long idle_calls = tick_nohz_get_idle_calls_cpu(rfx_c->cpu);
	bool busy;

	if (!rfx_c->idle_calls_valid) {
		rfx_c->saved_idle_calls = idle_calls;
		rfx_c->idle_calls_valid = true;
		return false;
	}

	busy = (idle_calls == rfx_c->saved_idle_calls);
	rfx_c->saved_idle_calls = idle_calls;
	return busy;
}
#else
static inline bool rfx_cpu_is_busy(struct rfx_cpu *rfx_c)
{
	return false;
}
#endif /* CONFIG_NO_HZ_COMMON */

/* Frequency target decision logic */

static void rfx_warmup_rearm_quiet(struct rfx_policy *p, unsigned int demand_pct,
				   u64 time)
{
	if (demand_pct >= RFX_GAMING_WARMUP_TRIGGER_PCT) {
		p->quiet_since_ns = 0;
		return;
	}

	if (!p->quiet_since_ns)
		p->quiet_since_ns = time;
	else if (!p->gaming_warmup_pending &&
		 rfx_elapsed(time, p->quiet_since_ns) >= RFX_GAMING_REARM_QUIET_NS) {
		p->gaming_warmup_pending = true;
		p->warmup_pending_entry = false;
	}
}

static void rfx_warmup_arm(struct rfx_policy *p, unsigned int demand_pct,
			   u64 time)
{
	if (!p->gaming_warmup_pending || p->thermal_cooling ||
	    demand_pct < RFX_GAMING_WARMUP_TRIGGER_PCT)
		return;

	p->gaming_warmup_pending = false;
	p->quiet_since_ns = 0;
	p->sat_consecutive = 0;
	p->gaming_warmup_entry = p->warmup_pending_entry;
	p->gaming_warmup_start_ns = time;
	p->gaming_warmup_end_ns = time + RFX_GAMING_WARMUP_NS;
}

static void rfx_risk_rearm(struct rfx_policy *p, unsigned int demand_pct,
			   unsigned int warmup_fl, u64 time)
{
	if (demand_pct < RFX_G_RISK_ARM_PCT) {
		if (demand_pct <= RFX_G_RISK_CLEAR_PCT ||
		    time >= p->gaming_warmup_end_ns)
			p->risk_high = false;
		return;
	}

	if (p->risk_high || p->next_freq >= warmup_fl)
		return;

	p->risk_high = true;
	p->sat_consecutive = 0;
	if (time >= p->gaming_warmup_end_ns)
		p->gaming_warmup_entry = false;
	if (time + RFX_G_RISK_BOOST_NS > p->gaming_warmup_end_ns)
		p->gaming_warmup_end_ns = time + RFX_G_RISK_BOOST_NS;
}

/* Holds frequency across momentary inter-frame valleys */
static bool rfx_descend_hold(struct rfx_policy *p, unsigned int demand_pct,
			     bool render_band, bool cooling, u64 time)
{
	int drop = (int)p->prev_demand_pct - (int)demand_pct;

	if (render_band && !cooling &&
	    p->prev_demand_pct >= RFX_G_DESCEND_FROM_PCT &&
	    drop >= RFX_G_DESCEND_DROP_PCT)
		p->descend_hold_end_ns = time + RFX_G_DESCEND_HOLD_NS;
	p->prev_demand_pct = demand_pct;

	return render_band && !cooling && time < p->descend_hold_end_ns;
}

static bool rfx_spike_boost(struct rfx_policy *p, unsigned int prev_raw,
			    unsigned int raw_demand_pct, bool active, u64 time)
{
	if (active && raw_demand_pct >= RFX_G_SPIKE_MIN_PCT &&
	    (int)raw_demand_pct - (int)prev_raw >= RFX_G_SPIKE_JUMP_PCT)
		p->spike_boost_end_ns = time + RFX_G_SPIKE_HOLD_NS;

	return active && p->spike_boost_end_ns && time < p->spike_boost_end_ns;
}

static unsigned int rfx_update_warmup_ramp(struct rfx_policy *p, bool active, u64 time)
{
	u64 delta_ns, ramp_ns;
	unsigned int step;

	if (active) {
		p->warmup_ramp_pct = 100;
		p->warmup_ramp_last_ns = time;
		return 100;
	}

	if (p->warmup_ramp_pct == 0)
		return 0;

	ramp_ns = (u64)(p->gaming_warmup_entry ? RFX_WARMUP_RAMP_DOWN_MS :
						 RFX_WARMUP_REARM_RAMP_DOWN_MS) *
		  NSEC_PER_MSEC;

	if (!p->warmup_ramp_last_ns)
		p->warmup_ramp_last_ns = time;
	delta_ns = rfx_elapsed(time, p->warmup_ramp_last_ns);

	step = (unsigned int)min_t(u64, (delta_ns * 100) / ramp_ns, 100);
	if (step > 0) {
		u64 consumed_ns = (u64)step * ramp_ns / 100;

		p->warmup_ramp_last_ns += consumed_ns;
		p->warmup_ramp_pct -= min(p->warmup_ramp_pct, step);
	}

	return p->warmup_ramp_pct;
}

static unsigned int rfx_cool_depth(unsigned int fceil_pct)
{
	if (fceil_pct <= RFX_G_COOL_DEEP_PCT)
		return 100;
	if (fceil_pct >= RFX_G_COOL_EXIT_PCT)
		return 0;
	return (RFX_G_COOL_EXIT_PCT - fceil_pct) * 100 /
	       (RFX_G_COOL_EXIT_PCT - RFX_G_COOL_DEEP_PCT);
}

static unsigned int rfx_effective_cap(struct rfx_policy *p, unsigned int fmax,
				      unsigned int fceil, unsigned int depth)
{
	int temp_mc = rfx_effective_temp_mc();
	unsigned int temp_p = min(rfx_temp_pressure_pct(temp_mc) +
				  (unsigned int)atomic_read(&rfx_temp_rise_trim),
				  100U);
	unsigned int acc_p = (temp_mc > 0 && temp_mc < RFX_G_TEMP_PREBRAKE_MC) ?
		0U : (unsigned int)min_t(u64,
		(p->thermal_energy_acc * 12ULL) / RFX_G_THERMAL_ACC_MAX, 12ULL);
	unsigned int therm_p = max(temp_p, acc_p);
	unsigned int int_pct = (unsigned int)(atomic_read(&rfx_therm_int_q8) >> 8);

	if (p->is_little) {
		unsigned int trim = min(12U * therm_p / 100U + (int_pct * 3U / 4U), 18U);
		unsigned int pct = RFX_G_LITTLE_CAP_PCT - trim;

		return min(fceil, rfx_pct(fmax, pct));
	} else if (p->is_prime) {
		unsigned int trim = min(18U * therm_p / 100U + int_pct, 24U);
		unsigned int pct = RFX_G_PRIME_CAP_PCT - trim;
		unsigned int pcap = min(fceil, rfx_pct(fmax, pct));

		if (depth) {
			unsigned int p_walk = fmax -
				(fmax - rfx_pct(fmax, RFX_G_COOL_PRIME_CAP_PCT)) * depth / 100;

			pcap = min(pcap, min(fceil, p_walk));
		}
		return pcap;
	} else {
		unsigned int trim = min(14U * therm_p / 100U + int_pct, 20U);
		unsigned int pct = RFX_G_BIG_CAP_PCT - trim;

		return min(fceil, rfx_pct(fmax, pct));
	}
}

static unsigned int rfx_target_freq(struct rfx_policy *p, unsigned long util,
				    unsigned long raw_max_util,
				    unsigned long max_cap, u64 time,
				    bool gaming, unsigned int active_cpus,
				    bool any_busy)
{
	struct cpufreq_policy *pol = p->policy;
	unsigned int fmin = max(pol->cpuinfo.min_freq, READ_ONCE(pol->min));
	bool little = p->is_little;
	bool prime = p->is_prime;
	unsigned int freq;
	unsigned long raw_util = util;
	unsigned int fmax, fceil, fceil_pct;
	unsigned int demand_pct, raw_demand_pct, filt_fceil_pct;

	if (unlikely(!pol->cpuinfo.max_freq || !max_cap))
		return pol->cur;

	fceil_pct = rfx_thermal_headroom_pct(p, max_cap, &fmax, gaming);
	if (unlikely(!fmax))
		return pol->cur;
	if (fmin > fmax)
		fmin = fmax;

	demand_pct = (unsigned int)(raw_util * 100 / max_cap);
	raw_demand_pct = (unsigned int)(raw_max_util * 100 / max_cap);
	p->dbg_demand_pct = demand_pct;

	filt_fceil_pct = rfx_ceil_rise_filter(p, fceil_pct, time);
	fceil = rfx_pct(fmax, filt_fceil_pct);
	fceil = clamp(fceil, fmin, fmax);
	p->last_fceil = fceil;
	p->dbg_fceil_pct = fceil_pct;

	util = rfx_apply_headroom(util, max_cap, gaming, little);
	freq = (unsigned int)((u64)pol->cpuinfo.max_freq * util / max_cap);
	freq = clamp(freq, fmin, fceil);

	if (gaming) {
		bool warmup_active;
		unsigned int warmup_ramp_pct;
		unsigned int fl, warmup_fl, eff_cap;
		unsigned int depth;
		u64 down_step;
		bool hold, spike_active;
		unsigned int prev_raw;
		bool finger_active = atomic_read(&rfx_finger_down) > 0 &&
				     demand_pct >= 18;
		bool touch_active = rfx_is_touch_active(time, RFX_G_TOUCH_MS_DEFAULT) ||
				    finger_active;
		bool tap_active = rfx_is_tap_active(time, 55);

		/* OPP- and concurrency-weighted leaky-bucket thermal energy accumulator */
		{
			u64 delta_ms = p->last_acc_time ?
				(rfx_elapsed(time, p->last_acc_time) / NSEC_PER_MSEC) : 0;
			unsigned int opp_pct = (fmax && p->next_freq) ?
				(unsigned int)((u64)p->next_freq * 100 / fmax) :
				demand_pct;
			unsigned int heat_load = max(demand_pct, opp_pct);

			if (delta_ms > 0 && delta_ms < 5000) {
				p->last_acc_time += (u64)delta_ms * NSEC_PER_MSEC;
				if (heat_load >= RFX_G_THERMAL_ACCUM_PCT) {
					unsigned int conc_mul = 2U;
					unsigned int shift =
						(fceil_pct >= 95 && opp_pct < 74U) ? 2U : 1U;

					if (active_cpus >= 2)
						conc_mul += min(active_cpus - 1U, 2U);
					p->thermal_energy_acc +=
						((u64)(heat_load -
						       RFX_G_THERMAL_ACCUM_PCT + 1) *
						 delta_ms * conc_mul) >> shift;
				} else {
					u64 leak = (u64)(RFX_G_THERMAL_ACCUM_PCT - heat_load) *
						   delta_ms * (p->floor_gated ? 2U : 1U);

					if (p->thermal_energy_acc > leak)
						p->thermal_energy_acc -= leak;
					else
						p->thermal_energy_acc = 0;
				}
				if (p->thermal_energy_acc > RFX_G_THERMAL_ACC_MAX)
					p->thermal_energy_acc = RFX_G_THERMAL_ACC_MAX;
			} else if (!p->last_acc_time || delta_ms >= 5000) {
				p->last_acc_time = time;
				p->thermal_energy_acc = 0;
			}
		}

		{
			int temp_mc = rfx_effective_temp_mc();
			bool enter_cool = (filt_fceil_pct < RFX_G_COOL_ENTER_PCT) ||
					  (temp_mc >= RFX_G_TEMP_COOL_ENTER_MC);
			bool exit_cool = (filt_fceil_pct >= RFX_G_COOL_EXIT_PCT) &&
					 (temp_mc <= RFX_G_TEMP_COOL_EXIT_MC);

			if (enter_cool && !p->thermal_cooling) {
				p->thermal_cooling = true;
			} else if (exit_cool && p->thermal_cooling) {
				p->thermal_cooling = false;
				p->descend_hold_end_ns = time + RFX_G_DESCEND_HOLD_NS;
			}
		}

		rfx_warmup_rearm_quiet(p, demand_pct, time);
		rfx_warmup_arm(p, demand_pct, time);
		if (!little)
			rfx_risk_rearm(p, demand_pct,
				       rfx_pct(fmax, RFX_G_WARMUP_FLOOR_PCT),
				       time);

		prev_raw = p->prev_demand_pct;
		hold = rfx_descend_hold(p, raw_demand_pct, !little,
					false, time);
		spike_active = rfx_spike_boost(p, prev_raw, raw_demand_pct,
					       !little, time);

		warmup_active = !little && p->gaming_warmup_end_ns &&
				time < p->gaming_warmup_end_ns;

		if (warmup_active) {
			if (demand_pct >= RFX_GAMING_WARMUP_HARD_CANCEL_PCT) {
				if (++p->sat_consecutive >=
				    RFX_GAMING_WARMUP_HARD_CANCEL_EVALS)
					p->gaming_warmup_end_ns = time;
			} else {
				p->sat_consecutive = 0;
			}

			if (demand_pct >= RFX_GAMING_WARMUP_EXTEND_PCT &&
			    !p->thermal_cooling &&
			    p->sat_consecutive < RFX_GAMING_WARMUP_HARD_CANCEL_EVALS) {
				u64 cap = p->gaming_warmup_start_ns +
					  RFX_GAMING_WARMUP_MAX_NS;
				u64 ext = time + RFX_EMA_DECAY_PERIOD_NS * 4;

				if (ext > cap)
					ext = cap;
				if (ext > p->gaming_warmup_end_ns)
					p->gaming_warmup_end_ns = ext;
				p->warmup_low_demand_since_ns = 0;
			} else if (!p->gaming_warmup_entry &&
				   demand_pct < RFX_GAMING_WARMUP_RELEASE_PCT) {
				if (!p->warmup_low_demand_since_ns)
					p->warmup_low_demand_since_ns = time;
				else if (rfx_elapsed(time,
						p->warmup_low_demand_since_ns) >=
					 RFX_GAMING_WARMUP_RELEASE_NS)
					p->gaming_warmup_end_ns = time;
			} else {
				p->warmup_low_demand_since_ns = 0;
			}
			warmup_active = time < p->gaming_warmup_end_ns;
		}

		if (prime)
			fl = rfx_pct(fmax, RFX_G_PRIME_FLOOR_PCT);
		else if (!little)
			fl = rfx_pct(fmax, RFX_G_BIG_FLOOR_PCT);
		else
			fl = rfx_pct(fmax, RFX_G_LITTLE_FLOOR_PCT);

		warmup_fl = (!little && (!prime || demand_pct >= 35)) ?
				rfx_pct(fmax, RFX_G_WARMUP_FLOOR_PCT) : fl;

		depth = rfx_cool_depth(filt_fceil_pct);
		{
			int temp_mc = rfx_effective_temp_mc();
			unsigned int temp_p = rfx_temp_pressure_pct(temp_mc);

			if (temp_mc >= RFX_G_TEMP_COOL_EXIT_MC) {
				unsigned int tdepth = (temp_mc >= RFX_G_TEMP_CEIL_MC) ? 100U :
					(unsigned int)((temp_mc - RFX_G_TEMP_COOL_EXIT_MC) * 100 /
						       (RFX_G_TEMP_CEIL_MC - RFX_G_TEMP_COOL_EXIT_MC));

				if (tdepth > depth)
					depth = tdepth;
			}

			/* Smoothly relax floors toward 28-38% above pre-brake */
			if (p->thermal_cooling || temp_p > 0) {
				unsigned int relax = p->thermal_cooling ?
					max(depth, temp_p) : temp_p;
				unsigned int steady_pct = prime ? 32U :
					(little ? 28U : RFX_G_COOL_STEADY_FLOOR_PCT);
				unsigned int steady = rfx_pct(fmax, steady_pct);

				if (fl > steady)
					fl -= (fl - steady) * relax / 100;
				if (warmup_fl > steady)
					warmup_fl -= (warmup_fl - steady) * relax / 100;
			}
		}

		eff_cap = rfx_effective_cap(p, fmax, fceil, depth);
		/* Quantize downward to OPP so resolve_freq cannot round > eff_cap */
		if (pol->freq_table && eff_cap < fceil) {
			int idx = cpufreq_frequency_table_target(pol, eff_cap,
								 CPUFREQ_RELATION_H);

			if (idx >= 0) {
				unsigned int qcap = pol->freq_table[idx].frequency;

				if (qcap >= fmin && qcap <= eff_cap)
					eff_cap = qcap;
			}
		}
		p->last_eff_cap = eff_cap;

		/*
		 * Gaming performance lock: when a cluster is genuinely active
		 * (>= 20% demand, or touch on non-Prime clusters), hold it
		 * flat at eff_cap instead of wobbling with per-frame PELT
		 * valleys or crawling up on benchmark bursts. Idle clusters
		 * still drop cleanly to floors to save heat.
		 */
		if (raw_demand_pct >= RFX_G_LOCK_DEMAND_PCT ||
		    demand_pct >= RFX_G_LOCK_DEMAND_PCT ||
		    (!prime && touch_active))
			p->lock_hold_end_ns = time + RFX_G_LOCK_HOLD_NS;
		if (p->lock_hold_end_ns && time < p->lock_hold_end_ns) {
			freq = eff_cap;
			goto resolve_freq;
		}

		if (warmup_fl > eff_cap)
			warmup_fl = eff_cap;
		if (fl > eff_cap)
			fl = eff_cap;
		if (freq > eff_cap)
			freq = eff_cap;

		if (hold && freq < p->next_freq)
			freq = min(p->next_freq, eff_cap);

		warmup_ramp_pct = rfx_update_warmup_ramp(p, warmup_active, time);

		if (touch_active) {
			p->gate_low_since_ns = 0;
			p->floor_gated = false;
			p->gate_exit_since_ns = 0;
		} else if (demand_pct < RFX_G_FLOOR_GATE_PCT) {
			if (!p->gate_low_since_ns)
				p->gate_low_since_ns = time;
			else if (rfx_elapsed(time, p->gate_low_since_ns) >=
				 (u64)RFX_G_GATE_DWELL_MS * NSEC_PER_MSEC)
				p->floor_gated = true;
		} else {
			p->gate_low_since_ns = 0;
			if (demand_pct >= RFX_G_FLOOR_GATE_EXIT_PCT) {
				p->floor_gated = false;
				p->gate_exit_since_ns = 0;
			} else {
				if (!p->gate_exit_since_ns)
					p->gate_exit_since_ns = time;
				else if (rfx_elapsed(time, p->gate_exit_since_ns) >=
					 (u64)RFX_G_GATE_EXIT_DWELL_MS * NSEC_PER_MSEC)
					p->floor_gated = false;
			}
		}

		if (p->floor_gated)
			fl = min(rfx_pct(fmax, RFX_G_IDLE_FLOOR_PCT), eff_cap);
		else if (warmup_ramp_pct > 0 && warmup_fl > fl)
			fl = fl + (warmup_fl - fl) * warmup_ramp_pct / 100;

		if (fl > eff_cap)
			fl = eff_cap;

		if (freq < fl)
			freq = fl;

		/*
		 * F1 hispeed + F2 adaptive touch/tap boost (Big & Prime):
		 * Continuously interpolate floors across thermal pressure (0..100%)
		 * instead of hard-stepping at thermal_cooling so 120fps pacing
		 * never sees a sudden floor cliff around 42C.
		 */
		{
			unsigned int boost_fl = 0;
			unsigned int temp_p = rfx_temp_pressure_pct(rfx_effective_temp_mc());
			unsigned int cool_p = max(depth, temp_p);
			bool combat_touch = tap_active || demand_pct >= 35;

			if (little && touch_active) {
				unsigned int base_pct = combat_touch ?
					RFX_G_LITTLE_TOUCH_PCT_DEFAULT :
					RFX_G_LITTLE_DRAG_PCT_DEFAULT;
				unsigned int l_pct = base_pct;

				if (base_pct > RFX_G_LITTLE_COOL_PCT_DEFAULT)
					l_pct -= (base_pct - RFX_G_LITTLE_COOL_PCT_DEFAULT) *
						 cool_p / 100U;
				boost_fl = rfx_pct(fmax, l_pct);
			} else if (!little) {
				if (RFX_G_HISPEED_PCT_DEFAULT) {
					if (demand_pct >= RFX_G_GO_HISPEED_PCT_DEFAULT)
						p->hispeed_hold_end_ns = time +
						  (u64)RFX_G_HISPEED_HOLD_US_DEFAULT * NSEC_PER_USEC;
					if (p->hispeed_hold_end_ns &&
					    time < p->hispeed_hold_end_ns) {
						unsigned int hs_pct = RFX_G_HISPEED_PCT_DEFAULT -
							(RFX_G_HISPEED_PCT_DEFAULT - 56U) *
							cool_p / 100U;

						boost_fl = rfx_pct(fmax, hs_pct);
					}
				}
				if (touch_active && (!prime || demand_pct >= 32)) {
					unsigned int base_pct = combat_touch ?
						RFX_G_TOUCH_PCT_DEFAULT :
						RFX_G_TOUCH_DRAG_PCT_DEFAULT;
					unsigned int b_pct = base_pct;

					if (base_pct > RFX_G_TOUCH_COOL_PCT_DEFAULT)
						b_pct -= (base_pct - RFX_G_TOUCH_COOL_PCT_DEFAULT) *
							 cool_p / 100U;
					boost_fl = max(boost_fl, rfx_pct(fmax, b_pct));
				}
				if (spike_active)
					boost_fl = max(boost_fl, warmup_fl);
			}

			if (boost_fl > eff_cap)
				boost_fl = eff_cap;
			if (freq < boost_fl)
				freq = boost_fl;
		}

		/* Never step down while executing core has stayed continuously busy */
		if (any_busy && freq < p->next_freq && p->next_freq <= fceil)
			freq = min(p->next_freq, eff_cap);

		{
			u64 slew_ref_ns = max(p->last_downfreq_time, p->last_upfreq_time);
			u64 down_slew_ns;
			unsigned int raw_target = freq;

			/* Bounded down-slew (capped to 8ms) steps down one OPP at a time */
			down_slew_ns = min_t(u64, rfx_elapsed(time, slew_ref_ns),
					     8 * NSEC_PER_MSEC);

			down_step = (u64)rfx_pct(fceil, RFX_GAMING_DOWN_PCT_PER_2MS) *
				    down_slew_ns / (2 * NSEC_PER_MSEC);
			if (down_step < fceil && p->next_freq > (unsigned int)down_step &&
			    freq < p->next_freq - (unsigned int)down_step)
				freq = p->next_freq - (unsigned int)down_step;

			if (freq > eff_cap)
				freq = (p->next_freq > eff_cap && down_step &&
					p->next_freq > (unsigned int)down_step) ?
					max(p->next_freq - (unsigned int)down_step, eff_cap) :
					eff_cap;

			/* Break coarse-OPP slew deadlocks */
			if (pol->freq_table && freq < p->next_freq &&
			    rfx_elapsed(time, slew_ref_ns) >=
			    ((p->next_freq > eff_cap ? 8 : 24) * NSEC_PER_MSEC)) {
				int cur_idx = cpufreq_frequency_table_target(pol, freq,
									     CPUFREQ_RELATION_L);

				if (cur_idx >= 0 &&
				    pol->freq_table[cur_idx].frequency >= p->next_freq) {
					int step_idx = cpufreq_frequency_table_target(
							pol, p->next_freq - 1,
							CPUFREQ_RELATION_H);

					if (step_idx >= 0 &&
					    pol->freq_table[step_idx].frequency >= fmin &&
					    pol->freq_table[step_idx].frequency < p->next_freq &&
					    min(raw_target, eff_cap) <=
					    pol->freq_table[step_idx].frequency)
						freq = pol->freq_table[step_idx].frequency;
				}
			}
		}
	} else {
		/* Daily profile */
		unsigned int cap;

		p->last_eff_cap = 0;

		if (little) {
			cap = rfx_pct(fmax, RFX_D_LITTLE_CAP_PCT);

			if (demand_pct >= RFX_D_LITTLE_LIFT_PCT)
				p->little_cap_lifted = true;
			else if (demand_pct <= RFX_D_LITTLE_DROP_PCT)
				p->little_cap_lifted = false;

			if (p->little_cap_lifted)
				cap = rfx_pct(fmax, RFX_D_LITTLE_SUSTAINED_CAP_PCT);

			if (p->little_prev_demand < RFX_D_LITTLE_FLOOR_ARM_PCT &&
			    demand_pct >= RFX_D_LITTLE_FLOOR_ARM_PCT)
				p->little_floor_end_ns = time + RFX_D_LITTLE_FLOOR_NS;
			else if (demand_pct < RFX_D_LITTLE_FLOOR_REARM_PCT)
				p->little_floor_end_ns = 0;

			if (p->little_floor_end_ns &&
			    time < p->little_floor_end_ns &&
			    freq < min(rfx_pct(fmax, RFX_D_LITTLE_FLOOR_PCT), fceil))
				freq = min(rfx_pct(fmax, RFX_D_LITTLE_FLOOR_PCT), fceil);

			p->little_prev_demand = demand_pct;
		} else {
			unsigned int lift_pct = prime ? RFX_D_PRIME_LIFT_PCT :
							RFX_D_BIG_LIFT_PCT;
			unsigned int drop_pct = prime ? RFX_D_PRIME_DROP_PCT :
							RFX_D_BIG_DROP_PCT;

			cap = rfx_pct(fmax, prime ? RFX_D_PRIME_CAP_PCT :
						    RFX_D_BIG_CAP_PCT);

			if (demand_pct >= lift_pct)
				p->big_cap_lifted = true;
			else if (demand_pct <= drop_pct)
				p->big_cap_lifted = false;

			if (p->big_cap_lifted)
				cap = rfx_pct(fmax, prime ?
					RFX_D_PRIME_SUSTAINED_CAP_PCT :
					RFX_D_BIG_SUSTAINED_CAP_PCT);
		}

		/* Burst headroom: for high-demand bursts when cool, allow full ceiling to race-to-sleep */
		{
			int temp_mc = rfx_effective_temp_mc();

			if (demand_pct >= 86 && temp_mc < RFX_G_TEMP_PREBRAKE_MC)
				cap = fceil;
			if (temp_mc >= RFX_G_TEMP_PREBRAKE_MC) {
				unsigned int therm_cap = rfx_effective_cap(p, fmax, fceil, 0);

				cap = min(cap, therm_cap);
			}
		}

		cap = min(cap, fceil);
		if (freq > cap)
			freq = cap;
	}

resolve_freq:
	freq = clamp(freq, fmin, fceil);

	if (freq == p->cached_raw_freq && !p->need_freq_update)
		return p->next_freq;

	p->pending_raw_freq = freq;

	if (pol->freq_table && !gaming && RFX_D_ENERGY_AWARE &&
	    freq < p->next_freq &&
	    freq >= rfx_pct(fceil, RFX_D_ENERGY_AWARE_MIN_PCT)) {
		int idx_h = cpufreq_frequency_table_target(pol, freq,
							   CPUFREQ_RELATION_H);
		int idx_l = cpufreq_frequency_table_target(pol, freq,
							   CPUFREQ_RELATION_L);

		if (idx_h >= 0 && idx_l >= 0) {
			unsigned int cand_h = pol->freq_table[idx_h].frequency;
			unsigned int cand_l = pol->freq_table[idx_l].frequency;

			if (cand_h >= fmin && cand_h < cand_l && freq >= cand_h) {
				unsigned int under_pct = (freq - cand_h) * 100 / freq;

				if (under_pct <= 4 &&
				    (cand_l - freq) * 3 >= (cand_l - cand_h))
					return cpufreq_driver_resolve_freq(pol, cand_h);
			}
			return cpufreq_driver_resolve_freq(pol, cand_l);
		}
	}
	return cpufreq_driver_resolve_freq(pol, freq);
}

/* IO-wait boosting */

static bool rfx_iowait_reset(struct rfx_cpu *rfx_c, u64 time, bool set)
{
	u64 delta_ns = rfx_elapsed(time, rfx_c->last_update);
	u64 reset_ns = max_t(u64, TICK_NSEC * 2, 12 * NSEC_PER_MSEC);

	if (delta_ns <= reset_ns)
		return false;

	rfx_c->iowait_boost = set ? IOWAIT_BOOST_MIN : 0;
	WRITE_ONCE(rfx_c->iowait_boost_pending, set);
	return true;
}

static void rfx_iowait_boost(struct rfx_cpu *rfx_c, u64 time, unsigned int flags)
{
	bool set = flags & SCHED_CPUFREQ_IOWAIT;
	unsigned int max_boost = SCHED_CAPACITY_SCALE / 4;

	if (rfx_c->iowait_boost && rfx_iowait_reset(rfx_c, time, set))
		return;

	if (!set || rfx_c->iowait_boost_pending)
		return;
	WRITE_ONCE(rfx_c->iowait_boost_pending, true);

	if (rfx_c->iowait_boost) {
		rfx_c->iowait_boost = min_t(unsigned int,
					    rfx_c->iowait_boost << 1,
					    max_boost);
		return;
	}
	rfx_c->iowait_boost = IOWAIT_BOOST_MIN;
}

static unsigned long rfx_iowait_apply(struct rfx_cpu *rfx_c, u64 time,
				      unsigned long max_cap)
{
	unsigned long boost;

	if (likely(!rfx_c->iowait_boost))
		return 0;
	if (rfx_iowait_reset(rfx_c, time, false))
		return 0;
	if (!rfx_c->iowait_boost_pending) {
		rfx_c->iowait_boost >>= 1;
		if (rfx_c->iowait_boost < IOWAIT_BOOST_MIN) {
			rfx_c->iowait_boost = 0;
			return 0;
		}
	}
	WRITE_ONCE(rfx_c->iowait_boost_pending, false);
	boost = (unsigned long)rfx_c->iowait_boost * max_cap >> SCHED_CAPACITY_SHIFT;

	if (rfx_gaming_enabled())
		return rfx_c->rfx_policy->is_prime ? min(boost, max_cap >> 3) : boost;

	if (rfx_c->rfx_policy->is_prime)
		return 0;
	if (!rfx_c->rfx_policy->is_little) {
		if (READ_ONCE(rfx_c->rfx_policy->parked))
			return 0;
		return min(boost, max_cap >> 3);
	}

	return boost;
}

static void rfx_get_util(struct rfx_cpu *rfx_c, unsigned long boost)
{
	if (rfx_get_util_gki510) {
		unsigned long bwmin;

		rfx_get_util_gki510(rfx_c->cpu, boost, &rfx_c->util, &bwmin);
		WRITE_ONCE(rfx_c->bwmin, bwmin);
	} else {
		/* Standalone fallback when GKI sched helpers are absent */
		unsigned long max_cap = arch_scale_cpu_capacity(rfx_c->cpu);
		unsigned long cfs_rt = sched_cpu_util(rfx_c->cpu);
		unsigned long su_util = schedutil_cpu_util(rfx_c->cpu, 0, max_cap,
							   FREQUENCY_UTIL, NULL);
		unsigned long util = max(cfs_rt, su_util);

		if (boost > util)
			util = boost;
		rfx_c->util = min(util, max_cap);
		WRITE_ONCE(rfx_c->bwmin, 0);
	}
}

static inline void rfx_ignore_dl_rate_limit(struct rfx_cpu *rfx_c)
{
	if (rfx_dl_bw_exceeded_gki510 &&
	    rfx_dl_bw_exceeded_gki510(rfx_c->cpu, READ_ONCE(rfx_c->bwmin)))
		WRITE_ONCE(rfx_c->rfx_policy->need_freq_update, true);
}

/* Rate limiting & fast-path evaluation */

static inline void rfx_set_down_delay(struct rfx_policy *p, bool gaming)
{
	if (gaming) {
		p->down_rate_delay_ns = (s64)RFX_GAMING_DOWN_US * NSEC_PER_USEC;
		p->min_sample_ns = (s64)RFX_G_MIN_SAMPLE_US_DEFAULT * NSEC_PER_USEC;
	} else {
		p->down_rate_delay_ns = (s64)READ_ONCE(p->tunables->down_rate_limit_us) *
					NSEC_PER_USEC;
		p->min_sample_ns = (s64)(p->is_little ?
			RFX_D_LITTLE_MIN_SAMPLE_US :
			RFX_D_BIG_MIN_SAMPLE_US) * NSEC_PER_USEC;
	}
}

static inline void rfx_pol_up_delay(struct rfx_policy *p, bool gaming)
{
	if (gaming)
		p->up_rate_delay_ns = (s64)RFX_GAMING_UP_US * NSEC_PER_USEC;
	else
		p->up_rate_delay_ns = (s64)READ_ONCE(p->tunables->up_rate_limit_us) *
				      NSEC_PER_USEC;
}

static inline void rfx_set_eval_delay(struct rfx_policy *p, bool gaming)
{
	s64 base;

	if (gaming) {
		WRITE_ONCE(p->freq_update_delay_ns, (s64)RFX_FAST_RATE_US * NSEC_PER_USEC);
		return;
	}

	if (p->quiescent) {
		WRITE_ONCE(p->freq_update_delay_ns,
			   (s64)(p->is_little ? 12000 : 28000) * NSEC_PER_USEC);
		return;
	}

	if (p->dormant) {
		WRITE_ONCE(p->freq_update_delay_ns, (s64)RFX_D_DORMANT_EVAL_US * NSEC_PER_USEC);
		return;
	}

	if (RFX_D_IDLE_EVAL_US && (p->parked || p->next_freq <= p->policy->min)) {
		WRITE_ONCE(p->freq_update_delay_ns, (s64)RFX_D_IDLE_EVAL_US * NSEC_PER_USEC);
		return;
	}

	base = (s64)READ_ONCE(p->tunables->rate_limit_us) * NSEC_PER_USEC;

	if (RFX_D_LIGHT_EVAL_US &&
	    base < (s64)RFX_D_LIGHT_EVAL_US * NSEC_PER_USEC &&
	    p->next_freq <
	    rfx_pct(p->policy->cpuinfo.max_freq, RFX_D_LIGHT_EVAL_OPP_PCT)) {
		unsigned int opp_pct = (unsigned int)((u64)p->next_freq * 100 /
					p->policy->cpuinfo.max_freq);
		s64 stretch = (s64)RFX_D_LIGHT_EVAL_US * NSEC_PER_USEC - base;

		base += stretch * (RFX_D_LIGHT_EVAL_OPP_PCT - opp_pct) /
			RFX_D_LIGHT_EVAL_OPP_PCT;
		base = min_t(s64, base, (s64)RFX_D_LIGHT_EVAL_US * NSEC_PER_USEC);
	}
	WRITE_ONCE(p->freq_update_delay_ns, base);
}

/* Wake parked/quiescent clusters promptly on urgent UI/I/O bursts */
static inline bool rfx_wake_urgent(struct rfx_policy *p, struct rfx_cpu *rfx_c,
				   u64 time, s64 delta, unsigned int flags)
{
	unsigned long util, bwmin, max_cap, thresh;
	s64 cooldown_ns;
	bool quiescent, touch_active;

	quiescent = READ_ONCE(p->quiescent);
	if (likely(!quiescent && !READ_ONCE(p->dormant) &&
		   !READ_ONCE(p->parked)))
		return false;

	cooldown_ns = p->policy->fast_switch_enabled ?
		      (500 * NSEC_PER_USEC) : (1500 * NSEC_PER_USEC);
	if (delta < cooldown_ns)
		return false;

	/* Wake Little promptly on I/O bursts, bounding quiescent I/O wakes at 2ms */
	if (p->is_little && (flags & SCHED_CPUFREQ_IOWAIT) &&
	    (!quiescent || delta >= (2000 * NSEC_PER_USEC)))
		return true;

	touch_active = rfx_is_touch_active(time, RFX_D_TOUCH_MS);

	max_cap = arch_scale_cpu_capacity(rfx_c->cpu);
	if (!max_cap)
		return false;

	if (rfx_get_util_gki510) {
		rfx_get_util_gki510(rfx_c->cpu, 0, &util, &bwmin);
	} else {
		unsigned long cfs_rt = sched_cpu_util(rfx_c->cpu);
		unsigned long su_util = schedutil_cpu_util(rfx_c->cpu, 0, max_cap,
							   FREQUENCY_UTIL, NULL);

		util = min(max(cfs_rt, su_util), max_cap);
		bwmin = 0;
	}

	if (p->is_little)
		thresh = touch_active ? (max_cap / 16) : (max_cap * 9 / 100);
	else if (p->is_prime)
		thresh = max_cap * (touch_active ? 14 : 20) / 100;
	else
		thresh = max_cap * (touch_active ? 12 : 14) / 100;

	return util >= thresh || bwmin > 0;
}

static inline bool rfx_tap_wake(struct rfx_policy *p, u64 time, bool gaming)
{
	u64 tap_ts, last_eval;

	if (!gaming)
		return false;
	tap_ts = (u64)atomic64_read(&rfx_tap_ts);
	if (!tap_ts)
		return false;
	if (tap_ts > time && (tap_ts - time) > NSEC_PER_MSEC)
		return false;
	last_eval = READ_ONCE(p->last_eval_time);
	if ((s64)(tap_ts - last_eval) <= 0)
		return false;
	return rfx_elapsed(time, last_eval) >=
	       (u64)RFX_G_TAP_WAKE_COOLDOWN_US * NSEC_PER_USEC;
}

/* Lockless fast-path gate before acquiring update_lock */
static inline bool rfx_fast_should_update(struct rfx_policy *p, struct rfx_cpu *rfx_c,
					  u64 time, unsigned int flags, bool gaming)
{
	s64 delta;

	if (unlikely(!p || !p->policy))
		return false;
	if (!cpufreq_this_cpu_can_update(p->policy))
		return false;

	if (unlikely(READ_ONCE(p->limits_changed) || READ_ONCE(p->need_freq_update)))
		return true;

	if (rfx_dl_bw_exceeded_gki510 &&
	    rfx_dl_bw_exceeded_gki510(rfx_c->cpu, READ_ONCE(rfx_c->bwmin)))
		return true;

	if ((flags & SCHED_CPUFREQ_IOWAIT) &&
	    (gaming || p->is_little || !READ_ONCE(p->parked)) &&
	    !READ_ONCE(rfx_c->iowait_boost_pending))
		return true;

	if (rfx_tap_wake(p, time, gaming))
		return true;

	delta = (s64)(time - READ_ONCE(p->last_eval_time));
	if (delta >= READ_ONCE(p->freq_update_delay_ns))
		return true;

	return rfx_wake_urgent(p, rfx_c, time, delta, flags);
}

static bool rfx_should_update_freq(struct rfx_policy *p, struct rfx_cpu *rfx_c,
				   u64 time, unsigned int flags, bool gaming)
{
	s64 delta;

	if (unlikely(!p || !p->policy))
		return false;
	if (!cpufreq_this_cpu_can_update(p->policy))
		return false;

	if (unlikely(READ_ONCE(p->limits_changed))) {
		WRITE_ONCE(p->limits_changed, false);
		WRITE_ONCE(p->need_freq_update, true);
		smp_mb(); /* Publish need_freq_update before evaluation */
		return true;
	}
	if (READ_ONCE(p->need_freq_update))
		return true;

	if ((flags & SCHED_CPUFREQ_IOWAIT) &&
	    (gaming || p->is_little || !p->parked) &&
	    rfx_c->iowait_boost_pending)
		return true;

	if (rfx_tap_wake(p, time, gaming))
		return true;

	delta = (s64)(time - p->last_eval_time);
	if (delta >= p->freq_update_delay_ns)
		return true;

	return rfx_wake_urgent(p, rfx_c, time, delta, flags);
}

static bool rfx_commit_freq(struct rfx_policy *p, u64 time, unsigned int next_freq)
{
	bool ignore_rate_limit = false;
	s64 delta;

	if (READ_ONCE(p->need_freq_update)) {
		WRITE_ONCE(p->need_freq_update, false);
		ignore_rate_limit = true;
		if (p->next_freq == next_freq &&
		    p->policy->cur == next_freq &&
		    !cpufreq_driver_test_flags(CPUFREQ_NEED_UPDATE_LIMITS)) {
			p->cached_raw_freq = p->pending_raw_freq;
			return false;
		}
	} else if (p->next_freq == next_freq) {
		p->cached_raw_freq = p->pending_raw_freq;
		return false;
	}

	if (next_freq < p->next_freq) {
		bool above_fceil = p->last_fceil && p->next_freq > p->last_fceil;
		bool gaming = rfx_gaming_enabled();
		bool above_eff_cap = gaming && p->last_eff_cap &&
				     p->next_freq > p->last_eff_cap;

		/* Bypass down limits only when forced or exceeding fceil; skip min_sample_ns >eff_cap */
		if (!ignore_rate_limit && !above_fceil) {
			delta = (s64)(time - p->last_downfreq_time);
			if (p->down_rate_delay_ns > 0 && delta < p->down_rate_delay_ns)
				return false;
			if (!above_eff_cap && p->min_sample_ns > 0 &&
			    (s64)(time - p->last_upfreq_time) < p->min_sample_ns)
				return false;
		}
		p->last_downfreq_time = time;
	} else {
		bool gaming = rfx_gaming_enabled();

		if (!ignore_rate_limit && !gaming && p->up_rate_delay_ns > 0) {
			delta = (s64)(time - p->last_upfreq_time);
			if (delta < p->up_rate_delay_ns)
				return false;
		}
		p->last_upfreq_time = time;
	}

	p->cached_raw_freq = p->pending_raw_freq;
	p->next_freq = next_freq;
	return true;
}

/* Frequency update entry & worker */

static void rfx_update_quiescent(struct rfx_policy *p, unsigned long max_util,
				 unsigned long max_cap, u64 time)
{
	if (max_util < (max_cap >> 4)) {
		if (!p->quiescent_since_ns)
			p->quiescent_since_ns = time;
		else if (rfx_elapsed(time, p->quiescent_since_ns) >=
			 (350 * NSEC_PER_MSEC))
			WRITE_ONCE(p->quiescent, true);
	} else {
		WRITE_ONCE(p->quiescent, false);
		p->quiescent_since_ns = 0;
	}
}

static unsigned int rfx_next_freq(struct rfx_cpu *rfx_c, u64 time, bool gaming)
{
	struct rfx_policy *p = rfx_c->rfx_policy;
	struct cpufreq_policy *policy = p->policy;
	unsigned long max_cap = arch_scale_cpu_capacity(rfx_c->cpu);
	unsigned long max_util = 0;
	unsigned long active_thresh = max_cap / 5;
	unsigned int active_cpus = 0;
	unsigned int j;
	bool any_busy = false;

	for_each_cpu(j, policy->cpus) {
		struct rfx_cpu *jc = per_cpu_ptr(&rfx_cpu, j);
		unsigned long jb, je;

		jb = rfx_iowait_apply(jc, time, max_cap);
		rfx_get_util(jc, jb);
		je = max(jc->util, jb);

		if (je >= active_thresh)
			active_cpus++;
		if (je > max_util)
			max_util = je;
		if (gaming && !idle_cpu(j) && jc->util >= active_thresh &&
		    rfx_cpu_is_busy(jc))
			any_busy = true;
	}

	{
		p->filt_util = rfx_ema(p->filt_util, max_util, time,
				       &p->last_ema_ns, gaming);

		rfx_set_down_delay(p, gaming);
		rfx_pol_up_delay(p, gaming);

		if (gaming) {
			WRITE_ONCE(p->parked, false);
			WRITE_ONCE(p->dormant, false);
			WRITE_ONCE(p->quiescent, false);
			p->quiescent_since_ns = 0;
		} else {
			unsigned int fmin = max(p->policy->cpuinfo.min_freq,
						READ_ONCE(p->policy->min));

			bool touch_active = rfx_is_touch_active(time, RFX_D_TOUCH_MS);

			if (p->is_prime) {
				unsigned long prime_unpark_thresh =
					max_cap * (touch_active ? 14 : 20) / 100;

				if (max_util >= prime_unpark_thresh) {
					p->park_enter_count = 0;
					WRITE_ONCE(p->quiescent, false);
					p->quiescent_since_ns = 0;
					if (p->parked) {
						WRITE_ONCE(p->parked, false);
						WRITE_ONCE(p->dormant, false);
						p->park_since_ns = 0;
						p->big_unpark_count = 0;
					}
				} else if (!touch_active) {
					p->big_unpark_count = 0;
					if (++p->park_enter_count >= 2) {
						WRITE_ONCE(p->parked, true);
						WRITE_ONCE(p->dormant, true);
					}
					if (p->parked)
						rfx_update_quiescent(p, max_util,
								     max_cap, time);
				} else {
					p->park_enter_count = 0;
				}
			} else if (!p->is_little) {
				unsigned long big_park_thresh = max_cap * 8 / 100;
				unsigned long unpark_thresh =
					max_cap * (touch_active ? 12 : 14) / 100;

				if (max_util >= unpark_thresh ||
				    (touch_active && p->parked && max_util >= big_park_thresh)) {
					p->park_enter_count = 0;
					WRITE_ONCE(p->quiescent, false);
					p->quiescent_since_ns = 0;
					if (p->parked) {
						WRITE_ONCE(p->parked, false);
						WRITE_ONCE(p->dormant, false);
						p->park_since_ns = 0;
						p->big_unpark_count = 0;
					}
				} else if (!touch_active && max_util < big_park_thresh) {
					p->big_unpark_count = 0;
					if (++p->park_enter_count >= RFX_D_PARK_ENTER_EVALS) {
						WRITE_ONCE(p->parked, true);
						WRITE_ONCE(p->dormant, true);
					}
					if (p->parked)
						rfx_update_quiescent(p, max_util,
								     max_cap, time);
				} else {
					/* In deadband or active touch: retain park state */
					p->park_enter_count = 0;
					WRITE_ONCE(p->quiescent, false);
					p->quiescent_since_ns = 0;
				}
			} else {
				unsigned long little_park_thresh =
					touch_active ? (max_cap / 16) : (max_cap * 9 / 100);

				/* Little cluster: autonomous deep quiescent idle tracking */
				rfx_update_quiescent(p, max_util, max_cap, time);

				if (!touch_active && max_util < little_park_thresh) {
					if (!p->parked) {
						if (++p->park_enter_count >= 2) {
							WRITE_ONCE(p->parked, true);
							p->park_since_ns = time;
							p->park_enter_count = 0;
						}
					} else {
						p->park_enter_count = 0;
						if (!p->dormant && p->park_since_ns) {
							u64 dwell = rfx_elapsed(time, p->park_since_ns);

							if (dwell >= RFX_D_DORMANT_ENTER_NS)
								WRITE_ONCE(p->dormant, true);
						}
					}
					if (p->parked) {
						p->filt_util = max_util;
						p->last_ema_ns = time;
					}
				} else if (touch_active || max_util >= little_park_thresh) {
					WRITE_ONCE(p->parked, false);
					WRITE_ONCE(p->dormant, false);
					p->park_since_ns = 0;
					p->park_enter_count = 0;
				}
			}

			if (p->parked) {
				p->little_cap_lifted = false;
				p->big_cap_lifted = false;
				p->dbg_demand_pct = max_cap ?
					(unsigned int)(max_util * 100 / max_cap) : 0;
				p->pending_raw_freq = fmin;
				return cpufreq_driver_resolve_freq(p->policy, fmin);
			}
		}
	}

	return rfx_target_freq(p, p->filt_util, max_util, max_cap, time,
			       gaming, active_cpus, any_busy);
}

static void rfx_update(struct update_util_data *hook, u64 time,
		       unsigned int flags)
{
	struct rfx_cpu *rfx_c = container_of(hook, struct rfx_cpu, update_util);
	struct rfx_policy *p = rfx_c->rfx_policy;
	bool gaming = rfx_gaming_enabled();
	unsigned long irqflags;
	unsigned int next_f;
	bool do_deferred = false;

	/* Lockless pre-check: skip spinlock if evaluation cadence has not elapsed */
	if (!rfx_fast_should_update(p, rfx_c, time, flags, gaming))
		return;

	raw_spin_lock_irqsave(&p->update_lock, irqflags);

	if (gaming || p->is_little || !p->parked)
		rfx_iowait_boost(rfx_c, time, flags);

	rfx_c->last_update = time;
	rfx_ignore_dl_rate_limit(rfx_c);

	if (rfx_should_update_freq(p, rfx_c, time, flags, gaming)) {
		bool committed;

		next_f = rfx_next_freq(rfx_c, time, gaming);
		committed = rfx_commit_freq(p, time, next_f);
		if (committed || next_f == p->next_freq)
			WRITE_ONCE(p->last_eval_time, time);

		if (committed) {
			trace_vorpal(rfx_c->cpu, atomic_read(&rfx_gaming),
				     p->next_freq, p->dbg_demand_pct,
				     p->dbg_fceil_pct);

			if (p->policy->fast_switch_enabled) {
				cpufreq_driver_fast_switch(p->policy,
							   p->next_freq);
			} else if (!p->work_in_progress) {
				p->work_in_progress = true;
				do_deferred = true;
			}
		}
		rfx_set_eval_delay(p, gaming);
	}

	raw_spin_unlock_irqrestore(&p->update_lock, irqflags);

	if (do_deferred)
		irq_work_queue(&p->irq_work);
}

static void rfx_work(struct kthread_work *work)
{
	struct rfx_policy *p = container_of(work, struct rfx_policy, work);
	unsigned int freq;
	unsigned long flags;

	raw_spin_lock_irqsave(&p->update_lock, flags);
	freq = p->next_freq;
	p->work_in_progress = false;
	raw_spin_unlock_irqrestore(&p->update_lock, flags);

	mutex_lock(&p->work_lock);
	__cpufreq_driver_target(p->policy, freq, CPUFREQ_RELATION_L);
	mutex_unlock(&p->work_lock);
}

static void rfx_irq_work(struct irq_work *irq_work)
{
	struct rfx_policy *p = container_of(irq_work, struct rfx_policy, irq_work);

	kthread_queue_work(&p->worker, &p->work);
}

/* Sysfs interface */

static struct rfx_tunables *rfx_global_tunables;
static DEFINE_MUTEX(rfx_global_tunables_lock);

static ssize_t rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	return sysfs_emit(buf, "%u\n", to_rfx_tunables(attr_set)->rate_limit_us);
}
static ssize_t rate_limit_us_store(struct gov_attr_set *attr_set,
				   const char *buf, size_t count)
{
	struct rfx_tunables *t = to_rfx_tunables(attr_set);
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;
	t->rate_limit_us = val;
	return count;
}
static struct governor_attr rate_limit_us = __ATTR_RW(rate_limit_us);

static ssize_t up_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	return sysfs_emit(buf, "%u\n", to_rfx_tunables(attr_set)->up_rate_limit_us);
}
static ssize_t up_rate_limit_us_store(struct gov_attr_set *attr_set,
				      const char *buf, size_t count)
{
	struct rfx_tunables *t = to_rfx_tunables(attr_set);
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;
	t->up_rate_limit_us = val;
	return count;
}
static struct governor_attr up_rate_limit_us = __ATTR_RW(up_rate_limit_us);

static ssize_t down_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	return sysfs_emit(buf, "%u\n", to_rfx_tunables(attr_set)->down_rate_limit_us);
}
static ssize_t down_rate_limit_us_store(struct gov_attr_set *attr_set,
					const char *buf, size_t count)
{
	struct rfx_tunables *t = to_rfx_tunables(attr_set);
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;
	t->down_rate_limit_us = val;
	return count;
}
static struct governor_attr down_rate_limit_us = __ATTR_RW(down_rate_limit_us);

static void rfx_reset_policy_locked(struct rfx_policy *p, bool park)
{
#ifdef CONFIG_NO_HZ_COMMON
	unsigned int cpu;
#endif

	p->warmup_ramp_pct = 0;
	p->warmup_ramp_last_ns = 0;
	p->gaming_warmup_end_ns = 0;
	p->gaming_warmup_start_ns = 0;
	p->gaming_warmup_pending = false;
	p->warmup_pending_entry = false;
	p->gaming_warmup_entry = false;
	p->quiet_since_ns = 0;
	p->thermal_cooling = false;
	p->floor_gated = false;
	p->gate_low_since_ns = 0;
	p->gate_exit_since_ns = 0;
	p->sat_consecutive = 0;
	p->warmup_low_demand_since_ns = 0;
	p->risk_high = false;
	p->little_cap_lifted = false;
	p->big_cap_lifted = false;
	p->big_unpark_count = 0;
	p->little_floor_end_ns = 0;
	p->little_prev_demand = 0;
	WRITE_ONCE(p->parked, park);
	WRITE_ONCE(p->dormant, park);
	p->park_enter_count = 0;
	p->park_since_ns = 0;
	p->descend_hold_end_ns = 0;
	p->spike_boost_end_ns = 0;
	p->prev_demand_pct = 0;
	p->ceil_rise_pct = 100;
	p->ceil_rise_ref_ns = 0;
	p->ceil_fall_ns = 0;
	p->hispeed_hold_end_ns = 0;
	p->lock_hold_end_ns = 0;
	p->thermal_energy_acc = 0;
	p->last_acc_time = 0;
	p->last_upfreq_time = 0;
	p->last_downfreq_time = 0;
	WRITE_ONCE(p->quiescent, false);
	p->quiescent_since_ns = 0;
	p->filt_util = 0;
	p->last_ema_ns = 0;
	p->next_freq = p->policy->cur ? p->policy->cur : p->policy->min;
	p->cached_raw_freq = 0;
	p->pending_raw_freq = p->next_freq;
	p->last_fceil = p->policy->cpuinfo.max_freq ?
			p->policy->cpuinfo.max_freq : p->policy->max;
	p->last_eff_cap = 0;
	WRITE_ONCE(p->need_freq_update, true);
#ifdef CONFIG_NO_HZ_COMMON
	for_each_cpu(cpu, p->policy->cpus)
		per_cpu_ptr(&rfx_cpu, cpu)->idle_calls_valid = false;
#endif
}

static void rfx_reset_all_policies(void)
{
	struct rfx_policy *p;
	unsigned long flags, pflags;

	spin_lock_irqsave(&rfx_policy_list_lock, flags);
	list_for_each_entry(p, &rfx_policy_list, gov_node) {
		raw_spin_lock_irqsave(&p->update_lock, pflags);
		rfx_reset_policy_locked(p, true);
		raw_spin_unlock_irqrestore(&p->update_lock, pflags);
	}
	spin_unlock_irqrestore(&rfx_policy_list_lock, flags);
}

static int rfx_pm_notifier(struct notifier_block *nb, unsigned long action,
			   void *data)
{
	struct rfx_policy *p;
	unsigned long flags, pflags;

	switch (action) {
	case PM_SUSPEND_PREPARE:
		spin_lock_irqsave(&rfx_policy_list_lock, flags);
		list_for_each_entry(p, &rfx_policy_list, gov_node) {
			bool need_drop;

			raw_spin_lock_irqsave(&p->update_lock, pflags);
			need_drop = p->next_freq != p->policy->min ||
				    p->policy->cur != p->policy->min;
			rfx_reset_policy_locked(p, true);
			if (need_drop) {
				unsigned int min_f =
					cpufreq_driver_resolve_freq(p->policy,
								    p->policy->min);

				p->next_freq = min_f;
				p->cached_raw_freq = p->policy->min;
				p->pending_raw_freq = p->policy->min;
				if (p->policy->fast_switch_enabled) {
					if (cpufreq_this_cpu_can_update(p->policy))
						cpufreq_driver_fast_switch(p->policy, min_f);
				} else if (!p->work_in_progress) {
					p->work_in_progress = true;
					irq_work_queue(&p->irq_work);
				}
			}
			raw_spin_unlock_irqrestore(&p->update_lock, pflags);
		}
		spin_unlock_irqrestore(&rfx_policy_list_lock, flags);
		atomic64_set(&rfx_input_ts, 0);
		atomic_set(&rfx_finger_down, 0);
		atomic64_set(&rfx_tap_ts, 0);
		rfx_therm_monitor_stop();
		break;
	case PM_POST_SUSPEND:
		spin_lock_irqsave(&rfx_policy_list_lock, flags);
		list_for_each_entry(p, &rfx_policy_list, gov_node) {
			raw_spin_lock_irqsave(&p->update_lock, pflags);
			rfx_reset_policy_locked(p, false);
			if (rfx_gaming_enabled()) {
				p->gaming_warmup_pending = true;
				p->warmup_pending_entry = true;
			}
			raw_spin_unlock_irqrestore(&p->update_lock, pflags);
		}
		spin_unlock_irqrestore(&rfx_policy_list_lock, flags);
		atomic64_set(&rfx_input_ts, 0);
		atomic_set(&rfx_finger_down, 0);
		atomic64_set(&rfx_tap_ts, 0);
		if (atomic_read(&rfx_active_policies) > 0)
			rfx_therm_monitor_start();
		break;
	}
	return NOTIFY_OK;
}

static struct notifier_block rfx_pm_nb = {
	.notifier_call = rfx_pm_notifier,
};


static DEFINE_MUTEX(rfx_gaming_mode_lock);

static ssize_t gaming_mode_show(struct gov_attr_set *attr_set, char *buf)
{
	return sysfs_emit(buf, "%u\n", atomic_read(&rfx_gaming));
}
static ssize_t gaming_mode_store(struct gov_attr_set *attr_set,
				 const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > 1)
		return -EINVAL;

	mutex_lock(&rfx_gaming_mode_lock);
	if (val == (unsigned int)atomic_read(&rfx_gaming)) {
		mutex_unlock(&rfx_gaming_mode_lock);
		return count;
	}

	atomic_set(&rfx_gaming, val);

	if (!val) {
		atomic64_set(&rfx_input_ts, 0);
		atomic_set(&rfx_finger_down, 0);
		atomic64_set(&rfx_tap_ts, 0);
		rfx_reset_all_policies();
		rfx_therm_monitor_start();
	} else {
		struct rfx_policy *p;
		unsigned long flags, pflags;

		atomic_set(&rfx_finger_down, 0);
		spin_lock_irqsave(&rfx_policy_list_lock, flags);
		list_for_each_entry(p, &rfx_policy_list, gov_node) {
			unsigned long cap = arch_scale_cpu_capacity(cpumask_first(p->policy->cpus));

			raw_spin_lock_irqsave(&p->update_lock, pflags);
			p->is_prime = rfx_cap_is_prime(cap);
			p->is_little = rfx_cap_is_little(cap);
			rfx_reset_policy_locked(p, false);
			p->gaming_warmup_pending = true;
			p->warmup_pending_entry = true;
			raw_spin_unlock_irqrestore(&p->update_lock, pflags);
		}
		spin_unlock_irqrestore(&rfx_policy_list_lock, flags);
		rfx_therm_monitor_start();
	}
	mutex_unlock(&rfx_gaming_mode_lock);
	return count;
}
static struct governor_attr gaming_mode = __ATTR_RW(gaming_mode);

static struct attribute *rfx_attrs[] = {
	&rate_limit_us.attr,
	&up_rate_limit_us.attr,
	&down_rate_limit_us.attr,
	NULL
};
ATTRIBUTE_GROUPS(rfx);

static void rfx_tunables_free(struct kobject *kobj)
{
	kfree(to_rfx_tunables(rfx_to_gov_attr_set(kobj)));
}

static struct kobj_type rfx_ktype = {
	.default_groups = rfx_groups,
	.sysfs_ops = &governor_sysfs_ops,
	.release = rfx_tunables_free,
};

static void rfx_gaming_attr(struct rfx_policy *p, bool want)
{
	struct kobject *kobj = &p->tunables->attr_set.kobj;

	if (want == p->gaming_attr)
		return;
	if (want) {
		if (!sysfs_add_file_to_group(kobj, &gaming_mode.attr, NULL))
			p->gaming_attr = true;
	} else if (have_governor_per_policy()) {
		sysfs_remove_file_from_group(kobj, &gaming_mode.attr, NULL);
		p->gaming_attr = false;
	}
}

static bool rfx_hosts_gaming_attr(struct cpufreq_policy *policy)
{
	return cpumask_test_cpu(cpumask_last(cpu_possible_mask),
				policy->related_cpus);
}

/* Governor registration & init */

static struct cpufreq_governor vorpal_gov;

static struct rfx_policy *rfx_policy_alloc(struct cpufreq_policy *policy)
{
	struct rfx_policy *p;

	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return NULL;
	p->policy = policy;
	raw_spin_lock_init(&p->update_lock);
	INIT_LIST_HEAD(&p->gov_node);
	return p;
}

static void rfx_policy_free(struct rfx_policy *p)
{
	kfree(p);
}

static int rfx_kthread_create(struct rfx_policy *p)
{
	struct task_struct *thread;
	struct cpufreq_policy *policy = p->policy;
	int ret;

	if (policy->fast_switch_enabled)
		return 0;

	init_irq_work(&p->irq_work, rfx_irq_work);
	mutex_init(&p->work_lock);

	kthread_init_work(&p->work, rfx_work);
	kthread_init_worker(&p->worker);
	thread = kthread_create(kthread_worker_fn, &p->worker, "rfx_gov/%d",
				cpumask_first(policy->related_cpus));
	if (IS_ERR(thread)) {
		mutex_destroy(&p->work_lock);
		pr_err("vorpal: kthread create failed %ld\n", PTR_ERR(thread));
		return PTR_ERR(thread);
	}

	if (rfx_setattr_sugov_gki510) {
		ret = rfx_setattr_sugov_gki510(thread);
	} else {
		/* Portable in-driver DEADLINE/SUGOV initialization */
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
		ret = sched_setattr_nocheck(thread, &attr);
	}

	if (ret) {
		kthread_stop(thread);
		mutex_destroy(&p->work_lock);
		pr_warn("vorpal: failed to set SCHED_DEADLINE\n");
		return ret;
	}

	p->thread = thread;
	if (!policy->dvfs_possible_from_any_cpu)
		kthread_bind_mask(thread, policy->related_cpus);

	wake_up_process(thread);
	return 0;
}

static void rfx_kthread_stop(struct rfx_policy *p)
{
	if (p->policy->fast_switch_enabled)
		return;
	kthread_flush_worker(&p->worker);
	kthread_stop(p->thread);
	mutex_destroy(&p->work_lock);
}

static struct rfx_tunables *rfx_tunables_alloc(struct rfx_policy *p)
{
	struct rfx_tunables *t;

	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (t) {
		gov_attr_set_init(&t->attr_set, &p->tunables_hook);
		if (!have_governor_per_policy())
			rfx_global_tunables = t;
	}
	return t;
}

static void rfx_clear_global_tunables(void)
{
	if (!have_governor_per_policy())
		rfx_global_tunables = NULL;
}

static int rfx_init(struct cpufreq_policy *policy)
{
	struct rfx_policy *p;
	struct rfx_tunables *t;
	unsigned long max_cap;
	int ret = 0;

	if (policy->governor_data)
		return -EBUSY;

	cpufreq_enable_fast_switch(policy);

	p = rfx_policy_alloc(policy);
	if (!p) {
		ret = -ENOMEM;
		goto disable_fast_switch;
	}

	ret = rfx_kthread_create(p);
	if (ret)
		goto free_p;

	max_cap = arch_scale_cpu_capacity(cpumask_first(policy->cpus));
	p->is_prime = rfx_cap_is_prime(max_cap);
	p->is_little = rfx_cap_is_little(max_cap);

	mutex_lock(&rfx_global_tunables_lock);

	if (rfx_global_tunables) {
		if (WARN_ON(have_governor_per_policy())) {
			ret = -EINVAL;
			goto stop_kthread;
		}
		policy->governor_data = p;
		p->tunables = rfx_global_tunables;
		gov_attr_set_get(&rfx_global_tunables->attr_set, &p->tunables_hook);
		goto out;
	}

	t = rfx_tunables_alloc(p);
	if (!t) {
		ret = -ENOMEM;
		goto stop_kthread;
	}

	if (p->is_little) {
		t->rate_limit_us = RFX_LITTLE_RATE_US;
		t->up_rate_limit_us = RFX_LITTLE_UP_US;
		t->down_rate_limit_us = RFX_LITTLE_DOWN_US;
	} else {
		t->rate_limit_us = RFX_BIG_RATE_US;
		t->up_rate_limit_us = p->is_prime ? 1000 : RFX_BIG_UP_US;
		t->down_rate_limit_us = RFX_BIG_DOWN_US;
	}

	policy->governor_data = p;
	p->tunables = t;

	ret = kobject_init_and_add(&t->attr_set.kobj, &rfx_ktype,
				   get_governor_parent_kobj(policy),
				   "%s", vorpal_gov.name);
	if (ret)
		goto fail;

out:
	p->freq_update_delay_ns = (s64)p->tunables->rate_limit_us * NSEC_PER_USEC;
	p->up_rate_delay_ns = (s64)p->tunables->up_rate_limit_us * NSEC_PER_USEC;
	p->down_rate_delay_ns = (s64)p->tunables->down_rate_limit_us * NSEC_PER_USEC;
	mutex_unlock(&rfx_global_tunables_lock);
	return 0;

fail:
	kobject_put(&t->attr_set.kobj);
	policy->governor_data = NULL;
	rfx_clear_global_tunables();
stop_kthread:
	rfx_kthread_stop(p);
	mutex_unlock(&rfx_global_tunables_lock);
free_p:
	rfx_policy_free(p);
disable_fast_switch:
	cpufreq_disable_fast_switch(policy);
	pr_err("vorpal: init failed error %d\n", ret);
	return ret;
}

static void rfx_exit(struct cpufreq_policy *policy)
{
	struct rfx_policy *p = policy->governor_data;
	struct rfx_tunables *t = p->tunables;
	unsigned int count;

	mutex_lock(&rfx_global_tunables_lock);
	count = gov_attr_set_put(&t->attr_set, &p->tunables_hook);
	policy->governor_data = NULL;
	if (!count)
		rfx_clear_global_tunables();
	mutex_unlock(&rfx_global_tunables_lock);

	rfx_kthread_stop(p);
	rfx_policy_free(p);
	cpufreq_disable_fast_switch(policy);
}

static int rfx_start(struct cpufreq_policy *policy)
{
	struct rfx_policy *p = policy->governor_data;
	unsigned long flags, max_cap;
	unsigned int cpu;
	u64 now = sched_clock();

	bool prev_prime = p->is_prime, prev_little = p->is_little;

	max_cap = arch_scale_cpu_capacity(cpumask_first(policy->cpus));
	p->is_prime = rfx_cap_is_prime(max_cap);
	p->is_little = rfx_cap_is_little(max_cap);
	if (p->tunables != rfx_global_tunables &&
	    (p->is_prime != prev_prime || p->is_little != prev_little)) {
		if (p->is_little) {
			p->tunables->rate_limit_us = RFX_LITTLE_RATE_US;
			p->tunables->up_rate_limit_us = RFX_LITTLE_UP_US;
			p->tunables->down_rate_limit_us = RFX_LITTLE_DOWN_US;
		} else {
			p->tunables->rate_limit_us = RFX_BIG_RATE_US;
			p->tunables->up_rate_limit_us = p->is_prime ? 1000 : RFX_BIG_UP_US;
			p->tunables->down_rate_limit_us = RFX_BIG_DOWN_US;
		}
	}
	rfx_gaming_attr(p, rfx_hosts_gaming_attr(policy));

	p->freq_update_delay_ns = (s64)p->tunables->rate_limit_us * NSEC_PER_USEC;
	p->up_rate_delay_ns = (s64)p->tunables->up_rate_limit_us * NSEC_PER_USEC;
	p->down_rate_delay_ns = (s64)p->tunables->down_rate_limit_us * NSEC_PER_USEC;

	rfx_reset_policy_locked(p, !rfx_gaming_enabled());
	p->last_upfreq_time = now;
	p->last_downfreq_time = now;
	p->last_eval_time = now;
	p->max_seen = policy->max;
	p->work_in_progress = false;
	p->limits_changed = false;
	p->ceil_rise_ref_ns = now;
	p->next_freq = policy->cur > 0 ? policy->cur : policy->cpuinfo.min_freq;
	p->cached_raw_freq = p->next_freq;
	p->pending_raw_freq = p->next_freq;
	if (rfx_gaming_enabled()) {
		p->gaming_warmup_pending = true;
		p->warmup_pending_entry = true;
	}

	spin_lock_irqsave(&rfx_policy_list_lock, flags);
	list_add(&p->gov_node, &rfx_policy_list);
	atomic_inc(&rfx_active_policies);
	/*
	 * Refresh tier classification across all active policies once late
	 * policies finish probing and topology_normalize_cpu_scale() updates
	 * arch_scale_cpu_capacity().
	 */
	{
		struct rfx_policy *it;
		unsigned long pflags;

		list_for_each_entry(it, &rfx_policy_list, gov_node) {
			unsigned long cap = arch_scale_cpu_capacity(cpumask_first(it->policy->cpus));

			raw_spin_lock_irqsave(&it->update_lock, pflags);
			it->is_prime = rfx_cap_is_prime(cap);
			it->is_little = rfx_cap_is_little(cap);
			raw_spin_unlock_irqrestore(&it->update_lock, pflags);
		}
	}
	spin_unlock_irqrestore(&rfx_policy_list_lock, flags);

	for_each_cpu(cpu, policy->cpus) {
		struct rfx_cpu *rfx_c = per_cpu_ptr(&rfx_cpu, cpu);

		memset(rfx_c, 0, sizeof(*rfx_c));
		rfx_c->cpu = cpu;
		rfx_c->rfx_policy = p;
	}

	for_each_cpu(cpu, policy->cpus) {
		cpufreq_add_update_util_hook(cpu,
			&per_cpu_ptr(&rfx_cpu, cpu)->update_util, rfx_update);
	}
	rfx_therm_monitor_start();
	return 0;
}

static void rfx_stop(struct cpufreq_policy *policy)
{
	struct rfx_policy *p = policy->governor_data;
	unsigned long flags;
	unsigned int cpu;
	bool list_now_empty;

	rfx_gaming_attr(p, false);

	for_each_cpu(cpu, policy->cpus)
		cpufreq_remove_update_util_hook(cpu);

	synchronize_rcu();

	spin_lock_irqsave(&rfx_policy_list_lock, flags);
	list_del(&p->gov_node);
	atomic_dec(&rfx_active_policies);
	list_now_empty = list_empty(&rfx_policy_list);
	spin_unlock_irqrestore(&rfx_policy_list_lock, flags);

	if (list_now_empty)
		rfx_therm_monitor_stop();

	if (!policy->fast_switch_enabled) {
		irq_work_sync(&p->irq_work);
		kthread_cancel_work_sync(&p->work);
	}
}

static void rfx_limits(struct cpufreq_policy *policy)
{
	struct rfx_policy *p = policy->governor_data;

	if (!policy->fast_switch_enabled) {
		mutex_lock(&p->work_lock);
		cpufreq_policy_apply_limits(policy);
		mutex_unlock(&p->work_lock);
	}
	smp_wmb(); /* Order cpufreq_policy_apply_limits before limits_changed */
	WRITE_ONCE(p->limits_changed, true);
}

static struct cpufreq_governor vorpal_gov = {
	.name = CPUFREQ_VORPAL_NAME,
	.owner = THIS_MODULE,
	.flags = CPUFREQ_GOV_DYNAMIC_SWITCHING,
	.init = rfx_init,
	.exit = rfx_exit,
	.start = rfx_start,
	.stop = rfx_stop,
	.limits = rfx_limits,
};

#ifdef CONFIG_CPU_FREQ_DEFAULT_GOV_VORPAL
struct cpufreq_governor *cpufreq_default_governor(void)
{
	return &vorpal_gov;
}
#endif

static void __init rfx_selfcheck(void)
{
	const u64 t = 1ULL << 40;
	struct rfx_policy p = { };
	unsigned long gate, over;
	u64 ns;

	ns = 0;
	WARN_ON(rfx_ema(100, 200, t, &ns, true) != 200 || ns != t);

	ns = t;
	WARN_ON(rfx_ema(200, 100, t, &ns, false) != 200);
	WARN_ON(rfx_ema(1000, 0, t, &ns, true) != 1000);

	ns = t - RFX_EMA_DECAY_PERIOD_NS;
	WARN_ON(rfx_ema(1000, 0, t, &ns, false) !=
		1000 - (1000 / RFX_EMA_DAILY_DIVISOR) || ns != t);

	ns = t - RFX_EMA_DECAY_PERIOD_NS;
	WARN_ON(rfx_ema(1000, 0, t, &ns, true) !=
		1000 - (1000 / RFX_EMA_GAMING_DIVISOR) || ns != t);

	ns = t + NSEC_PER_MSEC;
	WARN_ON(rfx_ema(1000, 0, t, &ns, true) != 1000);

	ns = t - ((u64)(RFX_EMA_MAX_STEPS + 1) * RFX_EMA_DECAY_PERIOD_NS);
	WARN_ON(rfx_ema(1000, 0, t, &ns, true) != 794 || ns != t);

	ns = t - (20 * NSEC_PER_MSEC);
	WARN_ON(rfx_ema(1000, 0, t, &ns, false) != 0 || ns != t);

	gate = rfx_pct(SCHED_CAPACITY_SCALE, RFX_HEADROOM_GAMING_GATE);
	over = rfx_pct(SCHED_CAPACITY_SCALE, RFX_HEADROOM_GAMING_GATE + 2);
	WARN_ON(rfx_apply_headroom(gate, SCHED_CAPACITY_SCALE, true, false) != gate);
	WARN_ON(rfx_apply_headroom(over, SCHED_CAPACITY_SCALE, true, false) <= over);
	WARN_ON(rfx_apply_headroom(SCHED_CAPACITY_SCALE - 1, SCHED_CAPACITY_SCALE,
				   true, false) > SCHED_CAPACITY_SCALE);
	atomic_set(&rfx_charging, 0);
	atomic_set(&rfx_dev_temp_mc, RFX_G_TEMP_MAX_MC);
	WARN_ON(rfx_apply_headroom(rfx_pct(SCHED_CAPACITY_SCALE, 75),
				   SCHED_CAPACITY_SCALE, true, false) <
		rfx_pct(SCHED_CAPACITY_SCALE, 85));
	WARN_ON(rfx_apply_headroom(rfx_pct(SCHED_CAPACITY_SCALE,
					   RFX_SAT_TO_MAX_GAMING_PCT + 1),
				   SCHED_CAPACITY_SCALE, true, false) !=
		SCHED_CAPACITY_SCALE);
	atomic_set(&rfx_dev_temp_mc, 0);

	gate = rfx_pct(SCHED_CAPACITY_SCALE, RFX_HEADROOM_DAILY_GATE_BIG);
	over = rfx_pct(SCHED_CAPACITY_SCALE, RFX_HEADROOM_DAILY_GATE_BIG + 2);
	WARN_ON(rfx_apply_headroom(gate, SCHED_CAPACITY_SCALE, false, false) != gate);
	WARN_ON(rfx_apply_headroom(over, SCHED_CAPACITY_SCALE, false, false) <= over);
	WARN_ON(rfx_apply_headroom(SCHED_CAPACITY_SCALE - 1, SCHED_CAPACITY_SCALE,
				   false, false) > SCHED_CAPACITY_SCALE);

	p.gaming_warmup_entry = true;
	WARN_ON(rfx_update_warmup_ramp(&p, true, t) != 100);
	WARN_ON(rfx_update_warmup_ramp(&p, false, t) != 100);
	WARN_ON(rfx_update_warmup_ramp(&p, false,
			t + (u64)RFX_WARMUP_RAMP_DOWN_MS * NSEC_PER_MSEC));
	p.warmup_ramp_pct = 100;
	p.warmup_ramp_last_ns = t;
	WARN_ON(rfx_update_warmup_ramp(&p, false, t + 250000) != 100 ||
		p.warmup_ramp_last_ns != t);

	memset(&p, 0, sizeof(p));
	p.gaming_warmup_entry = true;
	WARN_ON(rfx_update_warmup_ramp(&p, true, t) != 100);
	WARN_ON(rfx_update_warmup_ramp(&p, false,
		t + (u64)RFX_WARMUP_RAMP_DOWN_MS * NSEC_PER_MSEC) != 0);
	p.gaming_warmup_entry = false;
	p.warmup_ramp_pct = 100;
	p.warmup_ramp_last_ns = t;
	WARN_ON(rfx_update_warmup_ramp(&p, false,
		t + (u64)RFX_WARMUP_REARM_RAMP_DOWN_MS * NSEC_PER_MSEC / 2) != 50);
	WARN_ON(rfx_update_warmup_ramp(&p, false,
		t + (u64)RFX_WARMUP_REARM_RAMP_DOWN_MS * NSEC_PER_MSEC) != 0);

	memset(&p, 0, sizeof(p));
	p.warmup_pending_entry = true;
	p.gaming_warmup_pending = true;
	rfx_warmup_arm(&p, RFX_GAMING_WARMUP_TRIGGER_PCT, t);
	WARN_ON(!p.gaming_warmup_entry);
	p.gaming_warmup_end_ns = 0;
	rfx_warmup_rearm_quiet(&p, RFX_GAMING_WARMUP_TRIGGER_PCT - 1, t);
	rfx_warmup_rearm_quiet(&p, RFX_GAMING_WARMUP_TRIGGER_PCT - 1,
			       t + RFX_GAMING_REARM_QUIET_NS);
	WARN_ON(!p.gaming_warmup_pending || p.warmup_pending_entry);
	rfx_warmup_arm(&p, RFX_GAMING_WARMUP_TRIGGER_PCT, t + RFX_GAMING_REARM_QUIET_NS);
	WARN_ON(p.gaming_warmup_entry);

	WARN_ON(RFX_GAMING_WARMUP_HARD_CANCEL_PCT <= RFX_GAMING_WARMUP_EXTEND_PCT);
	{
		unsigned int sc = RFX_GAMING_WARMUP_HARD_CANCEL_EVALS;

		if (RFX_GAMING_WARMUP_EXTEND_PCT >= RFX_GAMING_WARMUP_HARD_CANCEL_PCT)
			sc++;
		else
			sc = 0;
		WARN_ON(sc != 0);
	}

	memset(&p, 0, sizeof(p));
	p.next_freq = 1;
	rfx_risk_rearm(&p, RFX_G_RISK_ARM_PCT, 100, t);
	WARN_ON(!p.risk_high ||
		p.gaming_warmup_end_ns != t + RFX_G_RISK_BOOST_NS);
	ns = p.gaming_warmup_end_ns;
	rfx_risk_rearm(&p, 100, 100, t + 1);
	WARN_ON(p.gaming_warmup_end_ns != ns);
	rfx_risk_rearm(&p, RFX_G_RISK_CLEAR_PCT + 1, 100, t + 1);
	WARN_ON(!p.risk_high);
	rfx_risk_rearm(&p, RFX_G_RISK_CLEAR_PCT, 100, t + 1);
	WARN_ON(p.risk_high);

	memset(&p, 0, sizeof(p));
	p.next_freq = 100;
	rfx_risk_rearm(&p, 100, 100, t);
	WARN_ON(p.risk_high || p.gaming_warmup_end_ns);

	memset(&p, 0, sizeof(p));
	p.next_freq = 1;
	p.gaming_warmup_end_ns = t + 10 * RFX_G_RISK_BOOST_NS;
	rfx_risk_rearm(&p, 100, 100, t);
	WARN_ON(p.gaming_warmup_end_ns != t + 10 * RFX_G_RISK_BOOST_NS);

	memset(&p, 0, sizeof(p));
	p.prev_demand_pct = 90;
	WARN_ON(!rfx_descend_hold(&p, 50, true, false, t));
	WARN_ON(p.descend_hold_end_ns != t + RFX_G_DESCEND_HOLD_NS);
	WARN_ON(!rfx_descend_hold(&p, 50, true, false, t + 1));
	WARN_ON(rfx_descend_hold(&p, 50, true, false, t + RFX_G_DESCEND_HOLD_NS));

	memset(&p, 0, sizeof(p));
	p.prev_demand_pct = 80;
	WARN_ON(rfx_descend_hold(&p, 72, true, false, t));
	WARN_ON(p.descend_hold_end_ns);

	p.prev_demand_pct = 40;
	WARN_ON(rfx_descend_hold(&p, 10, true, false, t));
	WARN_ON(p.descend_hold_end_ns);

	p.prev_demand_pct = 90;
	WARN_ON(rfx_descend_hold(&p, 10, true, true, t));
	WARN_ON(rfx_descend_hold(&p, 10, false, false, t));
	WARN_ON(p.descend_hold_end_ns);

	WARN_ON(rfx_cool_depth(RFX_G_COOL_EXIT_PCT) != 0);
	WARN_ON(rfx_cool_depth(RFX_G_COOL_EXIT_PCT + 15) != 0);
	WARN_ON(rfx_cool_depth(RFX_G_COOL_DEEP_PCT) != 100);
	WARN_ON(rfx_cool_depth(RFX_G_COOL_DEEP_PCT - 10) != 100);
	WARN_ON(rfx_cool_depth(RFX_G_COOL_DEEP_PCT +
		(RFX_G_COOL_EXIT_PCT - RFX_G_COOL_DEEP_PCT) / 5) != 80);
	for (ns = RFX_G_COOL_DEEP_PCT; ns <= RFX_G_COOL_EXIT_PCT; ns++)
		WARN_ON(rfx_cool_depth(ns - 1) < rfx_cool_depth(ns));

	memset(&p, 0, sizeof(p));
	p.ceil_rise_pct = 100;
	p.ceil_rise_ref_ns = t;
	WARN_ON(rfx_ceil_rise_filter(&p, 80, t) != 80);
	WARN_ON(p.ceil_fall_ns);
	WARN_ON(rfx_ceil_rise_filter(&p, 90, t + 2 * NSEC_PER_MSEC) != 82);
	WARN_ON(rfx_ceil_rise_filter(&p, 90, t + 4 * NSEC_PER_MSEC) != 84);
	WARN_ON(rfx_ceil_rise_filter(&p, 100, t + NSEC_PER_SEC) != 100);
	WARN_ON(rfx_ceil_rise_filter(&p, 60, t + NSEC_PER_SEC + 1) != 60);

	memset(&p, 0, sizeof(p));
	p.ceil_rise_pct = 100;
	p.ceil_rise_ref_ns = t;
	WARN_ON(rfx_ceil_rise_filter(&p, 98, t) != 100);
	WARN_ON(rfx_ceil_rise_filter(&p, 97, t + 5 * NSEC_PER_MSEC) != 100);
	WARN_ON(rfx_ceil_rise_filter(&p, 100, t + 6 * NSEC_PER_MSEC) != 100);
	WARN_ON(rfx_ceil_rise_filter(&p, 98, t + 7 * NSEC_PER_MSEC) != 100);
	WARN_ON(rfx_ceil_rise_filter(&p, 98, t + 23 * NSEC_PER_MSEC) != 98);
	WARN_ON(rfx_ceil_rise_filter(&p, 90, t + 24 * NSEC_PER_MSEC) != 90);

	memset(&p, 0, sizeof(p));
	rfx_warmup_rearm_quiet(&p, RFX_GAMING_WARMUP_TRIGGER_PCT - 1, t);
	WARN_ON(p.gaming_warmup_pending);
	p.gaming_warmup_pending = false;
	rfx_warmup_rearm_quiet(&p, RFX_GAMING_WARMUP_TRIGGER_PCT - 1, t);
	rfx_warmup_rearm_quiet(&p, RFX_GAMING_WARMUP_TRIGGER_PCT - 1,
			       t + RFX_GAMING_REARM_QUIET_NS - 1);
	WARN_ON(p.gaming_warmup_pending);
	rfx_warmup_rearm_quiet(&p, RFX_GAMING_WARMUP_TRIGGER_PCT - 1,
			       t + RFX_GAMING_REARM_QUIET_NS);
	WARN_ON(p.gaming_warmup_pending != true);

	memset(&p, 0, sizeof(p));
	WARN_ON(rfx_effective_cap(&p, 2000, 1500, 0) != 1500);
	p.thermal_energy_acc = RFX_G_THERMAL_ACC_MAX * 3 / 4;
	WARN_ON(rfx_effective_cap(&p, 2000, 2000, 0) >=
		rfx_pct(2000, RFX_G_BIG_CAP_PCT));

	WARN_ON(rfx_temp_pressure_pct(0) != 0);
	WARN_ON(rfx_temp_pressure_pct(RFX_G_TEMP_PREBRAKE_MC) != 0);
	WARN_ON(rfx_temp_pressure_pct(RFX_G_TEMP_SOFT_MC) != 35);
	WARN_ON(rfx_temp_pressure_pct(RFX_G_TEMP_TARGET_MC) != 70);
	WARN_ON(rfx_temp_pressure_pct(RFX_G_TEMP_CEIL_MC) != 90);
	WARN_ON(rfx_temp_pressure_pct(RFX_G_TEMP_MAX_MC) != 100);
	WARN_ON(rfx_temp_pressure_pct(RFX_G_TEMP_MAX_MC + 5000) != 100);

	atomic_set(&rfx_charging, 0);
	atomic_set(&rfx_dev_temp_mc, 36000);
	memset(&p, 0, sizeof(p));
	p.thermal_energy_acc = RFX_G_THERMAL_ACC_MAX;
	WARN_ON(rfx_effective_cap(&p, 2000, 2000, 0) !=
		rfx_pct(2000, RFX_G_BIG_CAP_PCT));

	atomic_set(&rfx_dev_temp_mc, RFX_G_TEMP_TARGET_MC);
	atomic_set(&rfx_charging, 1);
	WARN_ON(rfx_effective_temp_mc() !=
		RFX_G_TEMP_TARGET_MC + RFX_G_TEMP_CHARGE_OFFSET_MC);
	atomic_set(&rfx_charging, 0);
	atomic_set(&rfx_therm_int_q8, 0);
	atomic_set(&rfx_dev_temp_mc, RFX_G_TEMP_MAX_MC);
	memset(&p, 0, sizeof(p));
	p.thermal_energy_acc = RFX_G_THERMAL_ACC_MAX * 3 / 4;
	WARN_ON(rfx_effective_cap(&p, 2000, 2000, 0) != rfx_pct(2000, 86));
	p.is_prime = true;
	WARN_ON(rfx_effective_cap(&p, 2000, 2000, 0) != rfx_pct(2000, 82));
	p.is_prime = false;
	p.is_little = true;
	WARN_ON(rfx_effective_cap(&p, 2000, 2000, 0) != rfx_pct(2000, 88));
	atomic_set(&rfx_therm_int_q8, RFX_G_TEMP_INT_MAX_PCT << 8);
	p.is_little = false;
	WARN_ON(rfx_effective_cap(&p, 2000, 2000, 0) != rfx_pct(2000, 80));
	p.is_prime = true;
	WARN_ON(rfx_effective_cap(&p, 2000, 2000, 0) != rfx_pct(2000, 76));
	p.is_prime = false;
	p.is_little = true;
	WARN_ON(rfx_effective_cap(&p, 2000, 2000, 0) != rfx_pct(2000, 84));
	atomic_set(&rfx_therm_int_q8, 0);
	atomic_set(&rfx_dev_temp_mc, 0);

	memset(&p, 0, sizeof(p));
	WARN_ON(rfx_spike_boost(&p, 30, 56, true, t) != true);
	WARN_ON(p.spike_boost_end_ns != t + RFX_G_SPIKE_HOLD_NS);
	WARN_ON(rfx_spike_boost(&p, 56, 56, true, t + 1) != true);
	WARN_ON(rfx_spike_boost(&p, 56, 56, true, t + RFX_G_SPIKE_HOLD_NS));
	WARN_ON(rfx_spike_boost(&p, 20, 60, false, t + RFX_G_SPIKE_HOLD_NS));
}

#ifdef CONFIG_INPUT
static bool rfx_input_registered __read_mostly;

static void rfx_note_gaming_tap(u64 now)
{
	u64 last_ts = (u64)atomic64_read(&rfx_tap_ts);

	if (!last_ts || rfx_elapsed(now, last_ts) >= (4 * NSEC_PER_MSEC))
		atomic64_set(&rfx_tap_ts, (s64)now);
}

static void rfx_input_event(struct input_handle *handle, unsigned int type,
			    unsigned int code, int value)
{
	u64 now;

	if (!atomic_read(&rfx_active_policies))
		return;

	if (type == EV_KEY) {
		if (code == BTN_TOUCH) {
			atomic_set(&rfx_finger_down, value ? 1 : 0);
			if (value) {
				now = sched_clock();
				atomic64_set(&rfx_input_ts, (s64)now);
				if (rfx_gaming_enabled())
					rfx_note_gaming_tap(now);
			}
			return;
		}
		if (code == KEY_POWER || code == KEY_SLEEP ||
		    code == KEY_MUTE || code == KEY_VOLUMEDOWN ||
		    code == KEY_VOLUMEUP)
			return;
		now = sched_clock();
		atomic64_set(&rfx_input_ts, (s64)now);
		if (value && rfx_gaming_enabled())
			rfx_note_gaming_tap(now);
		return;
	}

	if (type == EV_ABS) {
		if (code == ABS_MT_TRACKING_ID && value >= 0) {
			now = sched_clock();
			atomic64_set(&rfx_input_ts, (s64)now);
			if (rfx_gaming_enabled())
				rfx_note_gaming_tap(now);
		} else if (code == ABS_MT_POSITION_X ||
			   code == ABS_MT_POSITION_Y) {
			now = sched_clock();
			if (rfx_elapsed(now, (u64)atomic64_read(&rfx_input_ts)) >=
			    (4 * NSEC_PER_MSEC))
				atomic64_set(&rfx_input_ts, (s64)now);
		}
	}
}

static int rfx_input_connect(struct input_handler *handler,
			     struct input_dev *dev,
			     const struct input_device_id *id)
{
	struct input_handle *handle;
	int error;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "vorpal";

	error = input_register_handle(handle);
	if (error)
		goto err_free;
	error = input_open_device(handle);
	if (error)
		goto err_unregister;
	return 0;

err_unregister:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return error;
}

static void rfx_input_disconnect(struct input_handle *handle)
{
	atomic_set(&rfx_finger_down, 0);
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id rfx_input_ids[] = {
	{	/* touchscreen */
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT |
			 INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] =
				BIT_MASK(ABS_MT_POSITION_X) },
	},
	{	/* keys / gamepad buttons */
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_KEY) },
	},
	{ },
};

static struct input_handler rfx_input_handler = {
	.event		= rfx_input_event,
	.connect	= rfx_input_connect,
	.disconnect	= rfx_input_disconnect,
	.name		= "vorpal",
	.id_table	= rfx_input_ids,
};
#endif

static int __init vorpal_gov_init(void)
{
	int ret;

	/* Deadband invariants & invariant validations */
	BUILD_BUG_ON(RFX_G_FLOOR_GATE_PCT >= RFX_G_FLOOR_GATE_EXIT_PCT);
	BUILD_BUG_ON((u64)RFX_G_GATE_DWELL_MS * NSEC_PER_MSEC > RFX_GAMING_WARMUP_NS);
	BUILD_BUG_ON(RFX_G_COOL_ENTER_PCT >= RFX_G_COOL_EXIT_PCT);
	BUILD_BUG_ON(RFX_D_LITTLE_DROP_PCT >= RFX_D_LITTLE_LIFT_PCT);
	BUILD_BUG_ON(RFX_D_BIG_DROP_PCT >= RFX_D_BIG_LIFT_PCT);
	BUILD_BUG_ON(RFX_D_PRIME_DROP_PCT >= RFX_D_PRIME_LIFT_PCT);
	BUILD_BUG_ON(RFX_G_PRIME_FLOOR_PCT > RFX_G_WARMUP_FLOOR_PCT);
	BUILD_BUG_ON(RFX_G_BIG_FLOOR_PCT > RFX_G_WARMUP_FLOOR_PCT);
	BUILD_BUG_ON(RFX_G_WARMUP_FLOOR_PCT > 100);
	BUILD_BUG_ON(RFX_G_IDLE_FLOOR_PCT > RFX_G_LITTLE_FLOOR_PCT);
	BUILD_BUG_ON(RFX_G_COOL_STEADY_FLOOR_PCT > RFX_G_BIG_FLOOR_PCT);
	BUILD_BUG_ON(RFX_G_LITTLE_CAP_PCT <= RFX_G_LITTLE_FLOOR_PCT);
	BUILD_BUG_ON(RFX_G_LITTLE_CAP_PCT > 100);
	BUILD_BUG_ON(RFX_G_PRIME_CAP_PCT <= RFX_G_PRIME_FLOOR_PCT);
	BUILD_BUG_ON(RFX_G_PRIME_CAP_PCT > 100);
	BUILD_BUG_ON(RFX_G_BIG_CAP_PCT <= RFX_G_BIG_FLOOR_PCT);
	BUILD_BUG_ON(RFX_G_BIG_CAP_PCT > 100);
	BUILD_BUG_ON(RFX_D_LITTLE_CAP_PCT > RFX_D_LITTLE_SUSTAINED_CAP_PCT);
	BUILD_BUG_ON(RFX_D_LITTLE_FLOOR_PCT > RFX_D_LITTLE_CAP_PCT);
	BUILD_BUG_ON(RFX_D_LITTLE_FLOOR_REARM_PCT >= RFX_D_LITTLE_FLOOR_ARM_PCT);
	BUILD_BUG_ON(RFX_D_BIG_CAP_PCT > RFX_D_BIG_SUSTAINED_CAP_PCT);
	BUILD_BUG_ON(RFX_D_PRIME_CAP_PCT > RFX_D_PRIME_SUSTAINED_CAP_PCT);
	BUILD_BUG_ON(RFX_D_LITTLE_SUSTAINED_CAP_PCT > 100);
	BUILD_BUG_ON(RFX_D_BIG_SUSTAINED_CAP_PCT > 100);
	BUILD_BUG_ON(RFX_D_PRIME_SUSTAINED_CAP_PCT > 100);
	BUILD_BUG_ON(RFX_D_ENERGY_AWARE > 1 || RFX_D_ENERGY_AWARE_MIN_PCT > 100);
	BUILD_BUG_ON(RFX_D_PARK_ENTER_EVALS < 1);
	BUILD_BUG_ON(RFX_EMA_GAMING_DIVISOR < 1 || RFX_EMA_DAILY_DIVISOR < 1 || RFX_EMA_MAX_STEPS < 1);
	BUILD_BUG_ON(RFX_G_COOL_DEEP_PCT >= RFX_G_COOL_ENTER_PCT);
	BUILD_BUG_ON(RFX_G_COOL_DEEP_PCT >= RFX_G_COOL_EXIT_PCT);
	BUILD_BUG_ON(RFX_G_RISK_CLEAR_PCT >= RFX_G_RISK_ARM_PCT);
	BUILD_BUG_ON(RFX_GAMING_WARMUP_RELEASE_PCT >= RFX_GAMING_WARMUP_TRIGGER_PCT);
	BUILD_BUG_ON(RFX_GAMING_WARMUP_NS > RFX_GAMING_WARMUP_MAX_NS);
	BUILD_BUG_ON(RFX_GAMING_WARMUP_HARD_CANCEL_PCT <= RFX_GAMING_WARMUP_EXTEND_PCT);
	BUILD_BUG_ON(!RFX_CEIL_RISE_PCT_PER_2MS);
	BUILD_BUG_ON(!RFX_CEIL_FALL_DWELL_NS || !RFX_CEIL_FALL_BYPASS_PCT);
	BUILD_BUG_ON(RFX_GAMING_WARMUP_EXTEND_PCT < RFX_GAMING_WARMUP_TRIGGER_PCT);
	BUILD_BUG_ON(RFX_WARMUP_REARM_RAMP_DOWN_MS <= RFX_WARMUP_RAMP_DOWN_MS);
	BUILD_BUG_ON(RFX_G_DESCEND_FROM_PCT <= RFX_G_FLOOR_GATE_EXIT_PCT);
	BUILD_BUG_ON(RFX_G_DESCEND_DROP_PCT >= RFX_G_DESCEND_FROM_PCT);
	BUILD_BUG_ON(RFX_G_DESCEND_HOLD_NS >= RFX_GAMING_WARMUP_NS);
	BUILD_BUG_ON(RFX_G_SPIKE_MIN_PCT > 100);
	BUILD_BUG_ON(RFX_G_SPIKE_JUMP_PCT >= RFX_G_SPIKE_MIN_PCT);
	BUILD_BUG_ON(RFX_G_SPIKE_HOLD_NS >= RFX_GAMING_WARMUP_NS);
	BUILD_BUG_ON(RFX_G_COOL_PRIME_CAP_PCT > 100);
	BUILD_BUG_ON(RFX_G_COOL_PRIME_CAP_PCT <= RFX_G_PRIME_FLOOR_PCT);
	BUILD_BUG_ON(!RFX_G_LOCK_DEMAND_PCT || RFX_G_LOCK_DEMAND_PCT >= 100);
	BUILD_BUG_ON(!RFX_G_LOCK_HOLD_NS);
	BUILD_BUG_ON(RFX_HEADROOM_DAILY_GATE_LITTLE >= 100 || RFX_HEADROOM_DAILY_GATE_BIG >= 100);
	BUILD_BUG_ON(RFX_HEADROOM_GAMING_GATE >= 100);
	BUILD_BUG_ON(RFX_SAT_TO_MAX_GAMING_PCT > 100 || RFX_SAT_TO_MAX_DAILY_PCT > 100);
	BUILD_BUG_ON(RFX_FAST_RATE_US < 1);
	BUILD_BUG_ON(RFX_G_HISPEED_PCT_DEFAULT > 100 || RFX_G_GO_HISPEED_PCT_DEFAULT > 100);
	BUILD_BUG_ON(RFX_G_TOUCH_PCT_DEFAULT > 100);
	BUILD_BUG_ON(RFX_G_TOUCH_DRAG_PCT_DEFAULT > RFX_G_TOUCH_PCT_DEFAULT);
	BUILD_BUG_ON(RFX_G_LITTLE_TOUCH_PCT_DEFAULT > 100 ||
		     RFX_G_LITTLE_DRAG_PCT_DEFAULT > RFX_G_LITTLE_TOUCH_PCT_DEFAULT);
	BUILD_BUG_ON(RFX_G_TOUCH_DRAG_PCT_DEFAULT < RFX_G_BIG_FLOOR_PCT);
	BUILD_BUG_ON(RFX_G_LITTLE_DRAG_PCT_DEFAULT < RFX_G_LITTLE_FLOOR_PCT);
	BUILD_BUG_ON(RFX_G_TEMP_PREBRAKE_MC >= RFX_G_TEMP_SOFT_MC);
	BUILD_BUG_ON(RFX_G_TEMP_SOFT_MC >= RFX_G_TEMP_TARGET_MC);
	BUILD_BUG_ON(RFX_G_TEMP_TARGET_MC >= RFX_G_TEMP_CEIL_MC);
	BUILD_BUG_ON(RFX_G_TEMP_CEIL_MC >= RFX_G_TEMP_MAX_MC);
	BUILD_BUG_ON(RFX_G_TEMP_COOL_EXIT_MC >= RFX_G_TEMP_COOL_ENTER_MC);

	pr_info("Vorpal Governor v%s by %s\n", CPUFREQ_VORPAL_VERSION,
		CPUFREQ_VORPAL_AUTHOR);

	rfx_selfcheck();

	register_pm_notifier(&rfx_pm_nb);
#ifdef CONFIG_INPUT
	ret = input_register_handler(&rfx_input_handler);
	if (ret)
		pr_warn("vorpal: input handler registration failed %d\n", ret);
	else
		rfx_input_registered = true;
#endif
	ret = cpufreq_register_governor(&vorpal_gov);
	if (ret) {
#ifdef CONFIG_INPUT
		if (rfx_input_registered) {
			input_unregister_handler(&rfx_input_handler);
			rfx_input_registered = false;
		}
#endif
		unregister_pm_notifier(&rfx_pm_nb);
	}
	return ret;
}

static void __exit vorpal_gov_exit(void)
{
	rfx_therm_monitor_stop();
	cpufreq_unregister_governor(&vorpal_gov);
#ifdef CONFIG_INPUT
	if (rfx_input_registered) {
		input_unregister_handler(&rfx_input_handler);
		rfx_input_registered = false;
	}
#endif
	unregister_pm_notifier(&rfx_pm_nb);
}

module_init(vorpal_gov_init);
module_exit(vorpal_gov_exit);

MODULE_AUTHOR("Steambot12");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Vorpal CPUFreq Governor v2.4");
