// SPDX-License-Identifier: GPL-2.0
/*
 * Vorpal CPUFreq Governor v3.0
 *
 * Clean, low-overhead dual-profile governor for Android GKI:
 *   - gaming_mode=0 (Daily): energy-aware OPP selection, instant drop to fmin
 *     on idle, zero background iowait wakeups, gentle UI touch response, and
 *     automatic full-speed unlock on sustained heavy bursts/benchmarks.
 *   - gaming_mode=1 (Gaming): V^2*f-aware sweet-spot & headroom (saves power
 *     and slows heat-up during steady gameplay; unlocks 100% peak only on
 *     sustained >=90% saturation below 41.5 C with smooth ramp-back), smooth
 *     directional EMA to prevent inter-frame jitter, and a continuous blended
 *     smooth/ease-out thermal PI + die feedforward controller holding 42.0 C
 *     (tolerance max 43.0 C) with zero panic cliffs and 0% trim below 40.8 C.
 *
 * Author: Steambot12
 */

#define pr_fmt(fmt) "vorpal: " fmt

#include <linux/atomic.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#ifdef CONFIG_INPUT
#include <linux/input.h>
#endif
#include <linux/irq_work.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/percpu.h>
#include <linux/power_supply.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/sched/cpufreq.h>
#include <linux/sched/rt.h>
#include <linux/sched/topology.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/thermal.h>
#include <linux/types.h>
#include <linux/version.h>
#include <linux/workqueue.h>
#include <uapi/linux/sched/types.h>

#define CREATE_TRACE_POINTS
#include <trace/events/vorpal.h>

#define CPUFREQ_VORPAL_NAME		"vorpal"
#define CPUFREQ_VORPAL_VERSION		"3.0"

#ifndef SCHED_FLAG_SUGOV
#define SCHED_FLAG_SUGOV		0x10000000
#endif

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 6, 0)
enum cpu_util_type {
	FREQUENCY_UTIL,
	ENERGY_UTIL,
};
extern unsigned long sched_cpu_util(int cpu);
extern unsigned long effective_cpu_util(int cpu, unsigned long util_cfs,
					enum cpu_util_type type,
					struct task_struct *p);
#else
/* Weak GKI 5.10 sched hooks (optional; falls back cleanly to schedutil_cpu_util) */
extern void rfx_get_util_gki510(int cpu, unsigned long boost,
				unsigned long *util, unsigned long *bwmin) __attribute__((weak));
extern bool rfx_dl_bw_exceeded_gki510(int cpu, unsigned long bwmin) __attribute__((weak));
extern bool rfx_cpu_has_rt_gki510(int cpu) __attribute__((weak));
extern int rfx_setattr_sugov_gki510(struct task_struct *t) __attribute__((weak));

enum schedutil_type {
	FREQUENCY_UTIL,
	ENERGY_UTIL,
};
extern unsigned long schedutil_cpu_util(int cpu, unsigned long util_cfs,
					unsigned long max, enum schedutil_type type,
					struct task_struct *p);
#endif

/* ---------- Daily profile (gaming_mode=0) ---------- */
#define VP_D_LITTLE_RATE_US		2000
#define VP_D_BIG_RATE_US		2000
#define VP_D_UP_US			500
#define VP_D_PRIME_UP_US		1000
#define VP_D_LITTLE_DOWN_US		4000
#define VP_D_BIG_DOWN_US		6000

#define VP_D_IDLE_EVAL_US		16000
#define VP_D_BIG_IDLE_EVAL_US		40000
#define VP_D_LIGHT_EVAL_US		4000
#define VP_D_TOUCH_MS			160

#define VP_D_LITTLE_TOUCH_FLOOR_PCT	24
#define VP_D_BIG_TOUCH_FLOOR_PCT	20
#define VP_D_LITTLE_CAP_PCT		62
#define VP_D_LITTLE_IDLE_CAP_PCT	46
#define VP_D_BIG_CAP_PCT		68
#define VP_D_BIG_IDLE_CAP_PCT		46
#define VP_D_PRIME_CAP_PCT		52
#define VP_D_PRIME_IDLE_CAP_PCT		36

#define VP_D_BURST_UTIL_PCT		82
#define VP_D_BURST_EVALS		3
#define VP_D_ENERGY_UNDER_PCT		6
#define VP_D_ENERGY_TOUCH_UNDER_PCT	3

#define VP_D_PARK_ENTER_EVALS		3
#define VP_D_LITTLE_PARK_PCT		10
#define VP_D_BIG_PARK_PCT		10
#define VP_D_BIG_UNPARK_PCT		18
#define VP_D_PRIME_UNPARK_PCT		24

/* ---------- Gaming profile (gaming_mode=1) ---------- */
#define VP_G_RATE_US			1000
#define VP_G_DOWN_US			32000
#define VP_G_MIN_SAMPLE_US		32000
#define VP_G_TOUCH_MS			160

/*
 * Smart V^2*f headroom:
 *   - +12% below 70% util for crisp frame-time stability
 *   - Smoothly tapers +12% -> +4% across 70..94% util (avoids Vmax heat waste)
 *   - Reaches 100% clock at >=94% genuine demand (full benchmark peak)
 */
#define VP_G_HR_GATE_PCT		12
#define VP_G_HR_BASE_PCT		12
#define VP_G_HR_MIN_PCT			4
#define VP_G_HR_TAPER_START_PCT		70
#define VP_G_SAT_PCT			94

/* Battle-balanced V^2*f sweet-spot cap slows 37->42 C heat-up while keeping
 * Big (A710 render/physics) strong and Prime/Little off the steep voltage knee.
 * Sustained CPU saturation (>=92% util, e.g. Throttle Test / Geekbench) unlocks
 * 100% base_cap up to 42.0 C batt / 94 C die so the smooth linear thermal curve
 * handles heat gently without a sudden 22% drop cliff at 39.8 C. */
#define VP_G_SWEET_CAP_PRIME_PCT	78
#define VP_G_SWEET_CAP_BIG_PCT		86
#define VP_G_SWEET_CAP_LITTLE_PCT	78
#define VP_G_SWEET_FALL_MS		200
#define VP_G_BENCH_UTIL_PCT		92
#define VP_G_BENCH_EVALS		3
#define VP_G_BENCH_TEMP_MAX_MC		42000	/* Keep full base_cap up to 42.0 C (no 39.8 C cliff) */
#define VP_G_BENCH_TEMP_HYST_MC		43000	/* Calm hysteresis band prevents wave cycling */
#define VP_G_BENCH_DIE_MAX_MC		94000	/* Allow sustained multi-core test below 94 C die */

/* Light adaptive cruise only when load is actually active (zero menu waste) */
#define VP_G_CRUISE_ARM_PCT		24
#define VP_G_CRUISE_HOLD_NS		(120 * NSEC_PER_MSEC)
#define VP_G_CRUISE_STEP_NS		(32 * NSEC_PER_MSEC)
#define VP_G_CRUISE_DEADBAND_PCT	6

/* Render / battle stabilization: holds a smooth dynamic floor only during
 * sustained multi-frame battle+rendering demand (zero static lobby floor). */
#define VP_G_RENDER_ENTER_PCT		55
#define VP_G_RENDER_EXIT_PCT		42
#define VP_G_RENDER_ENTER_EVALS		4
#define VP_G_RENDER_EXIT_EVALS		3

/* ---------- Thermal PI + blended smooth curve (gaming_mode=1) ---------- */
#define VP_TEMP_VALID_MIN_MC		(-20000)
#define VP_TEMP_VALID_MAX_MC		80000
#define VP_DIE_VALID_MAX_MC		125000

#define VP_THERM_D_POLL_MS		10000
#define VP_THERM_D_IDLE_POLL_MS		45000
#define VP_THERM_G_POLL_MS		1000
#define VP_THERM_G_HOT_POLL_MS		250

#define VP_T_START_MC			38000	/* Early gentle taper slows 37->42 C climb */
#define VP_T_FULL_MC			42200	/* Smooth linear ramp across 4.2 C to 42.2 C */
#define VP_T_HOLD_MC			41200	/* Lock steady load <= 42 C (no 45 C overshoot) */
#define VP_T_HOLD_DB_MC			200	/* +-0.20 C calm deadband */
#define VP_T_INT_RESET_MC		37800	/* Snap-up only when cool (batt < 37.8 C & die < 78 C) */
#define VP_T_SNAP_MC			43200
#define VP_T_CHARGE_START_MC		39500
#define VP_T_CHARGE_FULL_MC		41200
#define VP_T_CHARGE_BIAS_MC		350

/* Battle-balanced max thermal trim off sweet_cap (78/86/78%): keeps late-game
 * floors strong (Prime ~68.6%, Big ~74.8%, Little ~67.1%) instead of choking
 * Prime to 63.8% during heavy battle+rendering. */
#define VP_TRIM_MAX_PRIME_PCT		12
#define VP_TRIM_MAX_BIG_PCT		13
#define VP_TRIM_MAX_LITTLE_PCT		14
#define VP_INT_MAX_PCT			5

/* Early die feedforward (78-90 C, up to 7% trim, gated >= 37.5 C batt)
 * catches hotspot surges before battery NTC races from 37 to 45 C. */
#define VP_DIE_GATE_BATT_MC		37500
#define VP_DIE_START_MC			78000
#define VP_DIE_FULL_MC			90000
#define VP_DIE_MAX_TRIM_PCT		7

/* Asymmetric thermal slew: responsive fall (1%/600ms), slow rise (1%/2.5s)
 * stops 45 C thermal inertia overshoot while eliminating wobble/sawtooth. */
#define VP_CAP_FALL_SLEW_MS		600
#define VP_CAP_RISE_SLEW_MS		2500
#define VP_CAP_OPP_HYST_PCT		3	/* Single-OPP hyst (~87 MHz) stops stair-step spikes */

/* policy->max rise filter (prevents mi_thermald toggle whip-sawing) */
#define VP_CEIL_RISE_MS_GAMING		100
#define VP_CEIL_RISE_MS_DAILY		2
#define VP_CEIL_FALL_DWELL_NS		(300 * NSEC_PER_MSEC)
#define VP_CEIL_FALL_BYPASS_PCT		25

/* Directional EMA parameters (instant rise, smooth exponential decay) */
#define VP_EMA_PERIOD_NS		250000
#define VP_EMA_GAMING_DIV		128	/* tau ~32ms (crisp battle response, less heat stickiness) */
#define VP_EMA_DAILY_DIV		12	/* tau ~3.0ms (jitter-free UI) */
#define VP_EMA_MAX_STEPS		40

#define IOWAIT_BOOST_MIN		(SCHED_CAPACITY_SCALE / 8)

/* ---------- Global state ---------- */
static atomic_t vp_gaming = ATOMIC_INIT(0);
static atomic64_t vp_input_ts = ATOMIC64_INIT(0);
static atomic64_t vp_press_ts = ATOMIC64_INIT(0);
static atomic_t vp_finger_down = ATOMIC_INIT(0);

static atomic_t vp_therm_allow = ATOMIC_INIT(1);
static atomic_t vp_temp_valid = ATOMIC_INIT(0);
static atomic_t vp_dev_temp_mc = ATOMIC_INIT(0);
static atomic_t vp_die_temp_mc = ATOMIC_INIT(0);
static atomic_t vp_therm_int_q10 = ATOMIC_INIT(0);
static atomic_t vp_charging = ATOMIC_INIT(0);
static u64 vp_therm_last_ns;
static const char *vp_batt_zone_name;
static const char *vp_die_zone_name;

static const char * const vp_batt_zones[] = {
	"battery", "batt-therm", "battery-therm", "bms",
	"mtktsbattery", "skin-therm", "skin_therm", "quiet-therm", "ap_ntc",
};

static const char * const vp_die_zones[] = {
	"cpu-0-0", "cpu_therm", "gpuss-0", "cpuss-0",
	"cpu-0-1", "cpu-1-0", "mtktscpu", "soc_max",
};

static LIST_HEAD(vp_policy_list);
static DEFINE_SPINLOCK(vp_policy_list_lock);
static atomic_t vp_active_policies = ATOMIC_INIT(0);
static DEFINE_MUTEX(vp_gaming_lock);

static inline bool vp_gaming_on(void)
{
	return atomic_read(&vp_gaming) != 0;
}

static inline u64 vp_elapsed(u64 now, u64 then)
{
	s64 d = (s64)(now - then);

	return d > 0 ? (u64)d : 0;
}

static inline unsigned int vp_pct(unsigned int val, unsigned int pct)
{
	return (unsigned int)((u64)val * pct / 100U);
}

static inline bool vp_touch_active(u64 now, unsigned int window_ms)
{
	u64 ts = (u64)atomic64_read(&vp_input_ts);

	return (ts && vp_elapsed(now, ts) < (u64)window_ms * NSEC_PER_MSEC) ||
	       atomic_read(&vp_finger_down) > 0;
}

static inline bool vp_press_fresh(u64 now, u64 last_eval)
{
	u64 ts = (u64)atomic64_read(&vp_press_ts);

	return ts && (s64)(ts - last_eval) > 0 &&
	       vp_elapsed(now, last_eval) >= NSEC_PER_MSEC;
}

static inline int vp_eff_temp_mc(void)
{
	int t = atomic_read(&vp_dev_temp_mc);

	if (t > VP_T_CHARGE_START_MC && atomic_read(&vp_charging)) {
		if (t >= VP_T_CHARGE_FULL_MC)
			t += VP_T_CHARGE_BIAS_MC;
		else
			t += (t - VP_T_CHARGE_START_MC) * VP_T_CHARGE_BIAS_MC /
			     (VP_T_CHARGE_FULL_MC - VP_T_CHARGE_START_MC);
	}
	return t;
}

/* ---------- Thermal monitor ---------- */
static void vp_therm_poll_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(vp_therm_work, vp_therm_poll_fn);
static DECLARE_DEFERRABLE_WORK(vp_therm_idle_work, vp_therm_poll_fn);

static bool vp_read_psy_temp(const char *name, int *out_mc)
{
	struct power_supply *psy;
	union power_supply_propval val;
	int mc;

	psy = power_supply_get_by_name(name);
	if (!psy)
		return false;
	if (power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val)) {
		power_supply_put(psy);
		return false;
	}
	power_supply_put(psy);

	mc = val.intval * 100;
	if (mc < VP_TEMP_VALID_MIN_MC || mc > VP_TEMP_VALID_MAX_MC)
		return false;
	*out_mc = mc;
	return true;
}

static bool vp_read_zone_temp(const char *name, int *out_mc, int max_mc)
{
	struct thermal_zone_device *tz;
	int mc = 0;

	tz = thermal_zone_get_zone_by_name(name);
	if (IS_ERR_OR_NULL(tz) || thermal_zone_get_temp(tz, &mc))
		return false;
	if (mc < VP_TEMP_VALID_MIN_MC || mc > max_mc)
		return false;
	*out_mc = mc;
	return true;
}

static bool vp_read_cached_zone(const char **cache, const char * const *list,
				int n, int *out_mc, int max_mc)
{
	const char *name = READ_ONCE(*cache);
	int i;

	if (name) {
		if (vp_read_zone_temp(name, out_mc, max_mc))
			return true;
		WRITE_ONCE(*cache, NULL);
	}
	for (i = 0; i < n; i++) {
		if (vp_read_zone_temp(list[i], out_mc, max_mc)) {
			WRITE_ONCE(*cache, list[i]);
			return true;
		}
	}
	return false;
}

static void vp_therm_poll_fn(struct work_struct *work)
{
	int batt_mc = 0, die_mc = 0, eff_mc = 0;
	bool batt_ok, die_ok = false;
	bool gaming = vp_gaming_on();
	unsigned int poll_ms;

	if (!atomic_read(&vp_active_policies))
		return;

	batt_ok = vp_read_psy_temp("battery", &batt_mc) ||
		  vp_read_psy_temp("bms", &batt_mc);
	if (batt_ok)
		WRITE_ONCE(vp_batt_zone_name, NULL);
	else
		batt_ok = vp_read_cached_zone(&vp_batt_zone_name, vp_batt_zones,
					      ARRAY_SIZE(vp_batt_zones),
					      &batt_mc, VP_TEMP_VALID_MAX_MC);

	if (gaming)
		die_ok = vp_read_cached_zone(&vp_die_zone_name, vp_die_zones,
					     ARRAY_SIZE(vp_die_zones),
					     &die_mc, VP_DIE_VALID_MAX_MC);
	else
		WRITE_ONCE(vp_die_zone_name, NULL);

	if (gaming && die_ok) {
		int prev_d = atomic_read(&vp_die_temp_mc);
		int filt_d = !prev_d ? die_mc :
			     (die_mc > prev_d ?
			      (prev_d * 7 + die_mc) / 8 :
			      (prev_d * 11 + die_mc) / 12);
		atomic_set(&vp_die_temp_mc, filt_d);
	} else {
		atomic_set(&vp_die_temp_mc, 0);
	}

	atomic_set(&vp_charging, power_supply_is_system_supplied() > 0 ? 1 : 0);

	if (batt_ok) {
		u64 now = sched_clock();
		u64 prev_ns = READ_ONCE(vp_therm_last_ns);
		unsigned int dt_ms = prev_ns ?
			(unsigned int)clamp_t(u64, vp_elapsed(now, prev_ns) / NSEC_PER_MSEC,
					      250ULL, 2000ULL) : 1000U;
		bool had = atomic_read(&vp_temp_valid) != 0;
		int prev = atomic_read(&vp_dev_temp_mc);
		int filt;
		int int_q10 = atomic_read(&vp_therm_int_q10);
		const int int_max = VP_INT_MAX_PCT << 10;

		WRITE_ONCE(vp_therm_last_ns, now);

		/* Asymmetric EMA: 3:1 rise calms ADC jitter, 5:1 fall stays smooth */
		if (!had)
			filt = batt_mc;
		else if (batt_mc > prev)
			filt = (batt_mc >= VP_T_SNAP_MC || batt_mc - prev >= 1500) ?
			       batt_mc : (prev * 3 + batt_mc) / 4;
		else
			filt = (prev * 5 + batt_mc) / 6;

		atomic_set(&vp_dev_temp_mc, filt);
		atomic_set(&vp_temp_valid, 1);
		eff_mc = vp_eff_temp_mc();

		/* Clean anti-windup PI integral around 42.0 C +- 0.20 C */
		if (eff_mc > VP_T_HOLD_MC + VP_T_HOLD_DB_MC) {
			unsigned int rate = (eff_mc >= VP_T_HOLD_MC + 600) ?
					    460U : 225U; /* ~0.45 / 0.22 %/s */

			if (int_q10 < int_max)
				int_q10 += (int)((rate * dt_ms) / 1000U);
		} else if (eff_mc < VP_T_HOLD_MC - VP_T_HOLD_DB_MC) {
			if (eff_mc < VP_T_INT_RESET_MC)
				int_q10 = 0;
			else
				int_q10 -= (int)((286U * dt_ms) / 1000U); /* ~0.28 %/s */
		}
		atomic_set(&vp_therm_int_q10, clamp(int_q10, 0, int_max));
	} else {
		atomic_set(&vp_temp_valid, 0);
		atomic_set(&vp_dev_temp_mc, 0);
		atomic_set(&vp_therm_int_q10, 0);
	}

	if (!gaming) {
		if (eff_mc >= VP_T_START_MC)
			poll_ms = 3000;
		else if (vp_touch_active(sched_clock(), 5000))
			poll_ms = VP_THERM_D_POLL_MS;
		else
			poll_ms = VP_THERM_D_IDLE_POLL_MS;
	} else {
		poll_ms = (eff_mc >= 39500) ? VP_THERM_G_HOT_POLL_MS : VP_THERM_G_POLL_MS;
	}

	if (atomic_read(&vp_therm_allow) && atomic_read(&vp_active_policies) > 0) {
		if (gaming || eff_mc >= VP_T_START_MC) {
			cancel_delayed_work(&vp_therm_idle_work);
			mod_delayed_work(system_power_efficient_wq,
					 &vp_therm_work, msecs_to_jiffies(poll_ms));
		} else {
			cancel_delayed_work(&vp_therm_work);
			mod_delayed_work(system_power_efficient_wq,
					 &vp_therm_idle_work, msecs_to_jiffies(poll_ms));
		}
	}
}

static void vp_therm_start(void)
{
	if (!atomic_read(&vp_therm_allow) || !atomic_read(&vp_active_policies))
		return;
	if (vp_gaming_on()) {
		cancel_delayed_work(&vp_therm_idle_work);
		mod_delayed_work(system_power_efficient_wq, &vp_therm_work, 0);
	} else {
		cancel_delayed_work(&vp_therm_work);
		mod_delayed_work(system_power_efficient_wq, &vp_therm_idle_work, 0);
	}
}

static void vp_therm_stop(void)
{
	cancel_delayed_work_sync(&vp_therm_work);
	cancel_delayed_work_sync(&vp_therm_idle_work);
	WRITE_ONCE(vp_therm_last_ns, 0);
	WRITE_ONCE(vp_batt_zone_name, NULL);
	WRITE_ONCE(vp_die_zone_name, NULL);
	atomic_set(&vp_temp_valid, 0);
	atomic_set(&vp_dev_temp_mc, 0);
	atomic_set(&vp_die_temp_mc, 0);
	atomic_set(&vp_therm_int_q10, 0);
	atomic_set(&vp_charging, 0);
}

/* ---------- Data structures ---------- */
struct vp_tunables {
	struct gov_attr_set attr_set;
	unsigned int rate_limit_us;
	unsigned int up_rate_limit_us;
	unsigned int down_rate_limit_us;
};

struct vp_policy {
	struct cpufreq_policy *policy;
	struct vp_tunables *tunables;
	struct list_head tunables_hook;
	struct list_head gov_node;

	raw_spinlock_t lock;

	u64 last_up_ns;
	u64 last_down_ns;
	u64 last_eval_ns;
	s64 eval_delay_ns;
	s64 up_delay_ns;
	s64 down_delay_ns;
	s64 min_sample_ns;

	unsigned int next_freq;
	unsigned int cached_raw_freq;
	unsigned int pending_raw_freq;
	unsigned int max_seen;
	unsigned int last_fceil;

	/* Directional EMA */
	unsigned long filt_util;
	u64 last_ema_ns;

	/* Gaming thermal & cruise state */
	unsigned int raw_eff_cap;
	u64 raw_eff_cap_ns;
	unsigned int last_eff_cap;
	unsigned int sweet_eff_cap;
	u64 sweet_eff_cap_ns;
	unsigned int ceil_rise_pct;
	u64 ceil_rise_ns;
	u64 ceil_fall_ns;
	unsigned int cruise_freq;
	u64 cruise_end_ns;

	/* Render / battle stabilization state */
	unsigned int render_floor_freq;
	unsigned int render_enter_cnt;
	unsigned int render_exit_cnt;
	bool render_active;

	/* Daily idle/park & burst unlock */
	bool parked;
	unsigned int park_cnt;
	unsigned int burst_cnt;

	/* Deferred switch worker */
	struct irq_work irq_work;
	struct kthread_work work;
	struct mutex work_lock;
	struct kthread_worker worker;
	struct task_struct *thread;
	bool work_in_progress;

	bool limits_changed;
	bool need_freq_update;
	bool is_little;
	bool is_prime;
	bool gaming_attr;

	/* Trace fields */
	unsigned int dbg_demand_pct;
	unsigned int dbg_fceil_pct;
};

struct vp_cpu {
	struct update_util_data hook;
	struct vp_policy *vp;
	unsigned int cpu;
	unsigned long util;
	unsigned long bwmin;
	unsigned int iowait_boost;
	bool iowait_pending;
	u64 last_update;
};

static DEFINE_PER_CPU(struct vp_cpu, vp_cpu);
static struct vp_tunables *vp_global_tunables;
static DEFINE_MUTEX(vp_global_tunables_lock);
static struct cpufreq_governor vorpal_gov;

static inline struct vp_tunables *to_vp_tunables(struct gov_attr_set *a)
{
	return container_of(a, struct vp_tunables, attr_set);
}

/* ---------- Topology classification ---------- */
static void vp_classify_cap(unsigned long cap, bool *is_little, bool *is_prime)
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

	*is_little = (n >= 2 && cap == min_c && min_c < max_c);
	*is_prime = (n >= 3 && cap == max_c);
}

/* ---------- Math helpers ---------- */
static unsigned long vp_ema(unsigned long old, unsigned long val, u64 now,
			    u64 *last_ns, bool gaming)
{
	u64 delta, reset_ns;
	unsigned int steps, max_steps, div;

	if (!old || val >= old) {
		*last_ns = now;
		return val;
	}
	if (unlikely(!*last_ns))
		*last_ns = now - VP_EMA_PERIOD_NS;

	delta = vp_elapsed(now, *last_ns);
	reset_ns = (u64)(gaming ? 200 : 12) * NSEC_PER_MSEC;
	if (delta >= reset_ns) {
		*last_ns = now;
		return val;
	}

	max_steps = gaming ? VP_EMA_MAX_STEPS : 64;
	steps = (unsigned int)min_t(u64, delta / VP_EMA_PERIOD_NS, max_steps);
	if (!steps)
		return old;

	*last_ns = (steps < max_steps) ? (*last_ns + (u64)steps * VP_EMA_PERIOD_NS) : now;
	div = gaming ? VP_EMA_GAMING_DIV : VP_EMA_DAILY_DIV;

	while (steps--) {
		unsigned long diff = old - val;

		if (!diff)
			break;
		old -= max_t(unsigned long, diff / div, 1);
	}
	return max(old, val);
}

/*
 * Smooth linear thermal curve in Q10 fixed-point (% * 1024) across 40.0..43.0 C.
 * Unlike ease-out (1.5x initial slope), linear avoids any sudden dive at
 * VP_T_START_MC and overlaps cleanly with sweet_cap (82/85/86%) for a flat line.
 */
static unsigned int vp_blend_trim_q10(int temp_mc, unsigned int max_trim_pct)
{
	u64 x_q10;

	if (temp_mc <= VP_T_START_MC)
		return 0;
	if (temp_mc >= VP_T_FULL_MC)
		return max_trim_pct << 10;

	x_q10 = ((u64)(temp_mc - VP_T_START_MC) << 10) /
		(VP_T_FULL_MC - VP_T_START_MC);

	return (unsigned int)((u64)max_trim_pct * x_q10);
}

static unsigned int vp_thermal_headroom_pct(struct vp_policy *p,
					    unsigned long max_cap,
					    unsigned int *baseline,
					    bool gaming)
{
	struct cpufreq_policy *pol = p->policy;
	unsigned int pmax = READ_ONCE(pol->max);
	unsigned int press_pct = 100, clamp_pct = 100;
	unsigned long press;

	if (pmax > p->max_seen)
		p->max_seen = pmax;
	*baseline = pol->cpuinfo.max_freq ? pol->cpuinfo.max_freq :
		    (p->max_seen ? p->max_seen : pmax);

	press = (gaming || p->burst_cnt >= VP_D_BURST_EVALS) ?
		0 : arch_scale_thermal_pressure(cpumask_first(pol->related_cpus));
	if (max_cap && press) {
		if (press >= max_cap) {
			press_pct = 0;
		} else {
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
		clamp_pct = (unsigned int)(((u64)pmax * 100 + *baseline - 1) / *baseline);

	return min(press_pct, clamp_pct);
}

static unsigned int vp_ceil_filter(struct vp_policy *p, unsigned int pct,
				   u64 now, bool gaming)
{
	u64 step_ns = (u64)(gaming ? VP_CEIL_RISE_MS_GAMING : VP_CEIL_RISE_MS_DAILY) *
		      NSEC_PER_MSEC;
	u64 steps;

	if (pct <= p->ceil_rise_pct) {
		if (pct == p->ceil_rise_pct) {
			p->ceil_fall_ns = 0;
			return pct;
		}
		if (p->ceil_rise_pct - pct >= VP_CEIL_FALL_BYPASS_PCT) {
			p->ceil_rise_pct = pct;
			p->ceil_rise_ns = now;
			p->ceil_fall_ns = 0;
			return pct;
		}
		if (!p->ceil_fall_ns)
			p->ceil_fall_ns = now;
		if (vp_elapsed(now, p->ceil_fall_ns) < VP_CEIL_FALL_DWELL_NS)
			return p->ceil_rise_pct;
		p->ceil_rise_pct = pct;
		p->ceil_rise_ns = now;
		p->ceil_fall_ns = 0;
		return pct;
	}

	p->ceil_fall_ns = 0;
	steps = vp_elapsed(now, p->ceil_rise_ns) / step_ns;
	if (!steps)
		return p->ceil_rise_pct;

	if (!gaming)
		steps *= 2;
	if (steps >= pct - p->ceil_rise_pct) {
		p->ceil_rise_pct = pct;
		p->ceil_rise_ns = now;
	} else {
		p->ceil_rise_pct += (unsigned int)steps;
		p->ceil_rise_ns += gaming ? steps * step_ns : (steps >> 1) * step_ns;
	}
	return p->ceil_rise_pct;
}

static unsigned int vp_eff_cap(struct vp_policy *p, unsigned int fmin,
			       unsigned int fmax, unsigned int fceil,
			       unsigned int sweet_cap, u64 now)
{
	struct cpufreq_policy *pol = p->policy;
	int temp_mc = vp_eff_temp_mc();
	int die_mc = atomic_read(&vp_die_temp_mc);
	unsigned int max_trim_pct, trim_q10, int_q10, die_q10 = 0;
	unsigned int pct_q10, base_cap, target_cap, eff_cap;
	u64 fall_ns = (u64)VP_CAP_FALL_SLEW_MS * NSEC_PER_MSEC;
	u64 rise_ns = (u64)VP_CAP_RISE_SLEW_MS * NSEC_PER_MSEC;

	max_trim_pct = p->is_prime ? VP_TRIM_MAX_PRIME_PCT :
		       (p->is_little ? VP_TRIM_MAX_LITTLE_PCT : VP_TRIM_MAX_BIG_PCT);

	trim_q10 = vp_blend_trim_q10(temp_mc, max_trim_pct);
	int_q10 = (unsigned int)atomic_read(&vp_therm_int_q10);

	if (temp_mc >= VP_DIE_GATE_BATT_MC && die_mc >= VP_DIE_START_MC) {
		die_q10 = (unsigned int)(((u64)(die_mc - VP_DIE_START_MC) *
					  ((u64)VP_DIE_MAX_TRIM_PCT << 10)) /
					 (VP_DIE_FULL_MC - VP_DIE_START_MC));
		die_q10 = min_t(unsigned int, die_q10, VP_DIE_MAX_TRIM_PCT << 10);
	}

	if (p->is_little)
		trim_q10 += ((int_q10 * 7U) / 10U) + (die_q10 >> 1);
	else if (p->is_prime)
		trim_q10 += int_q10 + die_q10;
	else
		trim_q10 += ((int_q10 * 9U) / 10U) + ((die_q10 * 85U) / 100U);

	trim_q10 = min_t(unsigned int, trim_q10, max_trim_pct << 10);
	pct_q10 = (100U << 10) - trim_q10;
	/*
	 * Apply thermal trim directly off sweet_cap during steady gameplay so
	 * throttling starts immediately at VP_T_START_MC with zero dead-zone
	 * (prevents 45 C thermal inertia overshoot). When bench_unlock is active
	 * (sweet_cap == 0), base_cap is full fceil.
	 */
	base_cap = sweet_cap ? min(fceil, sweet_cap) : fceil;
	target_cap = min(fceil, (unsigned int)(((u64)base_cap * pct_q10) >> 10) / 100U);

	/* Smooth time-normalized thermal slew (1%/600ms fall, 1%/2500ms rise) */
	if (!p->raw_eff_cap || !p->raw_eff_cap_ns) {
		p->raw_eff_cap = target_cap;
		p->raw_eff_cap_ns = now;
	} else if (target_cap < p->raw_eff_cap) {
		u64 steps = vp_elapsed(now, p->raw_eff_cap_ns) / fall_ns;

		if (steps) {
			u64 drop = steps * vp_pct(fmax, 1);

			if (drop >= p->raw_eff_cap - target_cap) {
				p->raw_eff_cap = target_cap;
				p->raw_eff_cap_ns = now;
			} else {
				p->raw_eff_cap -= (unsigned int)drop;
				p->raw_eff_cap_ns += steps * fall_ns;
			}
		}
	} else if (target_cap > p->raw_eff_cap) {
		if ((!sweet_cap && !trim_q10) ||
		    (temp_mc < VP_T_INT_RESET_MC && die_mc < VP_DIE_START_MC)) {
			/* Snap up immediately for cool benchmark unlock or when
			 * genuinely cool (batt < 38.5 C & die < 82 C). */
			p->raw_eff_cap = target_cap;
			p->raw_eff_cap_ns = now;
		} else {
			u64 steps = vp_elapsed(now, p->raw_eff_cap_ns) / rise_ns;

			if (steps) {
				u64 rise = steps * vp_pct(fmax, 1);

				if (rise >= target_cap - p->raw_eff_cap) {
					p->raw_eff_cap = target_cap;
					p->raw_eff_cap_ns = now;
				} else {
					p->raw_eff_cap += (unsigned int)rise;
					p->raw_eff_cap_ns += steps * rise_ns;
				}
			}
		}
	} else {
		p->raw_eff_cap_ns = now;
	}

	eff_cap = clamp(min(p->raw_eff_cap, fceil), fmin, fceil);

	/* OPP quantization: nearest OPP (CPUFREQ_RELATION_C) avoids losing
	 * an extra 4-7% clock to round-down, with 5% hysteresis deadband. */
	if (pol->freq_table && eff_cap < fceil && eff_cap < vp_pct(fmax, 98)) {
		unsigned int rel = CPUFREQ_RELATION_C;
		int idx = cpufreq_frequency_table_target(pol, eff_cap, rel);

		if (idx >= 0) {
			unsigned int qcap = pol->freq_table[idx].frequency;
			unsigned int prev = p->last_eff_cap;
			unsigned int hyst = vp_pct(fmax, VP_CAP_OPP_HYST_PCT);

			if (qcap >= fmin && qcap <= fceil &&
			    (rel == CPUFREQ_RELATION_C || qcap <= eff_cap)) {
				if (prev >= fmin && prev <= fceil && prev != qcap &&
				    temp_mc >= VP_T_INT_RESET_MC) {
					if (qcap > prev && eff_cap < prev + hyst)
						qcap = prev;
					else if (qcap < prev && eff_cap + hyst > prev)
						qcap = prev;
				}
				eff_cap = qcap;
			}
		}
	}
	p->last_eff_cap = eff_cap;
	if (!sweet_cap) {
		p->sweet_eff_cap = 0;
		p->sweet_eff_cap_ns = 0;
	} else if (eff_cap > sweet_cap) {
		u64 s_fall_ns = (u64)VP_G_SWEET_FALL_MS * NSEC_PER_MSEC;

		if (!p->sweet_eff_cap || !p->sweet_eff_cap_ns) {
			p->sweet_eff_cap = max(p->next_freq ? p->next_freq : eff_cap,
					       sweet_cap);
			p->sweet_eff_cap_ns = now;
		} else if (p->sweet_eff_cap > sweet_cap) {
			u64 steps = vp_elapsed(now, p->sweet_eff_cap_ns) / s_fall_ns;

			if (steps) {
				u64 drop = steps * vp_pct(fmax, 1);

				if (drop >= p->sweet_eff_cap - sweet_cap) {
					p->sweet_eff_cap = sweet_cap;
					p->sweet_eff_cap_ns = now;
				} else {
					p->sweet_eff_cap -= (unsigned int)drop;
					p->sweet_eff_cap_ns += steps * s_fall_ns;
				}
			}
		}
		eff_cap = clamp(min(eff_cap, p->sweet_eff_cap), fmin, fceil);
	} else {
		p->sweet_eff_cap = sweet_cap;
		p->sweet_eff_cap_ns = now;
	}
	return eff_cap;
}

static unsigned long vp_apply_headroom(unsigned long util, unsigned long max_cap,
				       bool gaming, bool little)
{
	unsigned int upct;

	if (!max_cap || util >= max_cap)
		return max_cap;

	upct = (unsigned int)(util * 100U / max_cap);

	if (gaming) {
		unsigned int hr;

		if (upct >= VP_G_SAT_PCT)
			return max_cap;
		if (upct <= VP_G_HR_GATE_PCT)
			return util;
		if (upct < VP_G_HR_TAPER_START_PCT)
			hr = VP_G_HR_BASE_PCT;
		else
			hr = VP_G_HR_BASE_PCT -
			     (VP_G_HR_BASE_PCT - VP_G_HR_MIN_PCT) *
			     (upct - VP_G_HR_TAPER_START_PCT) /
			     (VP_G_SAT_PCT - VP_G_HR_TAPER_START_PCT);
		return min(util + util * hr / 100U, max_cap);
	}

	/* Daily: clean modest headroom only above idle gate */
	{
		unsigned int gate = little ? 18U : 20U;

		if (upct >= 92U)
			return max_cap;
		if (upct <= gate)
			return util;
		return min(util + (unsigned long)(((u64)max_cap * 12U *
						   (upct - gate)) /
						  ((100U - gate) * 100U)),
			   max_cap);
	}
}

/* ---------- Frequency target selection ---------- */
static unsigned int vp_target_freq(struct vp_policy *p, unsigned long util,
				   unsigned long raw_util, unsigned long max_cap,
				   u64 now, bool gaming)
{
	struct cpufreq_policy *pol = p->policy;
	unsigned int fmin = max(pol->cpuinfo.min_freq, READ_ONCE(pol->min));
	unsigned int fmax, fceil, fceil_pct, filt_pct, freq;
	unsigned int demand_pct, raw_pct;
	bool touch;

	if (unlikely(!pol->cpuinfo.max_freq || !max_cap))
		return pol->cur;

	fceil_pct = vp_thermal_headroom_pct(p, max_cap, &fmax, gaming);
	if (unlikely(!fmax))
		return pol->cur;
	if (fmin > fmax)
		fmin = fmax;

	demand_pct = (unsigned int)(util * 100U / max_cap);
	raw_pct = (unsigned int)(raw_util * 100U / max_cap);
	p->dbg_demand_pct = demand_pct;
	p->dbg_fceil_pct = fceil_pct;

	filt_pct = vp_ceil_filter(p, fceil_pct, now, gaming);
	fceil = clamp(vp_pct(fmax, filt_pct), fmin, fmax);
	p->last_fceil = fceil;

	util = vp_apply_headroom(util, max_cap, gaming, p->is_little);
	freq = (unsigned int)((u64)pol->cpuinfo.max_freq * util / max_cap);
	freq = clamp(freq, fmin, fceil);

	if (gaming) {
		unsigned int sweet_pct = p->is_prime ? VP_G_SWEET_CAP_PRIME_PCT :
					 (p->is_little ? VP_G_SWEET_CAP_LITTLE_PCT :
							 VP_G_SWEET_CAP_BIG_PCT);
		unsigned int sweet_cap = vp_pct(fmax, sweet_pct);
		unsigned int eff_cap;
		unsigned int fl = fmin;
		int temp_mc = vp_eff_temp_mc();
		int die_mc = atomic_read(&vp_die_temp_mc);
		bool bench_unlock;

		/*
		 * Keep steady gameplay on the V^2*f sweet-spot (X2-lean, A710/A510-strong)
		 * while unlocking full 100% peak clocks only for cool sustained CPU
		 * benchmarks (batt < 40.0 C, die < 84.0 C) with smooth ramp-back.
		 */
		if (raw_pct >= VP_G_BENCH_UTIL_PCT &&
		    temp_mc < VP_G_BENCH_TEMP_MAX_MC &&
		    die_mc < VP_G_BENCH_DIE_MAX_MC) {
			if (p->burst_cnt < VP_G_BENCH_EVALS)
				p->burst_cnt++;
		} else if (raw_pct < 72U || temp_mc >= VP_G_BENCH_TEMP_HYST_MC ||
			   die_mc >= VP_G_BENCH_DIE_MAX_MC + 4000) {
			p->burst_cnt = 0;
		}
		bench_unlock = (p->burst_cnt >= VP_G_BENCH_EVALS);
		eff_cap = vp_eff_cap(p, fmin, fmax, fceil,
				     bench_unlock ? 0 : sweet_cap, now);

		touch = vp_touch_active(now, VP_G_TOUCH_MS);
		if (freq > eff_cap)
			freq = eff_cap;

		/* Smooth demand-gated touch floor (avoid jerky 180ms press spikes) */
		if (touch && raw_pct >= 18U) {
			unsigned int tp = p->is_little ? 36U : (p->is_prime ? 38U : 42U);

			fl = min(vp_pct(fmax, tp), eff_cap);
		}
		if (freq < fl)
			freq = fl;

		/*
		 * Render / battle stabilizer: during sustained multi-frame heavy
		 * rendering/battle load, track a smooth EWMA target floor so
		 * inter-frame dips don't cause sluggishness or micro-jitter while
		 * staying strictly bounded by eff_cap. Decays immediately once
		 * the battle ends (zero idle/lobby power overhead).
		 */
		if (!p->is_little) {
			if (raw_pct >= VP_G_RENDER_ENTER_PCT ||
			    demand_pct >= VP_G_RENDER_ENTER_PCT) {
				p->render_exit_cnt = 0;
				if (++p->render_enter_cnt >= VP_G_RENDER_ENTER_EVALS) {
					p->render_enter_cnt = VP_G_RENDER_ENTER_EVALS;
					p->render_active = true;
				}
			} else if (raw_pct < VP_G_RENDER_EXIT_PCT &&
				   demand_pct < VP_G_RENDER_EXIT_PCT) {
				p->render_enter_cnt = 0;
				if (++p->render_exit_cnt >= VP_G_RENDER_EXIT_EVALS) {
					p->render_exit_cnt = 0;
					p->render_active = false;
					p->render_floor_freq = 0;
				}
			}

			if (p->render_active) {
				unsigned int base_f = clamp(freq, fmin, eff_cap);

				if (!p->render_floor_freq) {
					p->render_floor_freq = base_f;
				} else if (base_f > p->render_floor_freq) {
					p->render_floor_freq =
						(unsigned int)(((u64)p->render_floor_freq * 7U +
								base_f) >> 3);
				} else {
					p->render_floor_freq =
						(unsigned int)(((u64)p->render_floor_freq * 31U +
								base_f) >> 5);
				}
				p->render_floor_freq = min(p->render_floor_freq, eff_cap);
				if (freq < p->render_floor_freq)
					freq = p->render_floor_freq;
			}
		}

		/* Light adaptive cruise hold with smooth 1-OPP step-down */
		if (!p->is_little) {
			if (raw_pct >= VP_G_CRUISE_ARM_PCT || demand_pct >= VP_G_CRUISE_ARM_PCT) {
				p->cruise_end_ns = now + VP_G_CRUISE_HOLD_NS;
				if (freq > p->cruise_freq)
					p->cruise_freq = freq;
			}
			if (p->cruise_freq > eff_cap)
				p->cruise_freq = eff_cap;

			if (p->cruise_end_ns && now < p->cruise_end_ns) {
				if (freq < p->cruise_freq)
					freq = p->cruise_freq;
			} else if (p->cruise_freq) {
				if (p->cruise_freq <= freq) {
					p->cruise_freq = 0;
					p->cruise_end_ns = 0;
				} else if (vp_elapsed(now, p->cruise_end_ns) >=
					   VP_G_CRUISE_STEP_NS) {
					unsigned int next_c = freq;

					if (pol->freq_table && p->cruise_freq > fmin) {
						int idx = cpufreq_frequency_table_target(
							pol, p->cruise_freq - 1,
							CPUFREQ_RELATION_H);
						if (idx >= 0) {
							unsigned int sf =
								pol->freq_table[idx].frequency;
							if (sf < p->cruise_freq)
								next_c = max(sf, freq);
						}
					}
					p->cruise_end_ns = now;
					if (next_c <= freq) {
						p->cruise_freq = 0;
						p->cruise_end_ns = 0;
					} else {
						p->cruise_freq = next_c;
					}
				}
				if (freq < p->cruise_freq)
					freq = p->cruise_freq;
			}
		}

		/* Suppress small downward OPP ping-pong below eff_cap (all clusters) */
		if (freq < p->next_freq && p->next_freq <= eff_cap &&
		    (p->next_freq - freq) * 100U <
		    p->next_freq * VP_G_CRUISE_DEADBAND_PCT)
			freq = p->next_freq;

		freq = clamp(freq, fmin, eff_cap);
		if (freq == p->cached_raw_freq && !p->need_freq_update)
			return p->next_freq;

		p->pending_raw_freq = freq;
		return cpufreq_driver_resolve_freq(pol, freq);
	}

	/* Daily mode (gaming_mode=0): energy-aware + burst unlock */
	touch = vp_touch_active(now, VP_D_TOUCH_MS);
	{
		unsigned int cap_pct;

		if (p->is_little)
			cap_pct = touch ? VP_D_LITTLE_CAP_PCT : VP_D_LITTLE_IDLE_CAP_PCT;
		else if (p->is_prime)
			cap_pct = touch ? VP_D_PRIME_CAP_PCT : VP_D_PRIME_IDLE_CAP_PCT;
		else
			cap_pct = touch ? VP_D_BIG_CAP_PCT : VP_D_BIG_IDLE_CAP_PCT;

		if (demand_pct >= VP_D_BURST_UTIL_PCT || raw_pct >= VP_D_BURST_UTIL_PCT + 4U) {
			if (p->burst_cnt < VP_D_BURST_EVALS)
				p->burst_cnt++;
		} else if (demand_pct < 60U) {
			p->burst_cnt = 0;
		}

		if (p->burst_cnt >= VP_D_BURST_EVALS) {
			cap_pct = 100U;
			if (vp_eff_temp_mc() >= VP_T_START_MC || p->raw_eff_cap) {
				unsigned int tcap = vp_eff_cap(p, fmin, fmax, fceil, 0, now);

				freq = min(freq, tcap);
				if (vp_eff_temp_mc() < VP_T_START_MC && p->raw_eff_cap >= fceil) {
					p->raw_eff_cap = 0;
					p->raw_eff_cap_ns = 0;
					p->last_eff_cap = 0;
				}
			}
		}

		freq = min(freq, min(vp_pct(fmax, cap_pct), fceil));

		/* Gentle UI touch nudge on Little/Big only */
		if (touch && !p->is_prime && raw_pct >= 12U) {
			unsigned int fl = min(vp_pct(fmax, p->is_little ?
						     VP_D_LITTLE_TOUCH_FLOOR_PCT :
						     VP_D_BIG_TOUCH_FLOOR_PCT),
					      fceil);
			if (freq < fl)
				freq = fl;
		}

		freq = clamp(freq, fmin, fceil);
		if (freq == p->cached_raw_freq && !p->need_freq_update)
			return p->next_freq;

		p->pending_raw_freq = freq;

		/* Energy-aware OPP rounding: pick lower OPP when within 3-6% */
		if (pol->freq_table && p->burst_cnt < VP_D_BURST_EVALS &&
		    freq >= vp_pct(fceil, 15U)) {
			int ih = cpufreq_frequency_table_target(pol, freq, CPUFREQ_RELATION_H);
			int il = cpufreq_frequency_table_target(pol, freq, CPUFREQ_RELATION_L);

			if (ih >= 0 && il >= 0) {
				unsigned int ch = pol->freq_table[ih].frequency;
				unsigned int cl = pol->freq_table[il].frequency;
				unsigned int lim = touch ? VP_D_ENERGY_TOUCH_UNDER_PCT :
							   VP_D_ENERGY_UNDER_PCT;

				if (ch >= fmin && ch < cl && freq >= ch &&
				    (freq - ch) * 100U / freq <= lim)
					return cpufreq_driver_resolve_freq(pol, ch);
				return cpufreq_driver_resolve_freq(pol, cl);
			}
		}
		return cpufreq_driver_resolve_freq(pol, freq);
	}
}

/* ---------- IO-wait boost ---------- */
static bool vp_iowait_reset(struct vp_cpu *c, u64 now, bool set)
{
	u64 reset_ns = max_t(u64, TICK_NSEC * 2, 12 * NSEC_PER_MSEC);

	if (vp_elapsed(now, READ_ONCE(c->last_update)) <= reset_ns)
		return false;
	c->iowait_boost = set ? IOWAIT_BOOST_MIN : 0;
	WRITE_ONCE(c->iowait_pending, set);
	return true;
}

static void vp_iowait_boost(struct vp_cpu *c, u64 now, unsigned int flags)
{
	bool set = flags & SCHED_CPUFREQ_IOWAIT;
	unsigned int max_b = SCHED_CAPACITY_SCALE / 4;

	if (c->iowait_boost && vp_iowait_reset(c, now, set))
		return;
	if (!set || c->iowait_pending)
		return;
	WRITE_ONCE(c->iowait_pending, true);
	c->iowait_boost = c->iowait_boost ? min(c->iowait_boost << 1, max_b) : IOWAIT_BOOST_MIN;
}

static unsigned long vp_iowait_apply(struct vp_cpu *c, u64 now,
				     unsigned long max_cap, bool gaming)
{
	unsigned long boost;

	if (likely(!c->iowait_boost))
		return 0;
	if (vp_iowait_reset(c, now, false))
		return 0;
	if (!c->iowait_pending) {
		c->iowait_boost >>= 1;
		if (c->iowait_boost < IOWAIT_BOOST_MIN) {
			c->iowait_boost = 0;
			return 0;
		}
	}
	WRITE_ONCE(c->iowait_pending, false);

	/* Daily idle: never boost parked/untouched clusters on background I/O */
	if (!gaming && (c->vp->is_prime || READ_ONCE(c->vp->parked) ||
			!vp_touch_active(now, VP_D_TOUCH_MS)))
		return 0;

	boost = (unsigned long)c->iowait_boost * max_cap >> SCHED_CAPACITY_SHIFT;
	if (c->vp->is_prime)
		return min(boost, max_cap >> 3);
	return boost;
}

static void vp_get_util(struct vp_cpu *c, unsigned long boost)
{
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 6, 0)
	unsigned long max_cap = arch_scale_cpu_capacity(c->cpu);
	unsigned long u = max(sched_cpu_util(c->cpu),
			      effective_cpu_util(c->cpu, 0,
						 FREQUENCY_UTIL, NULL));
	c->util = min(max(u, boost), max_cap);
	WRITE_ONCE(c->bwmin, 0);
#else
	if (rfx_get_util_gki510) {
		unsigned long bwmin;

		rfx_get_util_gki510(c->cpu, boost, &c->util, &bwmin);
		WRITE_ONCE(c->bwmin, bwmin);
	} else {
		unsigned long max_cap = arch_scale_cpu_capacity(c->cpu);
		unsigned long u = max(sched_cpu_util(c->cpu),
				      schedutil_cpu_util(c->cpu, 0, max_cap,
							 FREQUENCY_UTIL, NULL));
		c->util = min(max(u, boost), max_cap);
		WRITE_ONCE(c->bwmin, 0);
	}
#endif
}

/* ---------- Evaluation & commit ---------- */
static inline void vp_update_delays(struct vp_policy *p, bool gaming)
{
	if (gaming) {
		p->down_delay_ns = (s64)VP_G_DOWN_US * NSEC_PER_USEC;
		p->up_delay_ns = 0;
		p->min_sample_ns = (s64)VP_G_MIN_SAMPLE_US * NSEC_PER_USEC;
		WRITE_ONCE(p->eval_delay_ns, (s64)VP_G_RATE_US * NSEC_PER_USEC);
		return;
	}

	p->down_delay_ns = (s64)READ_ONCE(p->tunables->down_rate_limit_us) * NSEC_PER_USEC;
	p->up_delay_ns = (s64)READ_ONCE(p->tunables->up_rate_limit_us) * NSEC_PER_USEC;
	p->min_sample_ns = (s64)(p->is_little ? 1500 : 2000) * NSEC_PER_USEC;

	if (p->parked || p->next_freq <= p->policy->min) {
		WRITE_ONCE(p->eval_delay_ns,
			   (s64)(p->is_little ? VP_D_IDLE_EVAL_US : VP_D_BIG_IDLE_EVAL_US) *
			   NSEC_PER_USEC);
	} else if (p->policy->cpuinfo.max_freq &&
		   p->next_freq < vp_pct(p->policy->cpuinfo.max_freq, 30U)) {
		WRITE_ONCE(p->eval_delay_ns, (s64)VP_D_LIGHT_EVAL_US * NSEC_PER_USEC);
	} else {
		WRITE_ONCE(p->eval_delay_ns,
			   (s64)READ_ONCE(p->tunables->rate_limit_us) * NSEC_PER_USEC);
	}
}

static bool vp_commit_freq(struct vp_policy *p, u64 now, unsigned int freq, bool gaming)
{
	bool force = false;

	if (READ_ONCE(p->need_freq_update)) {
		WRITE_ONCE(p->need_freq_update, false);
		force = true;
		if (p->next_freq == freq && p->policy->cur == freq &&
		    !cpufreq_driver_test_flags(CPUFREQ_NEED_UPDATE_LIMITS)) {
			p->cached_raw_freq = p->pending_raw_freq;
			return false;
		}
	} else if (p->next_freq == freq) {
		p->cached_raw_freq = p->pending_raw_freq;
		return false;
	}

	if (freq < p->next_freq) {
		bool above_ceil = p->last_fceil && p->next_freq > p->last_fceil;
		bool park_drop = !gaming && READ_ONCE(p->parked);

		if (!force && !above_ceil && !park_drop) {
			if (p->down_delay_ns > 0 &&
			    (s64)(now - p->last_down_ns) < p->down_delay_ns)
				return false;
			if (p->min_sample_ns > 0 &&
			    (s64)(now - p->last_up_ns) < p->min_sample_ns)
				return false;
		}
		p->last_down_ns = now;
	} else {
		if (!force && !gaming && p->up_delay_ns > 0 &&
		    (s64)(now - p->last_up_ns) < p->up_delay_ns)
			return false;
		p->last_up_ns = now;
	}

	p->cached_raw_freq = p->pending_raw_freq;
	p->next_freq = freq;
	return true;
}

static unsigned int vp_next_freq(struct vp_cpu *c, u64 now, bool gaming)
{
	struct vp_policy *p = c->vp;
	unsigned long max_cap = arch_scale_cpu_capacity(c->cpu);
	unsigned long max_util = 0;
	bool any_dl = false, any_rt = false;
	unsigned int j;

	for_each_cpu(j, p->policy->cpus) {
		struct vp_cpu *jc = per_cpu_ptr(&vp_cpu, j);
		unsigned long jb = vp_iowait_apply(jc, now, max_cap, gaming);
		unsigned long je;

		vp_get_util(jc, jb);
		if (jc->bwmin > 0)
			any_dl = true;
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 6, 0)
		if (rfx_cpu_has_rt_gki510 && rfx_cpu_has_rt_gki510(j))
			any_rt = true;
#endif
		je = max(jc->util, jb);
		if (je > max_util)
			max_util = je;
	}

	p->filt_util = vp_ema(p->filt_util, max_util, now, &p->last_ema_ns, gaming);
	vp_update_delays(p, gaming);

	if (gaming) {
		WRITE_ONCE(p->parked, false);
	} else {
		bool touch = vp_touch_active(now, VP_D_TOUCH_MS);
		unsigned int park_pct, unpark_pct;

		if (p->is_prime) {
			park_pct = VP_D_PRIME_UNPARK_PCT;
			unpark_pct = touch ? 22U : VP_D_PRIME_UNPARK_PCT;
		} else if (!p->is_little) {
			park_pct = VP_D_BIG_PARK_PCT;
			unpark_pct = touch ? 16U : VP_D_BIG_UNPARK_PCT;
		} else {
			park_pct = touch ? 8U : VP_D_LITTLE_PARK_PCT;
			unpark_pct = park_pct;
		}

		if (any_dl || (p->is_little && any_rt) ||
		    max_util >= max_cap * unpark_pct / 100U) {
			p->park_cnt = 0;
			WRITE_ONCE(p->parked, false);
		} else if (max_util < max_cap * park_pct / 100U &&
			   (!touch || max_util < (max_cap >> 4))) {
			if (++p->park_cnt >= VP_D_PARK_ENTER_EVALS)
				WRITE_ONCE(p->parked, true);
		} else {
			p->park_cnt = 0;
		}

		if (p->parked) {
			unsigned int fmin = max(p->policy->cpuinfo.min_freq,
						READ_ONCE(p->policy->min));
			p->filt_util = max_util;
			p->last_ema_ns = now;
			p->burst_cnt = 0;
			p->raw_eff_cap = 0;
			p->raw_eff_cap_ns = 0;
			p->last_eff_cap = 0;
			p->dbg_demand_pct = max_cap ?
				(unsigned int)(max_util * 100U / max_cap) : 0;
			p->pending_raw_freq = fmin;
			return cpufreq_driver_resolve_freq(p->policy, fmin);
		}
	}

	return vp_target_freq(p, p->filt_util, max_util, max_cap, now, gaming);
}

static void vp_update(struct update_util_data *hook, u64 time, unsigned int flags)
{
	struct vp_cpu *c = container_of(hook, struct vp_cpu, hook);
	struct vp_policy *p = c->vp;
	bool gaming = vp_gaming_on();
	bool do_deferred = false;
	unsigned long irqflags;
	s64 delta;

	if (unlikely(!p || !p->policy || !cpufreq_this_cpu_can_update(p->policy)))
		return;

	delta = (s64)(time - READ_ONCE(p->last_eval_ns));
	if (!READ_ONCE(p->limits_changed) && !READ_ONCE(p->need_freq_update) &&
	    (gaming || !vp_press_fresh(time, READ_ONCE(p->last_eval_ns))) &&
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 6, 0)
	    !(rfx_dl_bw_exceeded_gki510 &&
	      rfx_dl_bw_exceeded_gki510(c->cpu, READ_ONCE(c->bwmin))) &&
#endif
	    delta < READ_ONCE(p->eval_delay_ns)) {
		if (!READ_ONCE(c->iowait_boost))
			WRITE_ONCE(c->last_update, time);
		return;
	}

	raw_spin_lock_irqsave(&p->lock, irqflags);

	if (gaming || (!READ_ONCE(p->parked) && !p->is_prime))
		vp_iowait_boost(c, time, flags);
	WRITE_ONCE(c->last_update, time);

	if (unlikely(READ_ONCE(p->limits_changed))) {
		WRITE_ONCE(p->limits_changed, false);
		WRITE_ONCE(p->need_freq_update, true);
		smp_mb();
	}

	if (READ_ONCE(p->need_freq_update) ||
	    (!gaming && vp_press_fresh(time, p->last_eval_ns)) ||
	    (s64)(time - p->last_eval_ns) >= p->eval_delay_ns) {
		unsigned int next_f = vp_next_freq(c, time, gaming);
		bool committed = vp_commit_freq(p, time, next_f, gaming);

		WRITE_ONCE(p->last_eval_ns, time);
		if (committed) {
			trace_vorpal(c->cpu, atomic_read(&vp_gaming),
				     p->next_freq, p->dbg_demand_pct,
				     p->dbg_fceil_pct);
			if (p->policy->fast_switch_enabled) {
				cpufreq_driver_fast_switch(p->policy, p->next_freq);
			} else if (!p->work_in_progress) {
				p->work_in_progress = true;
				do_deferred = true;
			}
		}
		vp_update_delays(p, gaming);
	}

	raw_spin_unlock_irqrestore(&p->lock, irqflags);

	if (do_deferred)
		irq_work_queue(&p->irq_work);
}

static void vp_work(struct kthread_work *work)
{
	struct vp_policy *p = container_of(work, struct vp_policy, work);
	unsigned int freq;
	unsigned long flags;

	raw_spin_lock_irqsave(&p->lock, flags);
	freq = p->next_freq;
	p->work_in_progress = false;
	raw_spin_unlock_irqrestore(&p->lock, flags);

	mutex_lock(&p->work_lock);
	__cpufreq_driver_target(p->policy, freq, CPUFREQ_RELATION_L);
	mutex_unlock(&p->work_lock);
}

static void vp_irq_work(struct irq_work *irq_work)
{
	struct vp_policy *p = container_of(irq_work, struct vp_policy, irq_work);

	kthread_queue_work(&p->worker, &p->work);
}

/* ---------- Reset & PM notifier ---------- */
static void vp_reset_locked(struct vp_policy *p, bool park)
{
	p->last_up_ns = 0;
	p->last_down_ns = 0;
	p->filt_util = 0;
	p->last_ema_ns = 0;
	p->raw_eff_cap = 0;
	p->raw_eff_cap_ns = 0;
	p->last_eff_cap = 0;
	p->sweet_eff_cap = 0;
	p->sweet_eff_cap_ns = 0;
	p->ceil_rise_pct = 100;
	p->ceil_rise_ns = 0;
	p->ceil_fall_ns = 0;
	p->cruise_freq = 0;
	p->cruise_end_ns = 0;
	p->render_floor_freq = 0;
	p->render_enter_cnt = 0;
	p->render_exit_cnt = 0;
	p->render_active = false;
	WRITE_ONCE(p->parked, park);
	p->park_cnt = 0;
	p->burst_cnt = 0;
	p->next_freq = p->policy->cur ? p->policy->cur : p->policy->min;
	p->cached_raw_freq = 0;
	p->pending_raw_freq = p->next_freq;
	p->last_fceil = p->policy->cpuinfo.max_freq ?
			p->policy->cpuinfo.max_freq : p->policy->max;
	WRITE_ONCE(p->need_freq_update, true);
}

static int vp_pm_notifier(struct notifier_block *nb, unsigned long action, void *data)
{
	struct vp_policy *p;
	unsigned long flags, pflags;

	if (action == PM_SUSPEND_PREPARE) {
		atomic_set(&vp_therm_allow, 0);
		spin_lock_irqsave(&vp_policy_list_lock, flags);
		list_for_each_entry(p, &vp_policy_list, gov_node) {
			raw_spin_lock_irqsave(&p->lock, pflags);
			vp_reset_locked(p, true);
			raw_spin_unlock_irqrestore(&p->lock, pflags);
		}
		spin_unlock_irqrestore(&vp_policy_list_lock, flags);
		atomic64_set(&vp_input_ts, 0);
		atomic64_set(&vp_press_ts, 0);
		atomic_set(&vp_finger_down, 0);
		vp_therm_stop();
	} else if (action == PM_POST_SUSPEND) {
		atomic_set(&vp_therm_allow, 1);
		spin_lock_irqsave(&vp_policy_list_lock, flags);
		list_for_each_entry(p, &vp_policy_list, gov_node) {
			raw_spin_lock_irqsave(&p->lock, pflags);
			vp_reset_locked(p, false);
			raw_spin_unlock_irqrestore(&p->lock, pflags);
		}
		spin_unlock_irqrestore(&vp_policy_list_lock, flags);
		atomic64_set(&vp_input_ts, 0);
		atomic64_set(&vp_press_ts, 0);
		atomic_set(&vp_finger_down, 0);
		if (atomic_read(&vp_active_policies) > 0)
			vp_therm_start();
	}
	return NOTIFY_OK;
}

static struct notifier_block vp_pm_nb = {
	.notifier_call = vp_pm_notifier,
};

/* ---------- Sysfs ---------- */
static ssize_t rate_limit_us_show(struct gov_attr_set *a, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(to_vp_tunables(a)->rate_limit_us));
}

static ssize_t rate_limit_us_store(struct gov_attr_set *a, const char *buf, size_t count)
{
	struct vp_tunables *t = to_vp_tunables(a);
	struct vp_policy *p;
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > 1000000U)
		return -EINVAL;
	WRITE_ONCE(t->rate_limit_us, val);
	list_for_each_entry(p, &a->policy_list, tunables_hook) {
		unsigned long f;

		raw_spin_lock_irqsave(&p->lock, f);
		WRITE_ONCE(p->eval_delay_ns, (s64)val * NSEC_PER_USEC);
		raw_spin_unlock_irqrestore(&p->lock, f);
	}
	return count;
}
static struct governor_attr rate_limit_us = __ATTR_RW(rate_limit_us);

static ssize_t up_rate_limit_us_show(struct gov_attr_set *a, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(to_vp_tunables(a)->up_rate_limit_us));
}

static ssize_t up_rate_limit_us_store(struct gov_attr_set *a, const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > 1000000U)
		return -EINVAL;
	WRITE_ONCE(to_vp_tunables(a)->up_rate_limit_us, val);
	return count;
}
static struct governor_attr up_rate_limit_us = __ATTR_RW(up_rate_limit_us);

static ssize_t down_rate_limit_us_show(struct gov_attr_set *a, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(to_vp_tunables(a)->down_rate_limit_us));
}

static ssize_t down_rate_limit_us_store(struct gov_attr_set *a, const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > 1000000U)
		return -EINVAL;
	WRITE_ONCE(to_vp_tunables(a)->down_rate_limit_us, val);
	return count;
}
static struct governor_attr down_rate_limit_us = __ATTR_RW(down_rate_limit_us);

static ssize_t gaming_mode_show(struct gov_attr_set *a, char *buf)
{
	return sysfs_emit(buf, "%u\n", atomic_read(&vp_gaming));
}

static ssize_t gaming_mode_store(struct gov_attr_set *a, const char *buf, size_t count)
{
	struct vp_policy *p;
	unsigned long flags, pflags;
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > 1)
		return -EINVAL;

	mutex_lock(&vp_gaming_lock);
	if (val == (unsigned int)atomic_read(&vp_gaming)) {
		mutex_unlock(&vp_gaming_lock);
		return count;
	}

	atomic_set(&vp_gaming, val);
	if (!val) {
		atomic64_set(&vp_input_ts, 0);
		atomic64_set(&vp_press_ts, 0);
		atomic_set(&vp_finger_down, 0);
		atomic_set(&vp_die_temp_mc, 0);
		WRITE_ONCE(vp_die_zone_name, NULL);
	}

	spin_lock_irqsave(&vp_policy_list_lock, flags);
	list_for_each_entry(p, &vp_policy_list, gov_node) {
		unsigned long cap = arch_scale_cpu_capacity(cpumask_first(p->policy->cpus));

		raw_spin_lock_irqsave(&p->lock, pflags);
		vp_classify_cap(cap, &p->is_little, &p->is_prime);
		vp_reset_locked(p, !val);
		raw_spin_unlock_irqrestore(&p->lock, pflags);
	}
	spin_unlock_irqrestore(&vp_policy_list_lock, flags);

	vp_therm_start();
	mutex_unlock(&vp_gaming_lock);
	return count;
}
static struct governor_attr gaming_mode = __ATTR_RW(gaming_mode);

static struct attribute *vp_attrs[] = {
	&rate_limit_us.attr,
	&up_rate_limit_us.attr,
	&down_rate_limit_us.attr,
	NULL
};
ATTRIBUTE_GROUPS(vp);

static void vp_tunables_free(struct kobject *kobj)
{
	kfree(to_vp_tunables(container_of(kobj, struct gov_attr_set, kobj)));
}

static struct kobj_type vp_ktype = {
	.default_groups = vp_groups,
	.sysfs_ops = &governor_sysfs_ops,
	.release = vp_tunables_free,
};

static void vp_set_gaming_attr(struct vp_policy *p, bool want)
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

/* ---------- Governor callbacks ---------- */
static int vp_kthread_create(struct vp_policy *p)
{
	struct task_struct *t;
	int ret;

	if (p->policy->fast_switch_enabled)
		return 0;

	init_irq_work(&p->irq_work, vp_irq_work);
	mutex_init(&p->work_lock);
	kthread_init_work(&p->work, vp_work);
	kthread_init_worker(&p->worker);

	t = kthread_create(kthread_worker_fn, &p->worker, "vorpal_gov/%d",
			   cpumask_first(p->policy->related_cpus));
	if (IS_ERR(t)) {
		mutex_destroy(&p->work_lock);
		return PTR_ERR(t);
	}

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 6, 0)
	if (rfx_setattr_sugov_gki510) {
		ret = rfx_setattr_sugov_gki510(t);
	} else
#endif
	{
		struct sched_attr attr = {
			.size		= sizeof(struct sched_attr),
			.sched_policy	= SCHED_DEADLINE,
			.sched_flags	= SCHED_FLAG_SUGOV,
			.sched_runtime	= 1000000,
			.sched_deadline	= 10000000,
			.sched_period	= 10000000,
		};
		ret = sched_setattr_nocheck(t, &attr);
	}

	if (ret) {
		kthread_stop(t);
		mutex_destroy(&p->work_lock);
		return ret;
	}

	p->thread = t;
	if (!p->policy->dvfs_possible_from_any_cpu)
		kthread_bind_mask(t, p->policy->related_cpus);
	wake_up_process(t);
	return 0;
}

static void vp_kthread_stop(struct vp_policy *p)
{
	if (p->policy->fast_switch_enabled)
		return;
	kthread_flush_worker(&p->worker);
	kthread_stop(p->thread);
	mutex_destroy(&p->work_lock);
}

static void vp_init_tunables_defaults(struct vp_policy *p, struct vp_tunables *t)
{
	if (p->is_little) {
		t->rate_limit_us = VP_D_LITTLE_RATE_US;
		t->up_rate_limit_us = VP_D_UP_US;
		t->down_rate_limit_us = VP_D_LITTLE_DOWN_US;
	} else {
		t->rate_limit_us = VP_D_BIG_RATE_US;
		t->up_rate_limit_us = p->is_prime ? VP_D_PRIME_UP_US : VP_D_UP_US;
		t->down_rate_limit_us = VP_D_BIG_DOWN_US;
	}
}

static int vp_init(struct cpufreq_policy *policy)
{
	struct vp_policy *p;
	struct vp_tunables *t;
	int ret;

	if (policy->governor_data)
		return -EBUSY;

	cpufreq_enable_fast_switch(policy);

	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p) {
		ret = -ENOMEM;
		goto err_fast;
	}
	p->policy = policy;
	raw_spin_lock_init(&p->lock);
	INIT_LIST_HEAD(&p->gov_node);

	ret = vp_kthread_create(p);
	if (ret)
		goto err_free;

	vp_classify_cap(arch_scale_cpu_capacity(cpumask_first(policy->cpus)),
			&p->is_little, &p->is_prime);

	mutex_lock(&vp_global_tunables_lock);
	if (vp_global_tunables) {
		if (WARN_ON(have_governor_per_policy())) {
			ret = -EINVAL;
			goto err_kthread;
		}
		policy->governor_data = p;
		p->tunables = vp_global_tunables;
		gov_attr_set_get(&vp_global_tunables->attr_set, &p->tunables_hook);
		goto out;
	}

	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t) {
		ret = -ENOMEM;
		goto err_kthread;
	}
	gov_attr_set_init(&t->attr_set, &p->tunables_hook);
	if (!have_governor_per_policy())
		vp_global_tunables = t;
	vp_init_tunables_defaults(p, t);

	policy->governor_data = p;
	p->tunables = t;

	ret = kobject_init_and_add(&t->attr_set.kobj, &vp_ktype,
				   get_governor_parent_kobj(policy),
				   "%s", vorpal_gov.name);
	if (ret) {
		kobject_put(&t->attr_set.kobj);
		policy->governor_data = NULL;
		if (!have_governor_per_policy())
			vp_global_tunables = NULL;
		goto err_kthread;
	}

out:
	p->eval_delay_ns = (s64)p->tunables->rate_limit_us * NSEC_PER_USEC;
	p->up_delay_ns = (s64)p->tunables->up_rate_limit_us * NSEC_PER_USEC;
	p->down_delay_ns = (s64)p->tunables->down_rate_limit_us * NSEC_PER_USEC;
	mutex_unlock(&vp_global_tunables_lock);
	return 0;

err_kthread:
	vp_kthread_stop(p);
	mutex_unlock(&vp_global_tunables_lock);
err_free:
	kfree(p);
err_fast:
	cpufreq_disable_fast_switch(policy);
	return ret;
}

static void vp_exit(struct cpufreq_policy *policy)
{
	struct vp_policy *p = policy->governor_data;
	struct vp_tunables *t = p->tunables;
	unsigned int cnt;

	mutex_lock(&vp_global_tunables_lock);
	cnt = gov_attr_set_put(&t->attr_set, &p->tunables_hook);
	policy->governor_data = NULL;
	if (!cnt && !have_governor_per_policy())
		vp_global_tunables = NULL;
	mutex_unlock(&vp_global_tunables_lock);

	vp_kthread_stop(p);
	kfree(p);
	cpufreq_disable_fast_switch(policy);
}

static int vp_start(struct cpufreq_policy *policy)
{
	struct vp_policy *p = policy->governor_data;
	unsigned long flags;
	unsigned int cpu;
	u64 now = sched_clock();

	vp_classify_cap(arch_scale_cpu_capacity(cpumask_first(policy->cpus)),
			&p->is_little, &p->is_prime);
	if (p->tunables != vp_global_tunables) {
		mutex_lock(&p->tunables->attr_set.update_lock);
		vp_init_tunables_defaults(p, p->tunables);
		mutex_unlock(&p->tunables->attr_set.update_lock);
	}
	vp_set_gaming_attr(p, cpumask_test_cpu(cpumask_last(cpu_possible_mask),
					       policy->related_cpus));

	vp_reset_locked(p, !vp_gaming_on());
	p->last_eval_ns = now;
	p->last_up_ns = now;
	p->last_down_ns = now;
	p->max_seen = policy->max;
	p->ceil_rise_ns = now;
	p->work_in_progress = false;
	p->limits_changed = false;
	vp_update_delays(p, vp_gaming_on());

	spin_lock_irqsave(&vp_policy_list_lock, flags);
	list_add(&p->gov_node, &vp_policy_list);
	atomic_inc(&vp_active_policies);
	spin_unlock_irqrestore(&vp_policy_list_lock, flags);

	for_each_cpu(cpu, policy->cpus) {
		struct vp_cpu *c = per_cpu_ptr(&vp_cpu, cpu);

		memset(c, 0, sizeof(*c));
		c->cpu = cpu;
		c->vp = p;
		cpufreq_add_update_util_hook(cpu, &c->hook, vp_update);
	}
	vp_therm_start();
	return 0;
}

static void vp_stop(struct cpufreq_policy *policy)
{
	struct vp_policy *p = policy->governor_data;
	unsigned long flags;
	unsigned int cpu;
	bool empty;

	vp_set_gaming_attr(p, false);
	for_each_cpu(cpu, policy->cpus)
		cpufreq_remove_update_util_hook(cpu);
	synchronize_rcu();

	spin_lock_irqsave(&vp_policy_list_lock, flags);
	list_del(&p->gov_node);
	atomic_dec(&vp_active_policies);
	empty = list_empty(&vp_policy_list);
	spin_unlock_irqrestore(&vp_policy_list_lock, flags);

	if (empty)
		vp_therm_stop();
	if (!policy->fast_switch_enabled) {
		irq_work_sync(&p->irq_work);
		kthread_cancel_work_sync(&p->work);
	}
}

static void vp_limits(struct cpufreq_policy *policy)
{
	struct vp_policy *p = policy->governor_data;

	if (!policy->fast_switch_enabled) {
		mutex_lock(&p->work_lock);
		cpufreq_policy_apply_limits(policy);
		mutex_unlock(&p->work_lock);
	}
	smp_wmb();
	WRITE_ONCE(p->limits_changed, true);
}

static struct cpufreq_governor vorpal_gov = {
	.name = CPUFREQ_VORPAL_NAME,
	.owner = THIS_MODULE,
	.flags = CPUFREQ_GOV_DYNAMIC_SWITCHING,
	.init = vp_init,
	.exit = vp_exit,
	.start = vp_start,
	.stop = vp_stop,
	.limits = vp_limits,
};

#ifdef CONFIG_CPU_FREQ_DEFAULT_GOV_VORPAL
struct cpufreq_governor *cpufreq_default_governor(void)
{
	return &vorpal_gov;
}
#endif

/* ---------- Lightweight touch input hook ---------- */
#ifdef CONFIG_INPUT
static bool vp_input_registered __read_mostly;

static void vp_input_event(struct input_handle *handle, unsigned int type,
			   unsigned int code, int value)
{
	if (type == EV_KEY && code == BTN_TOUCH) {
		atomic_set(&vp_finger_down, value ? 1 : 0);
		if (value) {
			u64 ts = sched_clock();

			atomic64_set(&vp_input_ts, (s64)ts);
			atomic64_set(&vp_press_ts, (s64)ts);
		}
	} else if (type == EV_ABS && (code == ABS_MT_POSITION_X ||
				      code == ABS_MT_POSITION_Y)) {
		u64 ts = sched_clock();
		u64 prev = (u64)atomic64_read(&vp_input_ts);

		atomic64_set(&vp_input_ts, (s64)ts);
		if (!prev || vp_elapsed(ts, prev) >= (200 * NSEC_PER_MSEC))
			atomic64_set(&vp_press_ts, (s64)ts);
	}
}

static int vp_input_connect(struct input_handler *handler,
			    struct input_dev *dev,
			    const struct input_device_id *id)
{
	struct input_handle *h;
	int err;

	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	h->dev = dev;
	h->handler = handler;
	h->name = "vorpal_input";

	err = input_register_handle(h);
	if (err)
		goto err_free;
	err = input_open_device(h);
	if (err)
		goto err_unreg;
	return 0;

err_unreg:
	input_unregister_handle(h);
err_free:
	kfree(h);
	return err;
}

static void vp_input_disconnect(struct input_handle *h)
{
	input_close_device(h);
	input_unregister_handle(h);
	kfree(h);
}

static const struct input_device_id vp_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_KEYBIT,
		.evbit = { BIT_MASK(EV_KEY) },
		.keybit = { [BIT_WORD(BTN_TOUCH)] = BIT_MASK(BTN_TOUCH) },
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] = BIT_MASK(ABS_MT_POSITION_X) },
	},
	{ }
};

static struct input_handler vp_input_handler = {
	.event = vp_input_event,
	.connect = vp_input_connect,
	.disconnect = vp_input_disconnect,
	.name = "vorpal_input",
	.id_table = vp_ids,
};
#endif

static int __init vp_mod_init(void)
{
	int ret = cpufreq_register_governor(&vorpal_gov);

	if (ret)
		return ret;
	register_pm_notifier(&vp_pm_nb);
#ifdef CONFIG_INPUT
	if (!input_register_handler(&vp_input_handler))
		vp_input_registered = true;
#endif
	pr_info("v%s registered\n", CPUFREQ_VORPAL_VERSION);
	return 0;
}

static void __exit vp_mod_exit(void)
{
#ifdef CONFIG_INPUT
	if (vp_input_registered) {
		input_unregister_handler(&vp_input_handler);
		vp_input_registered = false;
	}
#endif
	unregister_pm_notifier(&vp_pm_nb);
	vp_therm_stop();
	cpufreq_unregister_governor(&vorpal_gov);
}

#ifdef CONFIG_CPU_FREQ_DEFAULT_GOV_VORPAL
fs_initcall(vp_mod_init);
#else
module_init(vp_mod_init);
#endif
module_exit(vp_mod_exit);

MODULE_AUTHOR("Steambot12");
MODULE_DESCRIPTION("Vorpal CPUFreq Governor v3.0");
MODULE_LICENSE("GPL");
