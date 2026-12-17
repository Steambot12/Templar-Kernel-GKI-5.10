// SPDX-License-Identifier: GPL-2.0
/*
 * aegis.c - AEGIS: Adaptive Energy-Gated Idle Subsystem (v0.3)
 *
 * Author: Steambot12 <wilfridus.it@gmail.com>
 *
 * Energy-ledger cpuidle governor gating deep idle states on paid residency,
 * with utilization-aware latency protection during active render bursts.
 * Integer math, Q12.20 fixed-point; select & reflect run IRQ-disabled.
 */

#define pr_fmt(fmt) "aegis: " fmt

#include <linux/cpu.h>
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/percpu.h>
#include <linux/pm_qos.h>
#include <linux/sched/clock.h>
#include <linux/sched/cpufreq.h>
#include <linux/sched/topology.h>
#include <linux/sysfs.h>
#include <linux/tick.h>
#include <linux/types.h>

#include "../cpuidle.h"

#define AEGIS_VERSION			"0.3"

#define AEGIS_SHIFT			20
#define AEGIS_ONE			(1 << AEGIS_SHIFT)

/* Debt ratchet and calm recovery shifts: fast penalty on IRQ misses, steady decay */
#define AEGIS_DEBT_SHRINK_SHIFT		3
#define AEGIS_DEBT_GROW_SHIFT		2
#define AEGIS_DEAD_SHIFT		2
#define AEGIS_CALM_UP_SHIFT		2

#define AEGIS_DEFAULT_HEADROOM_MILLTHS	500
#define AEGIS_MAX_HEADROOM_MILLTHS	2000

#define AEGIS_COLD_CALM			AEGIS_ONE
#define AEGIS_RECOVERY_TIME_NS		(100ULL * NSEC_PER_MSEC)
#define AEGIS_DEEP_AFFINITY_NS		(2000ULL * NSEC_PER_MSEC)
#define AEGIS_LONG_SLEEP_NS		(100ULL * NSEC_PER_MSEC)
#define AEGIS_UTIL_SHORT_GAP_NS		(7ULL * NSEC_PER_MSEC)
#define AEGIS_UTIL_WFI_GAP_NS		(3ULL * NSEC_PER_MSEC)
#define AEGIS_INTERCEPT_STREAK_THRESH	2
#define AEGIS_INTERVALS			8

struct aegis_stats {
	u64	selects;
	u64	wfi_settle;
	u64	misses;
	u64	deep_entries;
	u64	deep_affinity;
	u64	residency_ns;
};

struct aegis_cpu_data {
	s64	debt[CPUIDLE_STATE_MAX];
	u64	intervals[AEGIS_INTERVALS];
	u32	calm;
	u64	select_time_ns;
	u64	last_long_wake_ns;
	u64	last_miss_ns;
	u64	last_timer_ns;
	u64	irq_span_ns;
	u8	interval_idx;
	u8	intercept_streak;
	bool	deep_affinity;
	bool	initialized;
	bool	reset_pending;
	struct aegis_stats stats;
};

static DEFINE_PER_CPU(struct aegis_cpu_data, aegis_data);
static atomic_t aegis_headroom_millths = ATOMIC_INIT(AEGIS_DEFAULT_HEADROOM_MILLTHS);

static s64 aegis_state_max_debt(const struct cpuidle_state *st,
				unsigned int headroom_millths)
{
	s64 base = max_t(s64, (s64)st->target_residency_ns, 1);
	s64 cap = base + (base * (s64)headroom_millths) / 1000;

	return max(cap, base * 3 / 2);
}

static void aegis_reset_ledger(struct aegis_cpu_data *d,
			       struct cpuidle_driver *drv)
{
	int i;

	for (i = 1; i < drv->state_count && i < CPUIDLE_STATE_MAX; i++)
		d->debt[i] = drv->states[i].target_residency_ns;

	for (i = 0; i < AEGIS_INTERVALS; i++)
		d->intervals[i] = U64_MAX;

	d->debt[0] = 0;
	d->calm = AEGIS_COLD_CALM;
	d->select_time_ns = 0;
	d->last_long_wake_ns = 0;
	d->last_miss_ns = 0;
	d->last_timer_ns = 0;
	d->irq_span_ns = 0;
	d->interval_idx = 0;
	d->intercept_streak = 0;
	d->deep_affinity = false;
}

static void aegis_decay_penalties(struct aegis_cpu_data *d,
				  struct cpuidle_driver *drv,
				  u64 now_ns)
{
	bool any_debt = false;
	s64 elapsed;
	int i;

	if (!d->last_miss_ns)
		return;

	elapsed = (s64)(now_ns - d->last_miss_ns);
	if (elapsed < (s64)AEGIS_RECOVERY_TIME_NS)
		return;

	if (d->calm < AEGIS_COLD_CALM)
		d->calm = min_t(u32,
				d->calm + max_t(u32, (AEGIS_COLD_CALM - d->calm) >> 1, 1),
				AEGIS_COLD_CALM);

	for (i = 1; i < drv->state_count && i < CPUIDLE_STATE_MAX; i++) {
		s64 base = drv->states[i].target_residency_ns;
		if (d->debt[i] > base) {
			s64 excess = d->debt[i] - base;
			d->debt[i] -= max_t(s64, excess >> 1, 1);
			if (d->debt[i] > base)
				any_debt = true;
		}
	}

	if (d->intercept_streak > 0) {
		d->intercept_streak >>= 1;
		if (d->intercept_streak < AEGIS_INTERCEPT_STREAK_THRESH)
			d->irq_span_ns = 0;
	}

	if (d->calm >= AEGIS_COLD_CALM && !any_debt && !d->intercept_streak) {
		d->last_miss_ns = 0;
		d->irq_span_ns = 0;
	} else {
		d->last_miss_ns = now_ns;
	}
}

static bool aegis_cpu_is_utilized(int cpu)
{
	unsigned long cap = arch_scale_cpu_capacity(cpu);
	/*
	 * Protect Big/Prime render cores (cap > 512) at 37.5% utilization so
	 * 120fps GPU-fence ping-pongs avoid deep GOLD_OFF exit stalls while
	 * keeping LITTLE cores at 50%.
	 */
	unsigned long thresh = cap >> 1;

	return thresh ? sched_cpu_util(cpu) > thresh : false;
}

static int aegis_first_usable_state(struct cpuidle_driver *drv,
				    struct cpuidle_device *dev)
{
	int i;

	for (i = 0; i < drv->state_count && i < CPUIDLE_STATE_MAX; i++) {
		if (!dev->states_usage[i].disable &&
		    !(drv->states[i].flags & CPUIDLE_FLAG_UNUSABLE))
			return i;
	}
	return 0;
}

static bool aegis_state_usable(struct cpuidle_driver *drv,
			       struct cpuidle_device *dev,
			       int idx, s64 latency_req)
{
	const struct cpuidle_state *st = &drv->states[idx];

	if (dev->states_usage[idx].disable)
		return false;
	if (st->flags & (CPUIDLE_FLAG_POLLING | CPUIDLE_FLAG_UNUSABLE))
		return false;
	if (st->exit_latency_ns > (u64)latency_req)
		return false;
	return true;
}

static int aegis_find_shallower_state(struct cpuidle_driver *drv,
				      struct cpuidle_device *dev,
				      int state_idx, u64 max_residency_ns,
				      s64 latency_req, bool no_deep)
{
	int i;

	for (i = state_idx - 1; i >= 1; i--) {
		const struct cpuidle_state *st = &drv->states[i];

		if (!aegis_state_usable(drv, dev, i, latency_req))
			continue;
		if (no_deep && ((st->flags & CPUIDLE_FLAG_TIMER_STOP) ||
				st->exit_latency_ns > 100000ULL))
			continue;
		if (st->target_residency_ns <= max_residency_ns)
			return i;
	}
	return aegis_first_usable_state(drv, dev);
}

static int aegis_select(struct cpuidle_driver *drv, struct cpuidle_device *dev,
			bool *stop_tick)
{
	struct aegis_cpu_data *d = this_cpu_ptr(&aegis_data);
	ktime_t delta_tick;
	s64 headroom, charge_scale, pay;
	s64 window_s64;
	u64 window_ns, timer_ns, now_ns, short_sum = 0;
	int i, first_idx, idx;
	unsigned int headroom_millths, short_cnt = 0;
	s64 latency_req;
	bool in_deep_affinity, utilized, pattern_active = false;

	first_idx = aegis_first_usable_state(drv, dev);
	idx = first_idx;

	if (unlikely(!d->initialized || drv->state_count <= 1)) {
		*stop_tick = false;
		return first_idx;
	}

	if (unlikely(READ_ONCE(d->reset_pending))) {
		aegis_reset_ledger(d, drv);
		WRITE_ONCE(d->reset_pending, false);
	}

	now_ns = local_clock();
	d->select_time_ns = now_ns;
	aegis_decay_penalties(d, drv, now_ns);

	if (unlikely(local_softirq_pending())) {
		*stop_tick = false;
		d->last_timer_ns = 0;
		d->stats.wfi_settle++;
		d->stats.selects++;
		return first_idx;
	}

	latency_req = cpuidle_governor_latency_req(dev->cpu);
	if (latency_req < 0)
		latency_req = PM_QOS_LATENCY_ANY_NS;

	window_s64 = ktime_to_ns(tick_nohz_get_sleep_length(&delta_tick));
	window_ns = window_s64 < 0 ? 0 : (u64)window_s64;
	timer_ns = window_ns;
	d->last_timer_ns = timer_ns;
	utilized = aegis_cpu_is_utilized(dev->cpu);

	/*
	 * Rolling non-timer wakeup pattern detector: if the majority of the
	 * last AEGIS_INTERVALS wakeups were non-timer IRQs shorter than the
	 * upcoming timer (e.g. WiFi/RmNet/IPA online packets, BT UART, audio
	 * DMA, or 120fps GPU fences), bound the expected idle window to their
	 * average so we stay in a responsive shallow state instead of paying
	 * repeated deep power-collapse (TIMER_STOP) stalls. When the system
	 * goes idle, timer-driven wakeups record U64_MAX and flush the window
	 * within 4 wakeups so DeepSleep entry stays immediate.
	 */
	for (i = 0; i < AEGIS_INTERVALS; i++) {
		u64 val = d->intervals[i];

		if (val >= window_ns)
			continue;
		short_cnt++;
		short_sum += val;
	}
	if (short_cnt > AEGIS_INTERVALS / 2) {
		u64 avg_ns = div64_u64(short_sum, short_cnt);

		if (avg_ns < window_ns)
			window_ns = avg_ns;
		pattern_active = true;
		d->deep_affinity = false;
	}

	/*
	 * Fast burst-onset guard: react within 2 consecutive early non-timer
	 * IRQs before the 8-sample window fills.
	 */
	if (d->intercept_streak >= AEGIS_INTERCEPT_STREAK_THRESH &&
	    d->irq_span_ns && d->irq_span_ns < window_ns) {
		window_ns = d->irq_span_ns;
		pattern_active = true;
		d->deep_affinity = false;
	}

	if (utilized && min(timer_ns, window_ns) < AEGIS_UTIL_SHORT_GAP_NS)
		d->deep_affinity = false;

	in_deep_affinity = !utilized &&
			   !pattern_active &&
			   d->intercept_streak < AEGIS_INTERCEPT_STREAK_THRESH &&
			   d->deep_affinity &&
			   ((s64)(now_ns - d->last_long_wake_ns) >= 0) &&
			   ((s64)(now_ns - d->last_long_wake_ns) < (s64)AEGIS_DEEP_AFFINITY_NS);
	if (d->deep_affinity && !in_deep_affinity)
		d->deep_affinity = false;

	headroom_millths = (unsigned int)atomic_read(&aegis_headroom_millths);

	if (in_deep_affinity) {
		charge_scale = AEGIS_ONE;
		d->stats.deep_affinity++;
	} else {
		headroom = ((s64)headroom_millths << AEGIS_SHIFT) / 1000;
		charge_scale = AEGIS_ONE +
			      (((s64)headroom * (AEGIS_ONE - (s64)d->calm)) >>
			       AEGIS_SHIFT);
	}

	/* Search backwards from deepest state to state 1 */
	for (i = min_t(int, drv->state_count - 1, CPUIDLE_STATE_MAX - 1); i >= 1; i--) {
		const struct cpuidle_state *st = &drv->states[i];

		if (!aegis_state_usable(drv, dev, i, latency_req))
			continue;

		if (in_deep_affinity) {
			pay = (s64)st->target_residency_ns;
		} else {
			pay = ((s64)d->debt[i] * charge_scale) >> AEGIS_SHIFT;
			pay = clamp_t(s64, pay, (s64)st->target_residency_ns,
				      aegis_state_max_debt(st, headroom_millths));
		}

		if ((s64)window_ns < pay)
			continue;

		idx = i;
		break;
	}

	/*
	 * Guard short (<7ms) inter-frame sleeps on heavily loaded CPUs (>50%
	 * capacity) against deep power-collapse (TIMER_STOP / >100us) states.
	 * On 2-state SoCs (WFI + core-PC) where no shallow retention state
	 * exists, only drop to WFI for ultra-short (<3ms) bursts so cores
	 * still power-gate across 60/90/120fps gaps instead of leaking heat.
	 */
	if (idx > 0 && utilized &&
	    min(timer_ns, window_ns) < AEGIS_UTIL_SHORT_GAP_NS &&
	    (drv->states[idx].exit_latency_ns > 100000ULL ||
	     (drv->states[idx].flags & CPUIDLE_FLAG_TIMER_STOP))) {
		u64 span_ns = drv->states[idx].target_residency_ns >> 1;
		int shallower = aegis_find_shallower_state(drv, dev, idx, span_ns,
							   latency_req, true);

		if (shallower > first_idx ||
		    min(timer_ns, window_ns) < AEGIS_UTIL_WFI_GAP_NS)
			idx = shallower;
	}

	/*
	 * Avoid stopping/restarting the scheduler tick when the selected
	 * state is polling or the predicted idle window (including live
	 * non-timer IRQ cadence) is shorter than one tick. When truly idle
	 * (window_ns >= TICK_NSEC), stop the tick for immediate DeepSleep.
	 */
	if (((drv->states[idx].flags & CPUIDLE_FLAG_POLLING) ||
	     window_ns < TICK_NSEC) &&
	    !tick_nohz_tick_stopped()) {
		u64 tick_ns = delta_tick > 0 ? (u64)delta_tick : 0;

		*stop_tick = false;
		if (idx > 0 && drv->states[idx].target_residency_ns > tick_ns)
			idx = aegis_find_shallower_state(drv, dev, idx,
							 tick_ns,
							 latency_req, false);
	}

	if (idx <= first_idx)
		d->stats.wfi_settle++;
	else if (drv->states[idx].flags & CPUIDLE_FLAG_TIMER_STOP)
		d->stats.deep_entries++;

	d->stats.selects++;
	return idx;
}

/* Asymmetric fast-attack on tightening IRQ cadences with 3:1 upward smoothing */
static inline void aegis_update_irq_span(struct aegis_cpu_data *d, u64 eff_ns)
{
	if (!d->irq_span_ns)
		d->irq_span_ns = eff_ns;
	else if (eff_ns <= d->irq_span_ns)
		d->irq_span_ns = (d->irq_span_ns + eff_ns) >> 1;
	else
		d->irq_span_ns = (d->irq_span_ns * 3 + eff_ns) >> 2;
}

static void aegis_reflect(struct cpuidle_device *dev, int index)
{
	struct aegis_cpu_data *d = this_cpu_ptr(&aegis_data);
	struct cpuidle_driver *drv = cpuidle_get_cpu_driver(dev);
	s64 debt, lo, hi, next;
	u64 measured = dev->last_residency_ns;
	u64 now_ns, time_span_ns, eff_ns, sample_ns;
	bool got_tick, poll_limit, on_time;

	poll_limit = dev->poll_time_limit;
	dev->last_state_idx = index;
	dev->poll_time_limit = false;

	if (unlikely(!drv || !d->initialized || index < 0 ||
		     index >= drv->state_count || index >= CPUIDLE_STATE_MAX))
		return;

	got_tick = tick_nohz_idle_got_tick();
	now_ns = local_clock();
	time_span_ns = (d->select_time_ns && now_ns > d->select_time_ns) ?
		       (now_ns - d->select_time_ns) : measured;
	d->stats.residency_ns += measured;

	/*
	 * Distinguish timer-driven/safety-net wakeups from early non-timer
	 * hardware IRQs. On early wakeups, compensate measured residency by
	 * half of the state's exit_latency_ns (like TEO) because
	 * cpuidle_enter_state() wraps entry+exit latency into
	 * dev->last_residency_ns; without this, a 600us IRQ wakeup exiting
	 * a 1.5ms-latency C4 state falsely looks like a 2.1ms hit.
	 */
	on_time = poll_limit ||
		  (got_tick && d->last_timer_ns > TICK_NSEC) ||
		  (d->last_timer_ns && time_span_ns >= d->last_timer_ns);
	if (on_time) {
		eff_ns = max(measured, d->last_timer_ns);
		sample_ns = U64_MAX;
	} else {
		u64 lat_ns = drv->states[index].exit_latency_ns;

		eff_ns = (measured >= lat_ns) ?
			 (measured - (lat_ns >> 1)) : (measured >> 1);
		sample_ns = eff_ns;
	}

	/* Record wakeup interval for rolling pattern detection (skip aborted entries) */
	if (index == 0 || measured > 0) {
		d->intervals[d->interval_idx++] = sample_ns;
		if (d->interval_idx >= AEGIS_INTERVALS)
			d->interval_idx = 0;
	}

	/*
	 * Only enable deep_affinity after a genuine >=100ms standby sleep
	 * (well above 30Hz online game packet cadences of 33.3ms).
	 */
	if (index >= 1 && eff_ns >= AEGIS_LONG_SLEEP_NS &&
	    (drv->states[index].flags & CPUIDLE_FLAG_TIMER_STOP)) {
		d->deep_affinity = true;
		d->last_long_wake_ns = now_ns;
		d->calm = AEGIS_ONE;
		d->intercept_streak = 0;
		d->irq_span_ns = 0;
	}

	/* State 0 anti-trap */
	if (index == 0) {
		if ((got_tick || on_time) && d->intercept_streak > 0) {
			d->intercept_streak >>= 1;
			if (d->intercept_streak < AEGIS_INTERCEPT_STREAK_THRESH)
				d->irq_span_ns = 0;
		} else if (!got_tick && !on_time && drv->state_count > 1) {
			if (d->last_timer_ns >= drv->states[1].target_residency_ns &&
			    eff_ns < drv->states[1].target_residency_ns) {
				/* Short non-timer IRQ stream is active */
				if (d->intercept_streak < 8)
					d->intercept_streak++;
				aegis_update_irq_span(d, eff_ns);
				d->last_miss_ns = now_ns;
			} else if (d->intercept_streak > 0) {
				/* Normal wakeup or sleep past State 1: unwind WFI clamp */
				if (eff_ns >= drv->states[1].target_residency_ns)
					d->intercept_streak >>= 1;
				else
					d->intercept_streak--;
				if (d->intercept_streak < AEGIS_INTERCEPT_STREAK_THRESH)
					d->irq_span_ns = 0;
			}
		}
		if (drv->state_count > 1 &&
		    eff_ns >= (drv->states[1].target_residency_ns >> 1)) {
			int s, n = min_t(int, drv->state_count, CPUIDLE_STATE_MAX);

			for (s = 1; s < n; s++) {
				s64 ds = d->debt[s];
				s64 ds_lo = max_t(s64, (s64)drv->states[s].target_residency_ns, 1);

				if (eff_ns >= (drv->states[s].target_residency_ns >> 1))
					d->debt[s] = max_t(s64, ds - (ds >> AEGIS_DEBT_SHRINK_SHIFT), ds_lo);
			}
			d->calm = min_t(u32,
					d->calm + max_t(u32, (AEGIS_ONE - d->calm) >> 2, 1),
					AEGIS_ONE);
		}
		return;
	}

	/* Aborted entry before sleep began: don't penalize the ledger. */
	if (!measured)
		return;

	debt = d->debt[index];
	lo = max_t(s64, (s64)drv->states[index].target_residency_ns, 1);
	hi = aegis_state_max_debt(&drv->states[index],
				  (unsigned int)atomic_read(&aegis_headroom_millths));

	/*
	 * Any sleep whose latency-compensated duration reaches target_residency_ns
	 * (lo) paid for the state and shrinks debt rather than triggering a miss.
	 */
	if ((s64)eff_ns >= lo) {
		bool early_hw_irq = !got_tick && !on_time && d->last_timer_ns &&
				    eff_ns < (d->last_timer_ns >> 1) &&
				    eff_ns < AEGIS_UTIL_SHORT_GAP_NS;

		next = debt - (debt >> AEGIS_DEBT_SHRINK_SHIFT);
		d->debt[index] = max_t(s64, next, lo);
		d->calm = min_t(u32,
				d->calm + max_t(u32, (AEGIS_ONE - d->calm) >> AEGIS_CALM_UP_SHIFT, 1),
				AEGIS_ONE);
		if (early_hw_irq) {
			/*
			 * External hardware IRQ (e.g. WiFi/RmNet/IPA packet or
			 * audio DMA) woke this CPU well ahead of any kernel
			 * timer: track the IRQ cadence and avoid locking into
			 * deep_affinity so online packets do not stall in C4.
			 */
			d->deep_affinity = false;
			if (d->intercept_streak < 4)
				d->intercept_streak++;
			aegis_update_irq_span(d, eff_ns);
			d->last_miss_ns = now_ns;
		} else if (d->intercept_streak > 0) {
			if (!got_tick && !on_time &&
			    index + 1 < drv->state_count &&
			    d->last_timer_ns &&
			    eff_ns < (d->last_timer_ns >> 1) &&
			    eff_ns < drv->states[index + 1].target_residency_ns) {
				aegis_update_irq_span(d, eff_ns);
				d->last_miss_ns = now_ns;
			} else {
				d->intercept_streak--;
				if (d->intercept_streak < AEGIS_INTERCEPT_STREAK_THRESH)
					d->irq_span_ns = 0;
			}
		}
	} else {
		/*
		 * Non-timer hardware IRQ/IPI intercept: compensated sleep fell
		 * below state residency while the next kernel timer was farther
		 * away. Track the live IRQ interval immediately.
		 */
		if (!got_tick && !on_time && d->last_timer_ns >= (u64)lo) {
			if (d->intercept_streak < 8)
				d->intercept_streak++;
			aegis_update_irq_span(d, eff_ns);
		}

		d->last_miss_ns = now_ns;
		d->stats.misses++;

		if ((s64)eff_ns < (lo >> AEGIS_DEAD_SHIFT)) {
			d->deep_affinity = false;
			d->debt[index] = min_t(s64, debt + (debt >> 2), hi);
			d->calm = max_t(u32, d->calm - (d->calm >> 2), AEGIS_ONE >> 1);
		} else {
			next = debt + (debt >> AEGIS_DEBT_GROW_SHIFT);
			d->debt[index] = min_t(s64, next, hi);
			d->deep_affinity = false;
		}
	}
}

static int aegis_enable_device(struct cpuidle_driver *drv,
			       struct cpuidle_device *dev)
{
	struct aegis_cpu_data *d = per_cpu_ptr(&aegis_data, dev->cpu);
	struct aegis_stats stats = d->stats;

	memset(d, 0, sizeof(*d));
	d->stats = stats;

	aegis_reset_ledger(d, drv);
	d->initialized = true;

	return 0;
}

static ssize_t version_show(struct kobject *kobj, struct kobj_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "%s\n", AEGIS_VERSION);
}

static ssize_t stats_show(struct kobject *kobj, struct kobj_attribute *attr,
			  char *buf)
{
	struct aegis_stats s = { };
	int cpu, len = 0;

	for_each_possible_cpu(cpu) {
		const struct aegis_stats *c =
			&per_cpu_ptr(&aegis_data, cpu)->stats;

		s.selects += READ_ONCE(c->selects);
		s.wfi_settle += READ_ONCE(c->wfi_settle);
		s.misses += READ_ONCE(c->misses);
		s.deep_entries += READ_ONCE(c->deep_entries);
		s.deep_affinity += READ_ONCE(c->deep_affinity);
		s.residency_ns += READ_ONCE(c->residency_ns);
	}

	len += sysfs_emit_at(buf, len, "selects: %llu\n", s.selects);
	len += sysfs_emit_at(buf, len, "wfi_settle: %llu\n", s.wfi_settle);
	len += sysfs_emit_at(buf, len, "misses: %llu\n", s.misses);
	len += sysfs_emit_at(buf, len, "miss_rate_permil: %llu\n",
			     s.selects ? s.misses * 1000 / s.selects : 0);
	len += sysfs_emit_at(buf, len, "deep_entries: %llu\n",
			     s.deep_entries);
	len += sysfs_emit_at(buf, len, "deep_affinity_hits: %llu\n",
			     s.deep_affinity);
	len += sysfs_emit_at(buf, len, "total_residency_ms: %llu\n",
			     s.residency_ns / NSEC_PER_MSEC);
	return len;
}

static ssize_t calm_show(struct kobject *kobj, struct kobj_attribute *attr,
			 char *buf)
{
	int cpu, len = 0;

	for_each_online_cpu(cpu) {
		struct aegis_cpu_data *d = per_cpu_ptr(&aegis_data, cpu);

		len += sysfs_emit_at(buf, len, "cpu%d: %u\n", cpu,
				     (unsigned int)((u64)READ_ONCE(d->calm) * 1000 >> AEGIS_SHIFT));
	}

	return len ? len : sysfs_emit(buf, "0\n");
}

static ssize_t debt_show(struct kobject *kobj, struct kobj_attribute *attr,
			 char *buf)
{
	int cpu, i, len = 0;

	cpus_read_lock();
	mutex_lock(&cpuidle_lock);
	for_each_online_cpu(cpu) {
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);
		struct cpuidle_driver *drv;
		struct aegis_cpu_data *d;

		if (!dev)
			continue;
		drv = cpuidle_get_cpu_driver(dev);
		if (!drv)
			continue;

		d = per_cpu_ptr(&aegis_data, cpu);
		len += sysfs_emit_at(buf, len, "cpu%d:", cpu);
		for (i = 1; i < drv->state_count && i < CPUIDLE_STATE_MAX; i++)
			len += sysfs_emit_at(buf, len, " state%u=%llu",
					     i, (u64)max_t(s64, READ_ONCE(d->debt[i]), 0) / 1000);
		len += sysfs_emit_at(buf, len, "\n");
	}
	mutex_unlock(&cpuidle_lock);
	cpus_read_unlock();

	return len ? len : sysfs_emit(buf, "0\n");
}

static ssize_t headroom_show(struct kobject *kobj,
			     struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n",
			  (unsigned int)atomic_read(&aegis_headroom_millths));
}

static ssize_t headroom_store(struct kobject *kobj,
			      struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > AEGIS_MAX_HEADROOM_MILLTHS)
		return -EINVAL;

	atomic_set(&aegis_headroom_millths, (int)val);

	return count;
}

static ssize_t reset_store(struct kobject *kobj, struct kobj_attribute *attr,
			   const char *buf, size_t count)
{
	int cpu;

	if (!sysfs_streq(buf, "all"))
		return -EINVAL;

	for_each_possible_cpu(cpu)
		WRITE_ONCE(per_cpu_ptr(&aegis_data, cpu)->reset_pending, true);

	return count;
}

static struct kobj_attribute version_attr	= __ATTR_RO(version);
static struct kobj_attribute stats_attr		= __ATTR_RO(stats);
static struct kobj_attribute calm_attr		= __ATTR_RO(calm);
static struct kobj_attribute debt_attr		= __ATTR_RO(debt);
static struct kobj_attribute headroom_attr	= __ATTR_RW(headroom);
static struct kobj_attribute reset_attr		= __ATTR_WO(reset);

static struct attribute *aegis_attrs[] = {
	&version_attr.attr,
	&stats_attr.attr,
	&calm_attr.attr,
	&debt_attr.attr,
	&headroom_attr.attr,
	&reset_attr.attr,
	NULL,
};
ATTRIBUTE_GROUPS(aegis);

static struct kobject *aegis_kobj;

static struct cpuidle_governor aegis_governor = {
	.name	= "aegis",
	.rating	= 25,
	.enable	= aegis_enable_device,
	.select	= aegis_select,
	.reflect = aegis_reflect,
};

static int __init aegis_init(void)
{
	int ret;

	ret = cpuidle_register_governor(&aegis_governor);
	if (ret)
		return ret;

	aegis_kobj = kobject_create_and_add("aegis",
					     &cpu_subsys.dev_root->kobj);
	if (aegis_kobj && sysfs_create_groups(aegis_kobj, aegis_groups)) {
		kobject_put(aegis_kobj);
		aegis_kobj = NULL;
	}
	if (!aegis_kobj)
		pr_warn("sysfs init failed, continuing without tunables\n");

	return 0;
}
postcore_initcall(aegis_init);
