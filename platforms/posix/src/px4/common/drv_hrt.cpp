/****************************************************************************
 *
 *   Copyright (c) 2012 - 2018 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file drv_hrt.cpp
 *
 * High-resolution timer with callouts and timekeeping.
 */

#include <px4_platform_common/atomic.h>
#include <px4_platform_common/time.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/workqueue.h>
#include <px4_platform_common/tasks.h>
#include <drivers/drv_hrt.h>

#include <semaphore.h>
#include <time.h>
#include <string.h>
#include <errno.h>
#include "hrt_work.h"

// Voxl2 board specific API definitions to get time offset
#if defined(CONFIG_MUORB_APPS_SYNC_TIMESTAMP)
#include "fc_sensor.h"
#endif

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
#include <lockstep_scheduler/lockstep_scheduler.h>
static LockstepScheduler lockstep_scheduler {true};
#endif

// Intervals in usec
static constexpr unsigned HRT_INTERVAL_MIN = 50;
static constexpr unsigned HRT_INTERVAL_MAX = 50000000;

/*
 * Queue of callout entries.
 */
static struct sq_queue_s	callout_queue;

/* latency baseline (last compare value applied) */
static uint64_t			latency_baseline;

/* timer count at interrupt (for latency purposes) */
static uint64_t			latency_actual;

/* latency histogram */
const uint16_t latency_bucket_count = LATENCY_BUCKET_COUNT;
const uint16_t latency_buckets[LATENCY_BUCKET_COUNT] = { 1, 2, 5, 10, 20, 50, 100, 1000 };
__EXPORT uint32_t latency_counters[LATENCY_BUCKET_COUNT + 1];

static px4_sem_t 	_hrt_lock;
static struct work_s	_hrt_work;

static void hrt_latency_update();

static void hrt_call_reschedule();
static void hrt_call_invoke();

static void hrt_lock()
{
	// loop as the wait may be interrupted by a signal
	do {} while (px4_sem_wait(&_hrt_lock) != 0);
}

static void hrt_unlock()
{
	px4_sem_post(&_hrt_lock);
}

// ---- queue diagnostic (temporary) -----------------------------------------
// The callout queue is a sorted singly linked list; hrt_call_invoke() only ever
// looks at the head. So once the list is out of order, or an expired entry is
// no longer reachable from the head, that entry stops firing while its
// deadline stays in the past. These counters / checks exist to catch exactly
// that state and to see whether hrt_call_enter() ever links the same entry
// twice (which corrupts the list).
static uint32_t _diag_double_enter = 0;	// hrt_call_enter()/invoke re-entered a linked entry
static uint32_t _diag_out_of_order = 0;	// expired entries stranded behind a future head
static uint32_t _diag_lost_entry = 0;	// entry has deadline != 0 but is unreachable
static uint32_t _diag_rearmed_in_callout = 0;	// item re-armed itself from Run(); invoke skipped the duplicate link

// caller must hold hrt_lock
static int hrt_diag_count_queue(const struct hrt_call *find, bool *found)
{
	const struct hrt_call *cur = (const struct hrt_call *)sq_peek(&callout_queue);
	int n = 0;

	if (found) { *found = false; }

	// bounded so a corrupted (cyclic) list can never hang the caller
	while ((cur != nullptr) && (n < 1024)) {
		if (found && (cur == find)) { *found = true; }

		cur = (const struct hrt_call *)sq_next(&cur->link);
		n++;
	}

	return n;
}

// caller must hold hrt_lock; returns number of entries whose deadline is due
// but which sit behind a head that is not yet due (i.e. the list is unsorted)
static int hrt_diag_stranded_behind_head(hrt_abstime now)
{
	const struct hrt_call *head = (const struct hrt_call *)sq_peek(&callout_queue);

	if ((head == nullptr) || (head->deadline <= now)) { return 0; }

	const struct hrt_call *cur = (const struct hrt_call *)sq_next(&head->link);
	int stranded = 0;
	int guard = 0;

	while ((cur != nullptr) && (guard < 1024)) {
		if ((cur->deadline != 0) && (cur->deadline <= now)) { stranded++; }

		cur = (const struct hrt_call *)sq_next(&cur->link);
		guard++;
	}

	return stranded;
}
// ---- end queue diagnostic --------------------------------------------------

/*
 * Get absolute time.
 */
hrt_abstime hrt_absolute_time()
{
#if defined(ENABLE_LOCKSTEP_SCHEDULER)
	// optimized case (avoid ts_to_abstime) if lockstep scheduler is used
	return lockstep_scheduler.get_absolute_time();

#else // defined(ENABLE_LOCKSTEP_SCHEDULER)
	struct timespec ts;
	px4_clock_gettime(CLOCK_MONOTONIC, &ts);

# if defined(CONFIG_MUORB_APPS_SYNC_TIMESTAMP)
	hrt_abstime temp_abstime = ts_to_abstime(&ts);
	int apps_time_offset = fc_sensor_get_time_offset();

	if (apps_time_offset < 0) {
		hrt_abstime temp_offset = -apps_time_offset;

		if (temp_offset >= temp_abstime) {
			temp_abstime = 0;

		} else {
			temp_abstime -= temp_offset;
		}

	} else {
		temp_abstime += (hrt_abstime) apps_time_offset;
	}

	ts.tv_sec = temp_abstime / 1000000;
	ts.tv_nsec = (temp_abstime % 1000000) * 1000;
# endif // defined(CONFIG_MUORB_APPS_SYNC_TIMESTAMP)

	return ts_to_abstime(&ts);
#endif // defined(ENABLE_LOCKSTEP_SCHEDULER)
}

/*
 * Store the absolute time in an interrupt-safe fashion.
 *
 * This function ensures that the timestamp cannot be seen half-written by an interrupt handler.
 */
void hrt_store_absolute_time(volatile hrt_abstime *t)
{
	*t = hrt_absolute_time();
}

/*
 * If this returns true, the entry has been invoked and removed from the callout list,
 * or it has never been entered.
 *
 * Always returns false for repeating callouts.
 */
bool	hrt_called(struct hrt_call *entry)
{
	return (entry->deadline == 0);
}

/*
 * Remove the entry from the callout list.
 */
void	hrt_cancel(struct hrt_call *entry)
{
	hrt_lock();
	sq_rem(&entry->link, &callout_queue);
	entry->deadline = 0;

	/* if this is a periodic call being removed by the callout, prevent it from
	 * being re-entered when the callout returns.
	 */
	entry->period = 0;
	hrt_unlock();
	// endif
}

static void hrt_latency_update()
{
	uint16_t latency = latency_actual - latency_baseline;
	unsigned	index;

	/* bounded buckets */
	for (index = 0; index < LATENCY_BUCKET_COUNT; index++) {
		if (latency <= latency_buckets[index]) {
			latency_counters[index]++;
			return;
		}
	}

	/* catch-all at the end */
	latency_counters[index]++;
}

/*
 * initialise a hrt_call structure
 */
void	hrt_call_init(struct hrt_call *entry)
{
	memset(entry, 0, sizeof(*entry));
}

/*
 * delay a hrt_call_every() periodic call by the given number of
 * microseconds. This should be called from within the callout to
 * cause the callout to be re-scheduled for a later time. The periodic
 * callouts will then continue from that new base time at the
 * previously specified period.
 */
void	hrt_call_delay(struct hrt_call *entry, hrt_abstime delay)
{
	entry->deadline = hrt_absolute_time() + delay;
}

/*
 * Initialise the HRT.
 */
void	hrt_init()
{
	sq_init(&callout_queue);

	int sem_ret = px4_sem_init(&_hrt_lock, 0, 1);

	if (sem_ret) {
		PX4_ERR("SEM INIT FAIL: %s", strerror(errno));
	}

	memset(&_hrt_work, 0, sizeof(_hrt_work));
}

static void
hrt_call_enter(struct hrt_call *entry)
{
	struct hrt_call	*call, *next;

	// diagnostic: linking an entry that is already reachable from the head would
	// make the sorted list cyclic. Report it rather than silently corrupting it.
	{
		bool found = false;
		(void)hrt_diag_count_queue(entry, &found);

		if (found) {
			_diag_double_enter++;

			if (_diag_double_enter <= 10) {
				PX4_ERR("hrt DIAG double-enter: %p deadline=%llu period=%llu",
					(void *)entry, (unsigned long long)entry->deadline, (unsigned long long)entry->period);
			}
		}
	}

	call = (struct hrt_call *)sq_peek(&callout_queue);

	if ((call == nullptr) || (entry->deadline < call->deadline)) {
		sq_addfirst(&entry->link, &callout_queue);
		//if (call != nullptr) PX4_INFO("call enter at head, reschedule (%lu %lu)", entry->deadline, call->deadline);
		/* we changed the next deadline, reschedule the timer event */
		hrt_call_reschedule();

	} else {
		do {
			next = (struct hrt_call *)sq_next(&call->link);

			if ((next == nullptr) || (entry->deadline < next->deadline)) {
				//lldbg("call enter after head\n");
				sq_addafter(&call->link, &entry->link, &callout_queue);
				break;
			}
		} while ((call = next) != nullptr);
	}
}

/**
 * Timer interrupt handler
 *
 * This routine simulates a timer interrupt handler
 */
static void
hrt_tim_isr(void *p)
{
	/* grab the timer for latency tracking purposes */
	latency_actual = hrt_absolute_time();

	/* do latency calculations */
	hrt_latency_update();

	/* run any callouts that have met their deadline */
	hrt_call_invoke();

	hrt_lock();

	/* and schedule the next interrupt */
	hrt_call_reschedule();

	hrt_unlock();
}

/**
 * Reschedule the next timer interrupt.
 *
 * This routine must be called with interrupts disabled.
 */
static void
hrt_call_reschedule()
{
	hrt_abstime	now = hrt_absolute_time();
	hrt_abstime	delay = HRT_INTERVAL_MAX;
	struct hrt_call	*next = (struct hrt_call *)sq_peek(&callout_queue);
	hrt_abstime	deadline = now + HRT_INTERVAL_MAX;

	/*
	 * Determine what the next deadline will be.
	 *
	 * Note that we ensure that this will be within the counter
	 * period, so that when we truncate all but the low 16 bits
	 * the next time the compare matches it will be the deadline
	 * we want.
	 *
	 * It is important for accurate timekeeping that the compare
	 * interrupt fires sufficiently often that the base_time update in
	 * hrt_absolute_time runs at least once per timer period.
	 */
	if (next != nullptr) {
		//lldbg("entry in queue\n");
		if (next->deadline <= (now + HRT_INTERVAL_MIN)) {
			//lldbg("pre-expired\n");
			/* set a minimal deadline so that we call ASAP */
			delay = HRT_INTERVAL_MIN;

		} else if (next->deadline < deadline) {
			//lldbg("due soon\n");
			delay = next->deadline - now;
		}
	}

	/* set the new compare value and remember it for latency tracking */
	latency_baseline = now + delay;

	// There is no timer ISR, so simulate one by putting an event on the
	// high priority work queue

	// Remove the existing expiry and update with the new expiry
	hrt_work_cancel(&_hrt_work);

	hrt_work_queue(&_hrt_work, &hrt_tim_isr, nullptr, delay);
}

static void
hrt_call_internal(struct hrt_call *entry, hrt_abstime deadline, hrt_abstime interval, hrt_callout callout, void *arg)
{
	PX4_DEBUG("hrt_call_internal deadline=%lu interval = %lu", deadline, interval);
	hrt_lock();

	//PX4_INFO("hrt_call_internal after lock");
	/* if the entry is currently queued, remove it */
	/* note that we are using a potentially uninitialised
	   entry->link here, but it is safe as sq_rem() doesn't
	   dereference the passed node unless it is found in the
	   list. So we potentially waste a bit of time searching the
	   queue for the uninitialised entry->link but we don't do
	   anything actually unsafe.
	*/
	if (entry->deadline != 0) {
		// diagnostic: deadline != 0 means "I believe I am queued". If the entry is
		// not actually reachable, the queue lost it earlier; sq_rem() will silently
		// no-op and the entry would stay stranded with a stale deadline.
		{
			bool found = false;
			(void)hrt_diag_count_queue(entry, &found);

			if (!found) {
				_diag_lost_entry++;

				if (_diag_lost_entry <= 10) {
					PX4_ERR("hrt DIAG lost entry: %p deadline=%llu period=%llu (queued per deadline, absent from list)",
						(void *)entry, (unsigned long long)entry->deadline, (unsigned long long)entry->period);
				}
			}
		}

		sq_rem(&entry->link, &callout_queue);
	}

#if 1

	// Use this to debug busy CPU that keeps rescheduling with 0 period time
	/*if (interval < HRT_INTERVAL_MIN) {*/
	/*PX4_ERR("hrt_call_internal interval too short: %" PRIu64, interval);*/
	/*abort();*/
	/*}*/

#endif
	entry->deadline = deadline;
	entry->period = interval;
	entry->callout = callout;
	entry->arg = arg;

	hrt_call_enter(entry);
	hrt_unlock();
}

/*
 * Call callout(arg) after delay has elapsed.
 *
 * If callout is nullptr, this can be used to implement a timeout by testing the call
 * with hrt_called().
 */
void	hrt_call_after(struct hrt_call *entry, hrt_abstime delay, hrt_callout callout, void *arg)
{
	//printf("hrt_call_after\n");
	hrt_call_internal(entry,
			  hrt_absolute_time() + delay,
			  0,
			  callout,
			  arg);
}

/*
 * Call callout(arg) after delay, and then after every interval.
 *
 * Note thet the interval is timed between scheduled, not actual, call times, so the call rate may
 * jitter but should not drift.
 */
void	hrt_call_every(struct hrt_call *entry, hrt_abstime delay, hrt_abstime interval, hrt_callout callout, void *arg)
{
	hrt_call_internal(entry,
			  hrt_absolute_time() + delay,
			  interval,
			  callout,
			  arg);
}

/*
 * Call callout(arg) at absolute time calltime.
 */
void	hrt_call_at(struct hrt_call *entry, hrt_abstime calltime, hrt_callout callout, void *arg)
{
	hrt_call_internal(entry, calltime, 0, callout, arg);
}

static void
hrt_call_invoke()
{
	struct hrt_call	*call;
	hrt_abstime deadline;

	hrt_lock();

	while (true) {
		/* get the current time */
		hrt_abstime now = hrt_absolute_time();

		call = (struct hrt_call *)sq_peek(&callout_queue);

		if (call == nullptr) {
			break;
		}

		if (call->deadline > now) {
			// diagnostic: about to stop draining. If expired entries are still
			// sitting behind this not-yet-due head, the sorted list is broken and
			// those entries will never fire again.
			const int stranded = hrt_diag_stranded_behind_head(now);

			if (stranded > 0) {
				_diag_out_of_order++;

				if (_diag_out_of_order <= 10) {
					PX4_ERR("hrt DIAG out-of-order: head %+lld us, %d expired entr%s behind it (queue len=%d)",
						(long long)((int64_t)call->deadline - (int64_t)now), stranded,
						(stranded == 1) ? "y" : "ies", hrt_diag_count_queue(nullptr, nullptr));
				}
			}

			break;
		}

		sq_rem(&call->link, &callout_queue);
		//PX4_INFO("call pop");

		/* save the intended deadline for periodic calls */
		deadline = call->deadline;

		/* zero the deadline, as the call has occurred */
		call->deadline = 0;

		/* invoke the callout (if there is one) */
		if (call->callout) {
			// Unlock so we don't deadlock in callback
			hrt_unlock();

			//PX4_INFO("call %p: %p(%p)", call, call->callout, call->arg);
			call->callout(call->arg);

			hrt_lock();
		}

		/* if the callout has a non-zero period, it has to be re-entered */
		if (call->period != 0) {
			// The callout ran with hrt_lock dropped, so the item's own Run() may
			// have re-armed this very entry (e.g. GyroCalibration::Run() calls
			// ScheduleOnInterval() on arming changes). In that case it is already
			// linked again and a second hrt_call_enter() would link the same node
			// twice, forming a cycle in the callout list: every entry behind it
			// stops firing while its deadline stays in the past.
			bool already_linked = false;
			(void)hrt_diag_count_queue(call, &already_linked);

			if (!already_linked) {
				// re-check call->deadline to allow for
				// callouts to re-schedule themselves
				// using hrt_call_delay()
				if (call->deadline <= now) {
					call->deadline = deadline + call->period;
					//PX4_INFO("call deadline set to %lu now=%lu", call->deadline,  now);
				}

				hrt_call_enter(call);

			} else {
				_diag_rearmed_in_callout++;

				// first few times only: this is the benign path that used to
				// corrupt the list. Seeing it once proves the guard is what fires.
				if (_diag_rearmed_in_callout <= 3) {
					PX4_INFO("hrt: %p re-armed by its own Run() during callout (period=%llu), keeping single link",
						 (void *)call, (unsigned long long)call->period);
				}
			}
		}
	}

	hrt_unlock();
}

int px4_clock_gettime(clockid_t clk_id, struct timespec *tp)
{
#if defined(ENABLE_LOCKSTEP_SCHEDULER)

	if (clk_id == CLOCK_MONOTONIC) {
		abstime_to_ts(tp, lockstep_scheduler.get_absolute_time());
		return 0;
	}

#endif // defined(ENABLE_LOCKSTEP_SCHEDULER)
	return system_clock_gettime(clk_id, tp);

}

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
int px4_clock_settime(clockid_t clk_id, const struct timespec *ts)
{
	if (clk_id == CLOCK_REALTIME) {
		return system_clock_settime(clk_id, ts);

	} else {
		lockstep_scheduler.set_absolute_time(ts_to_abstime(ts));
		return 0;
	}
}

int px4_usleep(useconds_t usec)
{
	if (lockstep_scheduler.get_absolute_time() == 0) {
		// Until the time is set by the simulator, we fallback to the normal usleep
		return system_usleep(usec);
	}

	const uint64_t time_finished = lockstep_scheduler.get_absolute_time() + usec;

	return lockstep_scheduler.usleep_until(time_finished);
}

unsigned int px4_sleep(unsigned int seconds)
{
	if (lockstep_scheduler.get_absolute_time() == 0) {
		// Until the time is set by the simulator, we fallback to the normal sleep
		return system_sleep(seconds);
	}

	const uint64_t time_finished = lockstep_scheduler.get_absolute_time() + ((uint64_t)seconds * 1000000);

	return lockstep_scheduler.usleep_until(time_finished);
}

int px4_pthread_cond_timedwait(pthread_cond_t *cond,
			       pthread_mutex_t *mutex,
			       const struct timespec *ts)
{
	const uint64_t scheduled = ts_to_abstime(ts);
	return lockstep_scheduler.cond_timedwait(cond, mutex, scheduled);
}

int px4_lockstep_register_component()
{
	return lockstep_scheduler.components().register_component();
}

void px4_lockstep_unregister_component(int component)
{
	lockstep_scheduler.components().unregister_component(component);
}

void px4_lockstep_progress(int component)
{
	lockstep_scheduler.components().lockstep_progress(component);
}

void px4_lockstep_wait_for_components()
{
	lockstep_scheduler.components().wait_for_components();
}
#endif
