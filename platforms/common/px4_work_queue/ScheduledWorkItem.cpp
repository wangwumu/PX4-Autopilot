/****************************************************************************
 *
 *   Copyright (c) 2019 PX4 Development Team. All rights reserved.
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

#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

namespace px4
{

ScheduledWorkItem::~ScheduledWorkItem()
{
	if (_call.arg != nullptr) {
		ScheduleClear();
	}
}

void ScheduledWorkItem::schedule_trampoline(void *arg)
{
	ScheduledWorkItem *dev = static_cast<ScheduledWorkItem *>(arg);
	dev->_fire_count++;
	dev->ScheduleNow();
}

void ScheduledWorkItem::ScheduleDelayed(uint32_t delay_us)
{
	hrt_call_after(&_call, delay_us, (hrt_callout)&ScheduledWorkItem::schedule_trampoline, this);
}

void ScheduledWorkItem::ScheduleOnInterval(uint32_t interval_us, uint32_t delay_us)
{
	// diagnostic: only log when the period actually changes (first arm, or re-arm after cancel)
	if (_call.period != interval_us) {
		PX4_INFO("wq: %s ScheduleOnInterval(%" PRIu32 " us)", _item_name, interval_us);
	}

	hrt_call_every(&_call, delay_us, interval_us, (hrt_callout)&ScheduledWorkItem::schedule_trampoline, this);
}

void ScheduledWorkItem::ScheduleAt(hrt_abstime time_us)
{
	hrt_call_at(&_call, time_us, (hrt_callout)&ScheduledWorkItem::schedule_trampoline, this);
}

void ScheduledWorkItem::ScheduleClear()
{
	// diagnostic: a periodic entry being cleared is exactly what would make an item
	// silently stop (period != 0 means this was a repeating timer, not a one-shot)
	if (_call.period > 0) {
		PX4_INFO("wq: %s ScheduleClear(period=%" PRIu64 " deadline=%" PRIu64 " fire=%" PRIu32 ")",
			 _item_name, (uint64_t)_call.period, (uint64_t)_call.deadline, _fire_count);
	}

	// first clear any scheduled hrt call, then remove the item from the runnable queue
	hrt_cancel(&_call);
	WorkItem::ScheduleClear();
}

void ScheduledWorkItem::print_run_status()
{
	// Also print for items whose period has been cleared: fire > 0 means the item was
	// scheduled at least once, and call= tells whether its hrt entry is still linked.
	if ((_call.period > 0) || (_fire_count > 0)) {
		if (_call.deadline == 0) {
			PX4_INFO_RAW("%-29s %8.1f Hz %12.0f us (%8" PRId64 " us) fire=%" PRIu32 " call=none\n",
				     _item_name, (double)average_rate(), (double)average_interval(),
				     _call.period, _fire_count);

		} else {
			PX4_INFO_RAW("%-29s %8.1f Hz %12.0f us (%8" PRId64 " us) fire=%" PRIu32 " call=%+" PRId64 "us\n",
				     _item_name, (double)average_rate(), (double)average_interval(),
				     _call.period, _fire_count,
				     (int64_t)_call.deadline - (int64_t)hrt_absolute_time());
		}

	} else {
		WorkItem::print_run_status();
	}
}

} // namespace px4
