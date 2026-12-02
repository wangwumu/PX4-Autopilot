/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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

#ifndef DEVICE_NOTIFY_HPP
#define DEVICE_NOTIFY_HPP

#include <px4_platform_common/log.h>

#include <uORB/topics/device_status.h>

/**
 * DEVICE_NOTIFY (80010): SUMMARY (type=0) and SUMMARY_V2 (type=2).
 *
 * The device_status topic is published by the device_status module on change
 * and at 1 Hz; this stream forwards every publication. The stream is
 * configured at unlimited rate, so change events are not delayed by a fixed
 * stream interval.
 *
 * During the transition both types are sent for the same snapshot with the
 * same notify_seq: type 0 carries the 29 physical classes (23 B), type 2
 * carries all 30 classes including the virtual device_integrity class
 * (24 B). New receivers prefer type 2. Layouts: 03 §3.2 and §3.2.1.
 */
class MavlinkStreamDeviceNotify : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamDeviceNotify(mavlink); }

	static constexpr const char *get_name_static() { return "DEVICE_NOTIFY"; }
	// MavlinkStream::get_id() is a uint16_t lookup key (MAV_CMD_REQUEST_MESSAGE
	// carries a 16-bit id), so the 24-bit custom msgid is truncated here. The
	// stream is event-driven, never requested by id; the wire message keeps the
	// full 80010 msgid.
	static constexpr uint16_t get_id_static() { return static_cast<uint16_t>(MAVLINK_MSG_ID_DEVICE_NOTIFY); }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return MAVLINK_MSG_ID_DEVICE_NOTIFY_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES;
	}

private:
	explicit MavlinkStreamDeviceNotify(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _device_status_sub{ORB_ID(device_status)};
	hrt_abstime _last_log{0};   // verification log throttle (60 s heartbeat sample)

	static void put_u16(uint8_t *p, uint16_t v)
	{
		p[0] = static_cast<uint8_t>(v & 0xFF);
		p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
	}

	static void put_u32(uint8_t *p, uint32_t v)
	{
		p[0] = static_cast<uint8_t>(v & 0xFF);
		p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
		p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
		p[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
	}

	bool send() override
	{
		bool sent = false;

		static constexpr size_t MSG_SIZE = MAVLINK_MSG_ID_DEVICE_NOTIFY_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES;
		static constexpr size_t FRAMES_PER_UPDATE = 2; // SUMMARY + SUMMARY_V2

		// Only consume the uORB update when both frames fit, so the pair is
		// never split across send cycles.
		while ((_mavlink->get_free_tx_buf() >= MSG_SIZE * FRAMES_PER_UPDATE)
		       && _device_status_sub.updated()) {
			device_status_s status{};

			if (!_device_status_sub.update(&status)) {
				break;
			}

			// type 0: 29 physical classes, 23 B (03 §3.2).
			mavlink_device_notify_t msg{};
			uint8_t *p = msg.payload;

			p[0] = 0; // notify_type = SUMMARY
			memcpy(&p[1], status.dev_status, 11); // 1..11
			put_u32(&p[12], status.manifest_version);
			put_u32(&p[16], status.timestamp_ms);
			put_u16(&p[20], status.notify_seq);
			p[22] = status.flags;

			mavlink_msg_device_notify_send_struct(_mavlink->get_channel(), &msg);

			// type 2: 30 classes including the virtual class, 24 B (03 §3.2.1).
			mavlink_device_notify_t msg_v2{};
			p = msg_v2.payload;

			p[0] = 2; // notify_type = SUMMARY_V2
			memcpy(&p[1], status.dev_status, sizeof(status.dev_status)); // 1..12
			put_u32(&p[13], status.manifest_version);
			put_u32(&p[17], status.timestamp_ms);
			put_u16(&p[21], status.notify_seq);
			p[23] = status.flags;
			// p[24..226] stays zero; MAVLink V2 trimming may shorten the frame
			// and receivers pad back to 227 (03 §2.2).

			mavlink_msg_device_notify_send_struct(_mavlink->get_channel(), &msg_v2);
			sent = true;

			// Verification aid (03 §12): log non-heartbeat frames (FULL_SNAPSHOT /
			// CHANGE_EVENT / MANIFEST_CHANGED). Heartbeats (flags=0) stay quiet.
			if ((status.flags != 0) || (status.timestamp - _last_log > 60_s)) {
				PX4_INFO("80010 tx: type=0/2 manifest=%u seq=%u flags=%u ts_ms=%u",
					 static_cast<unsigned>(status.manifest_version),
					 static_cast<unsigned>(status.notify_seq),
					 static_cast<unsigned>(status.flags),
					 static_cast<unsigned>(status.timestamp_ms));
				_last_log = status.timestamp;
			}
		}

		return sent;
	}
};

#endif // DEVICE_NOTIFY_HPP
