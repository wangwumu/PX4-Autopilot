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

#ifndef DEVICE_QUERY_RESP_HPP
#define DEVICE_QUERY_RESP_HPP

#include <px4_platform_common/log.h>

#include <uORB/topics/device_query_response.h>

/**
 * DEVICE_QUERY_RESP (80012).
 *
 * The device_status module publishes one device_query_response per page; this
 * stream maps each uORB message to one 80012 frame. The topic is queued
 * (ORB_QUEUE_LENGTH = 8) so back-to-back pages are not overwritten before the
 * stream drains them.
 *
 * The response payload (15-byte header + records, 03 §5.1) is forwarded
 * verbatim as the opaque MAVLink payload.
 */
class MavlinkStreamDeviceQueryResp : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamDeviceQueryResp(mavlink); }

	static constexpr const char *get_name_static() { return "DEVICE_QUERY_RESP"; }
	// See DEVICE_NOTIFY.hpp: get_id() is a 16-bit lookup key, not the wire id.
	static constexpr uint16_t get_id_static() { return static_cast<uint16_t>(MAVLINK_MSG_ID_DEVICE_QUERY_RESP); }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		// Event-driven and not predictable: reserve no bandwidth for it.
		return 0;
	}

private:
	explicit MavlinkStreamDeviceQueryResp(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _response_sub{ORB_ID(device_query_response)};

	bool send() override
	{
		bool sent = false;

		static constexpr size_t MSG_SIZE = MAVLINK_MSG_ID_DEVICE_QUERY_RESP_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES;

		while ((_mavlink->get_free_tx_buf() >= MSG_SIZE) && _response_sub.updated()) {
			device_query_response_s resp{};

			if (!_response_sub.update(&resp)) {
				break;
			}

			mavlink_device_query_resp_t msg{};
			memcpy(msg.payload, resp.payload, sizeof(msg.payload));
			mavlink_msg_device_query_resp_send_struct(_mavlink->get_channel(), &msg);
			sent = true;

			// Verification aid (03 §12): one line per response page (queries are rare).
			PX4_INFO("80012 tx: code=%u result=%u qid=%u page=%u/%u count=%u class_status=%u",
				 static_cast<unsigned>(resp.device_code), static_cast<unsigned>(resp.result),
				 static_cast<unsigned>(resp.query_id), static_cast<unsigned>(resp.page_index),
				 static_cast<unsigned>(resp.page_count), static_cast<unsigned>(resp.count),
				 static_cast<unsigned>(resp.class_status));
		}

		return sent;
	}
};

#endif // DEVICE_QUERY_RESP_HPP
