/****************************************************************************
 *
 *   Copyright (C) 2023 PX4 Development Team. All rights reserved.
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

#include <gtest/gtest.h>
#include "ModeManagement.hpp"

#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/mode_completed.h>

static bool modeValid(uint8_t mode)
{
	return mode >= Modes::FIRST_EXTERNAL_NAV_STATE && mode <= Modes::LAST_EXTERNAL_NAV_STATE;
}

static int32_t readHash(int idx)
{
	char buffer[20];
	snprintf(buffer, sizeof(buffer), "COM_MODE%u_HASH", idx);
	param_t param = param_find(buffer);
	int32_t value{};
	param_get(param, &value);
	return value;
}

TEST(ModeManagementTest, Hashes)
{
	param_control_autosave(false);

	// Reset parameters
	for (int i = 0; i < Modes::MAX_NUM; ++i) {
		char buffer[20];
		snprintf(buffer, sizeof(buffer), "COM_MODE%u_HASH", i);
		param_t param = param_find(buffer);
		param_reset(param);
	}

	// Add full set of modes, which stores the hashes
	Modes modes;
	Modes::Mode mode;

	for (int i = 0; i < Modes::MAX_NUM; ++i) {
		snprintf(mode.name, sizeof(mode.name), "mode %i", i);
		EXPECT_EQ(modes.addExternalMode(mode), Modes::FIRST_EXTERNAL_NAV_STATE + i);
		EXPECT_EQ(readHash(i), events::util::hash_32_fnv1a_const(mode.name));
	}

	EXPECT_FALSE(modes.hasFreeExternalModes());

	// Remove all modes, except last
	for (int i = 0; i < Modes::MAX_NUM - 1; ++i) {
		snprintf(mode.name, sizeof(mode.name), "mode %i", i);
		EXPECT_TRUE(modes.removeExternalMode(Modes::FIRST_EXTERNAL_NAV_STATE + i, mode.name));
	}

	// Add some mode, ensure it gets the same index
	const int mode_to_add_idx = 3;
	snprintf(mode.name, sizeof(mode.name), "mode %i", mode_to_add_idx);
	EXPECT_EQ(modes.addExternalMode(mode), Modes::FIRST_EXTERNAL_NAV_STATE + mode_to_add_idx);

	// Try to add another one with the same name: should succeed, with the hash of the added index reset
	uint8_t added_mode_nav_state = modes.addExternalMode(mode);
	EXPECT_EQ(readHash(added_mode_nav_state - Modes::FIRST_EXTERNAL_NAV_STATE), 0);

	// 3 Modes are used now. Add N-3 new ones which must overwrite previous hashes
	for (int i = 0; i < Modes::MAX_NUM - 3; ++i) {
		snprintf(mode.name, sizeof(mode.name), "new mode %i", i);
		added_mode_nav_state = modes.addExternalMode(mode);
		EXPECT_TRUE(modeValid(added_mode_nav_state));
		EXPECT_EQ(readHash(added_mode_nav_state - Modes::FIRST_EXTERNAL_NAV_STATE),
			  events::util::hash_32_fnv1a_const(mode.name));
	}

	EXPECT_FALSE(modes.hasFreeExternalModes());
}

TEST(ModeManagementTest, VtolFixedwingSetpointRegistration)
{
	using mode_util::SetpointType;
	using mode_util::SetpointTypeResult;

	// A plain (non-VTOL) rotary wing cannot register the fixed-wing setpoint type.
	EXPECT_EQ(mode_util::isSetpointTypeValid(SetpointType::FixedwingLateralLongitudinal,
			vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false),
		  SetpointTypeResult::Unsupported);

	// A VTOL currently in multicopter form must still be able to register it, so it
	// can command its own first transition to fixed-wing from an external mode.
	EXPECT_EQ(mode_util::isSetpointTypeValid(SetpointType::FixedwingLateralLongitudinal,
			vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, true),
		  SetpointTypeResult::Success);

	// Already fixed-wing: valid regardless of is_vtol.
	EXPECT_EQ(mode_util::isSetpointTypeValid(SetpointType::FixedwingLateralLongitudinal,
			vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false),
		  SetpointTypeResult::Success);
}

namespace
{
constexpr uint8_t kVehicleType = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
constexpr bool kIsVtol = false;

// The tests step ModeManagement on simulated time, so the arming check timeouts take no real time.
// Starts later than the first arming check request interval, as in a running system.
constexpr hrt_abstime kStartTime = 10_s;
constexpr hrt_abstime kUpdateInterval = 10_ms;

register_ext_component_reply_s registerMode(ModeManagement &mode_management, hrt_abstime now,
		const register_ext_component_request_s &request)
{
	uORB::Subscription reply_sub{ORB_ID(register_ext_component_reply)};
	uORB::Publication<register_ext_component_request_s> request_pub{ORB_ID(register_ext_component_request)};
	request_pub.publish(request);

	ModeManagement::UpdateRequest update_request{};
	mode_management.update(now, kVehicleType, kIsVtol, false, vehicle_status_s::NAVIGATION_STATE_POSCTL, update_request);

	// Skip replies to requests published by other tests (uORB topics persist across tests)
	register_ext_component_reply_s reply{};

	while (reply_sub.update(&reply)) {
		if (reply.request_id == request.request_id) {
			return reply;
		}
	}

	reply = {};
	reply.success = false;
	reply.mode_id = -1;
	return reply;
}

register_ext_component_request_s modeRequest(const char *name, uint64_t request_id)
{
	register_ext_component_request_s request{};
	request.timestamp = hrt_absolute_time();
	request.request_id = request_id;
	strncpy(request.name, name, sizeof(request.name) - 1);
	request.px4_ros2_api_version = register_ext_component_request_s::LATEST_PX4_ROS2_API_VERSION;
	request.register_arming_check = true;
	request.register_mode = true;
	return request;
}
} // namespace

TEST(ModeManagementTest, HandoverOnModeCompletion)
{
	// GIVEN: an active external mode registered with Hold as handover mode, no executor in charge
	ExternalChecks external_checks;
	ModeManagement mode_management{external_checks};
	register_ext_component_request_s request = modeRequest("handover mode", 1001);
	request.enable_handover_mode = true;
	request.handover_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER;
	const register_ext_component_reply_s reply = registerMode(mode_management, kStartTime, request);
	ASSERT_TRUE(reply.success);
	ASSERT_TRUE(modeValid(reply.mode_id));

	// WHEN: the mode reports completion while armed
	mode_completed_s mode_completed{};
	mode_completed.timestamp = hrt_absolute_time();
	mode_completed.result = mode_completed_s::RESULT_SUCCESS;
	mode_completed.nav_state = reply.mode_id;
	uORB::Publication<mode_completed_s> mode_completed_pub{ORB_ID(mode_completed)};
	mode_completed_pub.publish(mode_completed);

	ModeManagement::UpdateRequest update_request{};
	mode_management.update(kStartTime + kUpdateInterval, kVehicleType, kIsVtol, true, reply.mode_id, update_request);

	// THEN: a switch to the handover mode is requested, also while armed
	EXPECT_TRUE(update_request.change_user_intended_nav_state);
	EXPECT_TRUE(update_request.allow_change_while_armed);
	EXPECT_EQ(update_request.user_intended_nav_state, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER);
}

TEST(ModeManagementTest, FallbackWhenActiveModeBecomesUnresponsive)
{
	// GIVEN: an active external mode registered with Position as fallback mode, which never answers arming checks
	ExternalChecks external_checks;
	ModeManagement mode_management{external_checks};
	register_ext_component_request_s request = modeRequest("fallback mode", 1002);
	request.enable_fallback_mode = true;
	request.fallback_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	const register_ext_component_reply_s reply = registerMode(mode_management, kStartTime, request);
	ASSERT_TRUE(reply.success);
	ASSERT_TRUE(modeValid(reply.mode_id));

	// WHEN: running armed updates until the mode is flagged unresponsive (a few seconds after registration)
	static constexpr hrt_abstime kMaxWaitTime = 6_s;
	hrt_abstime now = kStartTime;
	ModeManagement::UpdateRequest update_request{};

	while (!update_request.change_user_intended_nav_state && now < kStartTime + kMaxWaitTime) {
		now += kUpdateInterval;
		mode_management.update(now, kVehicleType, kIsVtol, true, reply.mode_id, update_request);
	}

	// THEN: a single switch to the fallback mode is requested, also while armed
	EXPECT_TRUE(update_request.change_user_intended_nav_state);
	EXPECT_TRUE(update_request.allow_change_while_armed);
	EXPECT_EQ(update_request.user_intended_nav_state, vehicle_status_s::NAVIGATION_STATE_POSCTL);

	ModeManagement::UpdateRequest next_update_request{};
	mode_management.update(now + kUpdateInterval, kVehicleType, kIsVtol, true, reply.mode_id, next_update_request);
	EXPECT_FALSE(next_update_request.change_user_intended_nav_state);
}

TEST(ModeManagementTest, NoFallbackDuringFailsafe)
{
	// GIVEN: an active external mode with a fallback mode, which never answers arming checks, and an active failsafe
	ExternalChecks external_checks;
	ModeManagement mode_management{external_checks};
	register_ext_component_request_s request = modeRequest("failsafe mode", 1004);
	request.enable_fallback_mode = true;
	request.fallback_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	const register_ext_component_reply_s reply = registerMode(mode_management, kStartTime, request);
	ASSERT_TRUE(reply.success);
	mode_management.setFailsafeState(true);

	// WHEN: running armed updates until well after the mode is flagged unresponsive
	static constexpr hrt_abstime kWaitTime = 5_s;
	bool change_requested = false;

	for (hrt_abstime now = kStartTime + kUpdateInterval; now < kStartTime + kWaitTime; now += kUpdateInterval) {
		ModeManagement::UpdateRequest update_request{};
		mode_management.update(now, kVehicleType, kIsVtol, true, reply.mode_id, update_request);
		change_requested |= update_request.change_user_intended_nav_state;
	}

	// THEN: no switch to the fallback mode is requested, the failsafe defines the mode
	EXPECT_TRUE(external_checks.isUnresponsive(reply.arming_check_id));
	EXPECT_FALSE(change_requested);
}

TEST(ModeManagementTest, FallbackRejectedForReplacementMode)
{
	// GIVEN: a mode replacing an internal mode, which already falls back to the replaced mode
	ExternalChecks external_checks;
	ModeManagement mode_management{external_checks};
	register_ext_component_request_s request = modeRequest("replacement mode", 1003);
	request.enable_replace_internal_mode = true;
	request.replace_internal_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
	request.enable_fallback_mode = true;
	request.fallback_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER;

	// WHEN: registering it with a fallback mode
	const register_ext_component_reply_s reply = registerMode(mode_management, kStartTime, request);

	// THEN: the registration is rejected
	EXPECT_FALSE(reply.success);
	EXPECT_EQ(reply.mode_id, -1);
}
