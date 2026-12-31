/*
 * test_can.c - the real can_mit.c on Zephyr's simulated CAN bus. The test plays the robot computer.
 */
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "comms/can_mit.h"
#include "control/mit_frame.h"

struct joint joint;     /* normally written by the fast loop */

static const struct device *const bus = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));
CAN_MSGQ_DEFINE(replies, 8);

#define SEND(node, flags_, ...)                                                                  \
	do {                                                                                     \
		const uint8_t bytes_[] = { __VA_ARGS__ };                                        \
		struct can_frame f_ = { .id = (node), .flags = (flags_),                         \
					.dlc = can_bytes_to_dlc(sizeof(bytes_)) };               \
		memcpy(f_.data, bytes_, sizeof(bytes_));                                         \
		zassert_ok(can_send(bus, &f_, K_MSEC(100), NULL, NULL));                         \
	} while (0)
#define SPECIAL(code)        SEND(CAN_NODE_ID, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, (code))
#define EXPECT_REPLY(f)      zassert_ok(k_msgq_get(&replies, &(f), K_MSEC(100)), "no answer")
#define EXPECT_SILENCE()                                                                         \
	do {                                                                                     \
		struct can_frame f_;                                                             \
		zassert_not_ok(k_msgq_get(&replies, &f_, K_MSEC(50)), "unexpected answer");      \
	} while (0)
#define ACTIVE_COMMAND       joint.command_slot[joint.command_index]

static void *setup(void)
{
	const struct can_filter master = { .id = CAN_REPLY_ID, .mask = CAN_STD_ID_MASK };

	can_mit_init();
	zassert_true(can_add_rx_filter_msgq(bus, &replies, &master) >= 0);
	return NULL;
}

static void before(void *f)
{
	ARG_UNUSED(f);
	k_msgq_purge(&replies);
	memset(&joint, 0, sizeof(joint));
	joint.command_age = 999;
}

ZTEST(can, test_command_arrives_and_state_comes_back)
{
	struct can_frame reply;

	joint.pos = P_MAX_RAD / 2.0f;
	joint.vel = 0.0f;
	joint.temp_c = 42.0f;
	joint.motor_temp_c = NO_SENSOR_C;
	/* p = max, v = 0, kp = max / 2, kd = max, t = 0 */
	SEND(CAN_NODE_ID, 0, 0xFF, 0xFF, 0x7F, 0xF8, 0x00, 0xFF, 0xF7, 0xFF);
	EXPECT_REPLY(reply);

	zassert_within(ACTIVE_COMMAND.p, P_MAX_RAD, 0.001f);
	zassert_within(ACTIVE_COMMAND.v, 0.0f, 0.02f);
	zassert_within(ACTIVE_COMMAND.kp, KP_MAX / 2.0f, KP_MAX / 4095.0f);
	zassert_within(ACTIVE_COMMAND.kd, KD_MAX, 0.001f);
	zassert_within(ACTIVE_COMMAND.t_ff, 0.0f, 1.01f * T_MAX_NM / 4095.0f);
	zassert_equal(joint.command_age, 0, "the timeout must restart");

	zassert_equal(reply.dlc, MIT_REPLY_LEN);
	zassert_equal(reply.data[0], CAN_NODE_ID);
	zassert_within((reply.data[1] << 8) | reply.data[2], 49151, 2);  /* 3/4 of 65535 */
	zassert_equal(reply.data[6], 42 + 40, "no winding sensor: temperature of the power stage");
	zassert_equal(reply.data[7], 0);
}

/* the codes of the CubeMars AK manual; a master for those actuators must understand this joint */
ZTEST(can, test_error_codes)
{
	static const struct { uint32_t faults; float motor_temp_c; uint8_t code; } cases[] = {
		{ 0, NO_SENSOR_C, 0 },
		{ 0, MOTOR_TEMP_MAX_C + 1.0f, 1 },
		{ FAULT_HW_TRIP, NO_SENSOR_C, 2 }, { FAULT_OVER_CURRENT, NO_SENSOR_C, 2 },
		{ FAULT_SUPPLY_SWITCH, NO_SENSOR_C, 2 },
		{ FAULT_OVER_VOLTAGE, NO_SENSOR_C, 3 }, { FAULT_UNDER_VOLTAGE, NO_SENSOR_C, 4 },
		{ FAULT_ENCODER, NO_SENSOR_C, 5 }, { FAULT_OVER_TEMP, NO_SENSOR_C, 6 },
		{ FAULT_CALIBRATION, NO_SENSOR_C, 7 },
		{ FAULT_ANALOG, NO_SENSOR_C, 8 }, { FAULT_OVERRUN, NO_SENSOR_C, 8 },
		{ FAULT_UNDER_VOLTAGE | FAULT_HW_TRIP | FAULT_OVERRUN, 150.0f, 2 }, /* the worst wins */
	};
	struct can_frame reply;

	joint.temp_c = 30.0f;
	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		joint.faults = cases[i].faults;
		joint.motor_temp_c = cases[i].motor_temp_c;
		SEND(CAN_NODE_ID, 0, 0x7F, 0xFF, 0x7F, 0xF0, 0, 0, 0x07, 0xFF);
		EXPECT_REPLY(reply);
		zassert_equal(reply.data[7], cases[i].code, "case %u: code %u", (unsigned int)i,
			      reply.data[7]);
		zassert_equal(reply.data[6], (cases[i].motor_temp_c > NO_SENSOR_C ?
					      (int)cases[i].motor_temp_c : 30) + 40);
	}
}

ZTEST(can, test_new_command_uses_the_other_slot)
{
	struct can_frame reply;
	uint32_t slot = joint.command_index;

	joint.command_slot[slot].kp = 123.0f;
	SEND(CAN_NODE_ID, 0, 0, 0, 0, 0, 0, 0, 0, 0);
	EXPECT_REPLY(reply);
	zassert_not_equal(joint.command_index, slot);
	zassert_equal(joint.command_slot[slot].kp, 123.0f, "the fast loop may be reading this one");
}

ZTEST(can, test_special_frames)
{
	struct can_frame reply;
	uint32_t slot = joint.command_index;

	SPECIAL(MIT_SPECIAL_RUN);  EXPECT_REPLY(reply); zassert_equal(joint.request, REQ_RUN);
	SPECIAL(MIT_SPECIAL_STOP); EXPECT_REPLY(reply); zassert_equal(joint.request, REQ_IDLE);
	SPECIAL(MIT_SPECIAL_ZERO); EXPECT_REPLY(reply); zassert_equal(joint.request, REQ_ZERO);
	SPECIAL(MIT_SPECIAL_CAL);  EXPECT_REPLY(reply); zassert_equal(joint.request, REQ_CALIBRATE);
	zassert_equal(joint.command_index, slot, "FF FF .. is not a position command");
	zassert_equal(joint.command_age, 999);
}

ZTEST(can, test_wrong_frames_change_nothing)
{
	uint32_t slot = joint.command_index;

	SEND(CAN_NODE_ID + 1, 0, 1, 2, 3, 4, 5, 6, 7, 8);   /* for another joint */
	SEND(CAN_NODE_ID, 0, 1, 2, 3);                      /* too short         */
	SEND(CAN_NODE_ID, CAN_FRAME_FDF, 1, 2, 3, 4, 5, 6, 7, 8); /* FD, wrong length */
	EXPECT_SILENCE();
	zassert_equal(joint.command_index, slot);
	zassert_equal(joint.command_age, 999);
}

ZTEST(can, test_can_fd_floats)
{
	const float good[5] = { 1.25f, -2.0f, 80.0f, 1.5f, 3.0f };
	const float bad[5] = { 1.25f, -2.0f, 80.0f, KD_MAX * 2.0f, 3.0f };
	struct can_frame f = { .id = CAN_NODE_ID, .flags = CAN_FRAME_FDF | CAN_FRAME_BRS,
			       .dlc = can_bytes_to_dlc(MIT_FD_LEN) }, reply;
	float state[4];
	uint16_t faults;

	joint.pos = 0.75f;
	joint.vbus = 48.5f;
	joint.mode = MODE_FAULT;
	joint.faults = FAULT_OVER_TEMP;
	memcpy(f.data, good, sizeof(good));
	zassert_ok(can_send(bus, &f, K_MSEC(100), NULL, NULL));
	EXPECT_REPLY(reply);
	zassert_mem_equal(&ACTIVE_COMMAND, good, sizeof(good));
	zassert_true(reply.flags & CAN_FRAME_FDF);
	memcpy(state, reply.data, sizeof(state));
	memcpy(&faults, &reply.data[18], sizeof(faults));
	zassert_equal(state[0], 0.75f);
	zassert_equal(state[3], 48.5f);
	zassert_equal(reply.data[17], MODE_FAULT);
	zassert_equal(faults, FAULT_OVER_TEMP);

	memcpy(f.data, bad, sizeof(bad));                    /* gain out of range */
	zassert_ok(can_send(bus, &f, K_MSEC(100), NULL, NULL));
	EXPECT_SILENCE();
	zassert_mem_equal(&ACTIVE_COMMAND, good, sizeof(good));
}

ZTEST_SUITE(can, NULL, setup, before, NULL, NULL);
