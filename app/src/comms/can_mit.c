/*
 * can_mit.c - one command frame in, one state frame out. Frame layout: control/mit_frame.h
 */
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "comms/can_mit.h"
#include "control/mit_frame.h"

LOG_MODULE_REGISTER(can_mit, LOG_LEVEL_INF);

#ifndef CAN_MODE_FOR_TEST
#define CAN_MODE_FOR_TEST    0   /* the PC test sets this to loopback */
#endif

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

/* The fast loop may interrupt us anywhere: write the unused slot first, then switch to it. */
#define PUBLISH_COMMAND(cmd)                                                                     \
	do {                                                                                     \
		uint32_t next_ = joint.command_index ^ 1u;                                       \
		joint.command_slot[next_] = (cmd);                                               \
		compiler_barrier();                                                              \
		joint.command_index = next_;                                                     \
		joint.command_age = 0u;                                                          \
	} while (0)

/* Must exist: without a callback can_send() waits until the frame is out, and on_command() runs in
 * the CAN interrupt, where waiting would never end. A lost answer is harmless, the next one follows. */
static void on_answer_sent(const struct device *dev, int error, void *user)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(error);
	ARG_UNUSED(user);
}

static void on_command(const struct device *dev, struct can_frame *rx, void *user)
{
	struct can_frame tx = { .id = CAN_REPLY_ID };
	struct mit_command cmd;

	ARG_UNUSED(user);

	/* ----- 1: understand the frame ------------------------------------------------------------- */
	if (rx->flags & CAN_FRAME_FDF) {
		if (can_dlc_to_bytes(rx->dlc) != MIT_FD_LEN || !mit_unpack_fd(rx->data, &cmd)) {
			return;
		}
		PUBLISH_COMMAND(cmd);
	} else if (rx->dlc != MIT_COMMAND_LEN) {
		return;
	} else if (mit_is_special(rx->data)) {
		switch (rx->data[7]) {
		case MIT_SPECIAL_RUN:  joint.request = REQ_RUN; break;
		case MIT_SPECIAL_STOP: joint.request = REQ_IDLE; break;
		case MIT_SPECIAL_ZERO: joint.request = REQ_ZERO; break;
		case MIT_SPECIAL_CAL:  joint.request = REQ_CALIBRATE; break;
		}
	} else {
		cmd = mit_unpack(rx->data);
		PUBLISH_COMMAND(cmd);
	}

	/* ----- 2: answer with the present state ------------------------------------------------------- */
	if (rx->flags & CAN_FRAME_FDF) {
		const float state[4] = { joint.pos, joint.vel, joint.torque, joint.vbus };
		const uint16_t faults = (uint16_t)joint.faults;

		tx.flags = CAN_FRAME_FDF | CAN_FRAME_BRS;
		tx.dlc = can_bytes_to_dlc(MIT_FD_LEN);
		memcpy(&tx.data[0], state, sizeof(state));
		tx.data[16] = CAN_NODE_ID;
		tx.data[17] = (uint8_t)joint.mode;
		memcpy(&tx.data[18], &faults, sizeof(faults));
	} else {
		tx.dlc = MIT_REPLY_LEN;
		/* the winding if a sensor is in plug J3, else the power stage */
		float temp_c = joint.motor_temp_c > NO_SENSOR_C ? joint.motor_temp_c : joint.temp_c;

		mit_pack_reply(tx.data, CAN_NODE_ID, joint.pos, joint.vel, joint.torque, temp_c,
			       mit_error_code(joint.faults, joint.motor_temp_c));
	}
	(void)can_send(dev, &tx, K_NO_WAIT, on_answer_sent, NULL);
}

void can_mit_init(void)
{
	const struct can_filter only_me = { .id = CAN_NODE_ID, .mask = CAN_STD_ID_MASK };

	if (!device_is_ready(can_dev) || can_set_mode(can_dev, CAN_MODE_FD | CAN_MODE_FOR_TEST) != 0 ||
	    can_add_rx_filter(can_dev, on_command, NULL, &only_me) < 0 || can_start(can_dev) != 0) {
		LOG_ERR("CAN did not start");
	}
}
