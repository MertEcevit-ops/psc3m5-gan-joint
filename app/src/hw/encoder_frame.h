/*
 * encoder_frame.h - what a TLI5012B angle frame looks like. No hardware here, tested on the PC.
 *
 *   sent:     0x8021 (read 1 word from address 0x02 = angle)   0xFFFF    0xFFFF
 *   received: -                                                angle     safety word
 *   angle word:  bit 15 = new value, bits 14..0 = angle (32768 steps per turn)
 *   safety word: bits 14..12 = status (all 1 = good), bits 7..0 = CRC of command and angle
 */
#ifndef ENCODER_FRAME_H_
#define ENCODER_FRAME_H_

#include <stdbool.h>
#include <stdint.h>

#define TLI5012_READ_ANGLE   0x8021u
#define TLI5012_STATUS_OK    0x7000u

/* CRC-8 SAE J1850: polynomial 0x1D, start 0xFF, inverted at the end */

__attribute__((always_inline))
static inline uint8_t crc8_byte(uint8_t crc, uint8_t byte)
{
	static const uint8_t table[16] = { /* 4 bits at a time: small and quick */
		0x00, 0x1D, 0x3A, 0x27, 0x74, 0x69, 0x4E, 0x53,
		0xE8, 0xF5, 0xD2, 0xCF, 0x9C, 0x81, 0xA6, 0xBB,
	};

	crc ^= byte;
	crc = (uint8_t)(crc << 4) ^ table[crc >> 4];
	crc = (uint8_t)(crc << 4) ^ table[crc >> 4];
	return crc;
}

__attribute__((always_inline))
static inline uint8_t tli5012_crc(uint16_t command, uint16_t angle)
{
	uint8_t crc = 0xFF;

	crc = crc8_byte(crc, command >> 8);
	crc = crc8_byte(crc, command & 0xFF);
	crc = crc8_byte(crc, angle >> 8);
	crc = crc8_byte(crc, angle & 0xFF);
	return (uint8_t)~crc;
}

__attribute__((always_inline))
static inline bool tli5012_decode(uint16_t angle_word, uint16_t safety_word, uint16_t *angle15)
{
	*angle15 = angle_word & 0x7FFFu;
	return (safety_word & TLI5012_STATUS_OK) == TLI5012_STATUS_OK &&
	       (safety_word & 0xFFu) == tli5012_crc(TLI5012_READ_ANGLE, angle_word);
}

#endif
