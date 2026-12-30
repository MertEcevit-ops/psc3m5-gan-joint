/*
 * calibration_store.c - one 512-byte flash row, written with Infineon's PDL (Zephyr has no flash
 * driver for this chip yet). Erasing and writing stops the CPU: only call it with the bridge off.
 */
#include <math.h>
#include <string.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/crc.h>

#include "cy_pdl.h"
#include "hw/calibration_store.h"

#define ROW_ADDRESS          (DT_REG_ADDR(DT_NODELABEL(flash0)) +                                \
			      DT_REG_ADDR(DT_NODELABEL(calibration_partition)))
#define ROW_SIZE             512u
#define MAGIC                0x474A4331u     /* "GJC1": change it when the layout changes */

union row {
	struct {
		uint32_t magic;
		float enc_offset, enc_dir, zero_pos;
		uint32_t crc;
	} v;
	uint32_t words[ROW_SIZE / 4u];
};
#define ROW_CRC(r)           crc32_ieee((const uint8_t *)(r), offsetof(union row, v.crc))

void calibration_load(struct joint *j)
{
	const union row *r = (const union row *)ROW_ADDRESS;

	j->enc_dir = 1.0f;
	if (r->v.magic == MAGIC && r->v.crc == ROW_CRC(r)) {
		j->enc_offset = r->v.enc_offset;
		j->enc_dir = r->v.enc_dir;
		j->zero_pos = r->v.zero_pos;
		j->calibrated = true;
	}
}

bool calibration_save(const struct joint *j)
{
	static union row r;

	memset(&r, 0, sizeof(r));
	r.v.magic = MAGIC;
	r.v.enc_offset = j->enc_offset;
	r.v.enc_dir = j->enc_dir;
	r.v.zero_pos = j->zero_pos;
	r.v.crc = ROW_CRC(&r);
	return Cy_Flash_EraseRow(ROW_ADDRESS) == CY_FLASH_DRV_SUCCESS &&
	       Cy_Flash_ProgramRow(ROW_ADDRESS, r.words) == CY_FLASH_DRV_SUCCESS &&
	       memcmp((const void *)ROW_ADDRESS, &r, sizeof(r)) == 0;
}
