/* calibration_store.h - encoder offset, direction and zero position in the last flash row */
#ifndef CALIBRATION_STORE_H_
#define CALIBRATION_STORE_H_
#include "control/joint.h"
void calibration_load(struct joint *j);
bool calibration_save(const struct joint *j);
#endif
