#ifndef INFRARED_H
#define INFRARED_H

#include <stdint.h>

// Four IR sensors on ADC1, sampled by circular DMA; each reading averages the last IR_OVERSAMPLE conversions.

#define IR_OVERSAMPLE 16

typedef enum { IR_FL, IR_FR, IR_SL, IR_SR, IR_COUNT } ir_sensor_t;

void IR_Init(void);
uint16_t ir_raw(ir_sensor_t ir);    // averaged ADC counts, 0..4095
float ir_mm(ir_sensor_t ir);        // calibrated distance, clamped to 0..400 mm, the light taken off
void ir_set_light(float raw);       // counts the sides read over home's on the centre line, for ir_mm() to take off
float ir_light(void);
float ir_mm_of(ir_sensor_t ir, float raw);  // the distance a raw reading (counts) means
// A reading as it would be at home, where the cubics were fitted, with `light` counts more than there on the centre line. Less
// (< 0): walls that reflect less, a share of any reading. More: walls that reflect more, or a room's light, the same at any
// distance; one number cannot tell them apart: half of each.
#define IR_CENTRE_RAW 806.0f        // SL and SR on the centre line: 905 and 707
static inline float ir_as_home(float raw, float light){
    const float share = raw * (1.0f / IR_CENTRE_RAW);
    return raw - light * (light < 0.0f ? share : 0.5f + 0.5f * share);
}
const char *ir_calibration_text(ir_sensor_t ir);   // "a, b, c, d" exactly as compiled

#endif // INFRARED_H
