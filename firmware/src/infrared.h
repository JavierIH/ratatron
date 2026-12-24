#ifndef INFRARED_H
#define INFRARED_H

#include <stdint.h>

// Four IR sensors on ADC1, sampled by circular DMA; each reading averages the last IR_OVERSAMPLE conversions.

#define IR_OVERSAMPLE 16

typedef enum { IR_FL, IR_FR, IR_SL, IR_SR, IR_COUNT } ir_sensor_t;

void IR_Init(void);
uint16_t ir_raw(ir_sensor_t ir);    // averaged ADC counts, 0..4095
float ir_mm(ir_sensor_t ir);        // calibrated distance, clamped to 0..400 mm, the light taken off
void ir_set_light(float raw);       // counts the room's light adds to every sensor, for ir_mm() to take off
float ir_light(void);
float ir_mm_of(ir_sensor_t ir, float raw);  // the distance a raw reading (counts) means
const char *ir_calibration_text(ir_sensor_t ir);   // "a, b, c, d" exactly as compiled

#endif // INFRARED_H
