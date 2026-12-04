#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#include <stdint.h>
/* Servo calibration only. Chassis config is outside this file. */
#define ENCLOSURE_ACTION_TIME_MS              2500U

/* Enclosure pulse calibration.
 * Servo 1 = PA6/TIM3_CH1, Servo 2 = PA7/TIM3_CH2.
 * Motor-profile maintenance does not alter enclosure calibration.
 */
#define SERVO1_UP_US                          1040U
#define SERVO1_DOWN_US                        1500U
#define SERVO2_UP_US                          1040U
#define SERVO2_DOWN_US                        1500U

#define SERVO_SAFE_MIN_US                       100U
#define SERVO_SAFE_MAX_US                      2500U


#endif
