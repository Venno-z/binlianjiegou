#ifndef __CONFIG_H
#define __CONFIG_H


#define     SCAN_KEYBOARD_PERIOD                        100
#define     ROBOT_MANNUAL_CTRL_PER_STEP_DISPLACEMENT    1

#define     GEAR_RATIO          10
#define     PULSE_PER_RAD       3200
#define     MOTO_COEFF_DEG      (GEAR_RATIO * PULSE_PER_RAD) / 360

#define     ARM1_ZERO_POINT                 1000
#define     ARM2_ZERO_POINT                 1000
#define     ARM3_ZERO_POINT                 1000
#define     ARM1_90DEG_POINT                1875
#define     ARM2_90DEG_POINT                1875
#define     ARM3_90DEG_POINT                1875
#define     DEG_TO_VOLTAGE_COEFF            (double)(90/(double)(ARM1_90DEG_POINT - ARM1_ZERO_POINT))    //要在这里面加上强制(double)，否则算出来是0
#define     RST_ARM_SPEED                   10
#define     RST_ARM_DISPLACEMENT            2
#define     RST_ROBOT_VOLTAGE_ERR           15


#endif