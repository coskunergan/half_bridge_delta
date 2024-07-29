/*
    Half Bridge Driver Project Cpp file

    Created on: June 27, 2024

    Author: Coskun ERGAN
*/

#include "half_driver.h"

/*************************************/
/*************************************/
/*************************************/

void half_driver::stop()
{
    gpio_pin_set_dt(&sd_pin_spec, true);
    duty = 40;
    pi_pwm.clear();
    output_power = 0;
}

/*************************************/

void half_driver::zero_cross_tick()
{
    rms_current_val = (rms_current_val == 0) ? 1 : rms_current_val;
    rms_current_val = (rms_current_val + ((rms_current_sum / rms_curr_sample_num) / rms_current_val)) / 2;

    rms_input_volt_val = (rms_input_volt_val == 0) ? 1 : rms_input_volt_val;
    rms_input_volt_val = (rms_input_volt_val + ((rms_input_volt_sum / rms_sample_num) / rms_input_volt_val)) / 2;

    rms_ntc_igbt_val = (rms_ntc_igbt_val == 0) ? 1 : rms_ntc_igbt_val;
    rms_ntc_igbt_val = (rms_ntc_igbt_val + ((rms_ntc_igbt_sum / rms_sample_num) / rms_ntc_igbt_val)) / 2;

    rms_ntc_diode_val = (rms_ntc_diode_val == 0) ? 1 : rms_ntc_diode_val;
    rms_ntc_diode_val = (rms_ntc_diode_val + ((rms_ntc_diode_sum / rms_sample_num) / rms_ntc_diode_val)) / 2;

    rms_ntc_plate_val = (rms_ntc_plate_val == 0) ? 1 : rms_ntc_plate_val;
    rms_ntc_plate_val = (rms_ntc_plate_val + ((rms_ntc_plate_sum / rms_sample_num) / rms_ntc_plate_val)) / 2;

    uint8_t fan_igbt = 0;
    uint8_t fan_diode = 0;
    if(rms_ntc_igbt_val > 2400)
    {
        fan_igbt = (rms_ntc_igbt_val - 2400) / 100;
        fan_igbt = (fan_igbt > 15) ? 15 : fan_igbt;
    }
    if(rms_ntc_diode_val > 2400)
    {
        fan_diode = (rms_ntc_diode_val - 2400) / 100;
        fan_diode = (fan_diode > 15) ? 15 : fan_diode;
    }
    *(uint8_t *)&info &= 0xF0;
    *(uint8_t *)&info |= MAX(fan_igbt, fan_diode);

    switch(state)
    {
        case IDLE:
            if(set_power > 99)
            {
                state = BURN;
            }
            else if(set_power > 0)
            {
                state = TRIGGER;
            }
            break;
        case BURN:
            if(set_power < 100)
            {
                state = IDLE;
                stop();
            }
            else
            {
                gpio_pin_set_dt(&sd_pin_spec, false);
                uint16_t avb_power_igbt = convert_igbt_temp_to_power(rms_ntc_igbt_val);
                uint16_t avb_power_plate = convert_plate_temp_to_power(rms_ntc_plate_val);
                available_power = set_power;
                available_power = (avb_power_igbt < available_power) ? avb_power_igbt : available_power;
                available_power = (avb_power_plate < available_power) ? avb_power_plate : available_power;
                output_power = CONVERT_POWER(rms_input_volt_val, rms_current_val);
                duty = (uint16_t)pi_pwm.update(available_power, output_power);
            }
            break;
        case TRIGGER:
            state = IDLE;
            break;
    }

    voltage = CONVERT_VOLTAGE(rms_input_volt_val);

    config->base->PWMLOAD |= FTM_PWMLOAD_LDOK_MASK;// update

    ++zero_cross_count;
}

/*************************************/

void half_driver::second_tick()
{
    rms_frequency_sum -= rms_frequency_sum / rms_freq_sample_num;
    uint16_t frequency = zero_cross_count / 2;
    rms_frequency_sum += frequency * frequency;
    rms_frequency_val = (rms_frequency_val == 0) ? 1 : rms_frequency_val;
    rms_frequency_val = (rms_frequency_val + ((rms_frequency_sum / rms_freq_sample_num) / rms_frequency_val)) / 2;
    zero_cross_count = 0;
}

/*************************************/

uint16_t half_driver::convert_igbt_temp_to_power(uint32_t &t)
{
    return 1200;
}

/*************************************/

uint16_t half_driver::convert_plate_temp_to_power(uint32_t &t)
{
    return 1200;
}

/*************************************/
/*************************************/
/*************************************/

