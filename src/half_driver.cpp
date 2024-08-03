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
    duty = set_duty_min;
    pi_pwm.clear();
    active_power = 0;
    output_power = 0;
    available_power = 0;
    cutoff_limit = 0;
    cutoff_limit_count = 0;
    dedect_pan = false;
    state = IDLE;
    *(uint16_t *)&info &= 0xF0FF;
}

/*************************************/

bool half_driver::burn()
{
    gpio_pin_set_dt(&sd_pin_spec, false);
    available_power = active_power;
    uint16_t avb_power_igbt = convert_igbt_temp_to_power(rms_ntc_igbt_val);
    uint16_t avb_power_plate = convert_plate_temp_to_power(rms_ntc_plate_val);
    available_power = (avb_power_igbt < available_power) ? avb_power_igbt : available_power;
    available_power = (avb_power_plate < available_power) ? avb_power_plate : available_power;
    uint32_t temp = (rms_current_val * rms_current_val) / 2 + (rms_current_val * 8);
    output_power = temp / 103;
    duty = (uint16_t)pi_pwm.update(available_power, output_power);

    // cutoff_limit = (9 * (available_power / 100)) + 100;

    // if(duty < cutoff_limit)
    // {
    //     if(++cutoff_limit_count > cutoff_limit_num)
    //     {
    //         return false;
    //     }
    // }
    // else
    // {
    //     cutoff_limit_count = 0;
    // }
    return true;
}

/*************************************/

bool half_driver::pulse()
{
    dedect_current = rms_current_val;
    //output_power = CONVERT_POWER(rms_input_volt_val, rms_current_val);
    //duty = (uint16_t)pi_pwm.update(100, output_power);

    gpio_pin_set_dt(&sd_pin_spec, true);
    return true;
}

/*************************************/

void half_driver::zero_cross_tick()
{
    rms_current_val = (rms_current_val == 0) ? 1 : rms_current_val;
    rms_current_val = (rms_current_val + ((rms_current_sum / rms_curr_sample_num) / rms_current_val)) / 2;

    //------- releated correnction ------
    //if(state == DEDECT)
    {
        if(&releated_1_spec)
        {
            if(releated_1_duty > set_duty_min)
            {
                uint16_t temp = releated_1_duty / 5;
                uint16_t temp2 = releated_1_duty / 10 - 19;
                temp = (temp > temp2) ? (temp - temp2) : 0;
                if(rms_current_val > temp)
                {
                    rms_current_val -= temp;
                }
            }
        }
        if(&releated_2_spec)
        {
            if(releated_2_duty > set_duty_min)
            {
                uint16_t temp = releated_2_duty / 5;
                uint16_t temp2 = releated_2_duty / 10 - 19;
                temp = (temp > temp2) ? (temp - temp2) : 0;
                if(rms_current_val > temp)
                {
                    rms_current_val -= temp;
                }
            }
        }
    }
    //---------------------

    //rms_current_val = sqrtf(rms_current_sum / rms_current_count);
    //rms_current_sum = 0;
    //rms_current_count = 0;

    rms_input_volt_val = (rms_input_volt_val == 0) ? 1 : rms_input_volt_val;
    rms_input_volt_val = (rms_input_volt_val + ((rms_input_volt_sum / rms_input_volt_sample_num) / rms_input_volt_val)) / 2;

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
            if(set_power > 0)
            {
                state = DEDECT;
                pulse_dedect_count = 0;
            }
            break;
        case DEDECT:
            ++pulse_dedect_count;
            if(set_power == 0)
            {
                stop();
            }
            else if(pulse_dedect_count == pulse_dedect_num)
            {
                gpio_pin_set_dt(&sd_pin_spec, false);
            }
            else if(pulse_dedect_count > pulse_dedect_num)
            {
                pulse_dedect_count = 0;
                *(uint16_t *)&info &= 0xF0FF;
                if(pulse())
                {
                    *(uint16_t *)&info |= 0x0F00;
                    if(set_power > 49)
                    {
                        state = BURN;
                    }
                }
            }
            break;
        case BURN:
            if(set_power > 49)
            {
                active_power = set_power;
                if(!burn())
                {
                    stop();
                }
            }
            else
            {
                stop();
            }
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
    return max_set_power;
}

/*************************************/

uint16_t half_driver::convert_plate_temp_to_power(uint32_t &t)
{
    return max_set_power;
}

/*************************************/
/*************************************/
/*************************************/

