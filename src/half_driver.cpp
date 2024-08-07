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
    dedect_succes_count = 0;
    active_power = 0;
    output_power = 0;
    available_power = 0;
    cutoff_limit = 0;
    cutoff_limit_count = 0;
    dedect_pan = false;
    dedect_sync = false;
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
    uint32_t temp = (rms_current_val * rms_current_val) / 2 + (rms_current_val * 8);// convert power
    output_power = temp / 103;// convert power
    duty = (uint16_t)pi_pwm.update(available_power, output_power);

    cutoff_limit = (9 * (available_power / 100)) + 100;
    if(duty < cutoff_limit)
    {
        if(++cutoff_limit_count > cutoff_limit_num)
        {
            return false;
        }
    }
    else
    {
        cutoff_limit_count = 0;
    }
    return true;
}

/*************************************/

bool half_driver::dedect_pulse()
{
    current_balanmce_sum /= pulse_dedect_num - 5;
    dedect_current = rms_current_val - current_balanmce_sum;
    current_balanmce_sum = 0;
    duty = 100;
    gpio_pin_set_dt(&sd_pin_spec, true);

    if(total_power == 0)
    {
        cutoff_limit = 16;
    }
    else
    {
        cutoff_limit = 16 + (total_power / 75);
    }

    if((&releated_driver_1) && (&releated_driver_2))
    {
        if(releated_driver_1.duty > set_duty_min * 2)
        {
            uint32_t temp = releated_driver_1.duty;
            //--------------
            if(&releated_driver_1.releated_driver_1 && (releated_driver_1.releated_driver_1.duty > set_duty_min * 2))
            {
                uint32_t t = ((270 * 1000) / temp);
                temp *= 100;
                temp /= t;
                cutoff_limit = temp;
            }
            else
            {
                //--------------
                uint32_t temp2 = (temp * temp) / 2 + (temp * 8);
                temp2 /= 900;
                temp2 += 20;
                cutoff_limit = temp2;
            }
        }
        if(releated_driver_2.duty > set_duty_min * 2)
        {
            uint32_t temp = releated_driver_2.duty;
            //--------------
            if(&releated_driver_2.releated_driver_2 && (releated_driver_2.releated_driver_2.duty > set_duty_min * 2))
            {
                uint32_t t = ((270 * 1000) / temp);
                temp *= 100;
                temp /= t;
                cutoff_limit = MAX(temp, cutoff_limit);
            }
            else
            {
                //--------------
                uint32_t temp2 = (temp * temp) / 2 + (temp * 8);
                temp2 /= 900;
                temp2 += 20;
                cutoff_limit = MAX(temp2, cutoff_limit);
            }
        }
    }
    else
    {
        if(&releated_driver_1)
        {
            if(releated_driver_1.duty > set_duty_min * 2)
            {
                uint32_t temp = releated_driver_1.duty;
                //--------------
                if(&releated_driver_1.releated_driver_1 && (releated_driver_1.releated_driver_1.duty > set_duty_min * 2))
                {
                    uint32_t t = ((270 * 1000) / temp);
                    temp *= 100;
                    temp /= t;
                    cutoff_limit = temp;
                }
                else
                {
                    //--------------
                    uint32_t temp2 = (temp * temp) / 2 + (temp * 8);
                    temp2 /= 900;
                    temp2 += 20;
                    cutoff_limit = temp2;
                }
            }
        }
        if(&releated_driver_2)
        {
            if(releated_driver_2.duty > set_duty_min * 2)
            {
                uint32_t temp = releated_driver_2.duty;
                if(&releated_driver_2.releated_driver_2 && (releated_driver_2.releated_driver_2.duty > set_duty_min * 2))
                {
                    uint32_t t = ((270 * 1000) / temp);
                    temp *= 100;
                    temp /= t;
                    cutoff_limit = temp;
                }
                else
                {
                    //--------------
                    uint32_t temp2 = (temp * temp) / 2 + (temp * 8);
                    temp2 /= 900;
                    temp2 += 20;
                    cutoff_limit = temp2;
                }
            }
        }
    }
    if(dedect_current < cutoff_limit)
    {
        if(++dedect_succes_count > 2)
        {
            dedect_succes_count = 3;
            return true;
        }
    }
    else
    {
        dedect_succes_count = 0;
    }
    return false;
}

/*************************************/

void half_driver::zero_cross_tick()
{
    rms_current_val = (rms_current_val == 0) ? 1 : rms_current_val;
    rms_current_val = (rms_current_val + ((rms_current_sum / rms_curr_sample_num) / rms_current_val)) / 2;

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
        default:
        case IDLE:
            duty = set_duty_min;
            if(set_power > 0)
            {
                state = DEDECT_PULSE;
                pulse_dedect_count = 0;
            }
            break;
        case DEDECT_PULSE:
            duty = set_duty_min;
            //------- SYNC ---------
            if(&releated_driver_1)
            {
                if(releated_driver_1.state == DEDECT_PULSE)
                {
                    if(dedect_sync == false && (pulse_dedect_count <= (pulse_dedect_num / 2)))
                    {
                        if((releated_driver_1.pulse_dedect_count - pulse_dedect_count) != (pulse_dedect_num / 4))
                        {
                            --pulse_dedect_count;
                        }
                        else
                        {
                            dedect_sync = true;
                        }
                    }
                }
                else
                {
                    dedect_sync = false;
                }
            }
            //-----------------------
            ++pulse_dedect_count;

            if(set_power == 0)
            {
                stop();
            }
            else if(pulse_dedect_count == pulse_dedect_num - 4)
            {
                gpio_pin_set_dt(&sd_pin_spec, false);
            }
            else if(pulse_dedect_count > pulse_dedect_num)
            {
                pulse_dedect_count = 0;
                *(uint16_t *)&info &= 0xF0FF;
                if(dedect_pulse())
                {
                    *(uint16_t *)&info |= 0x0F00;
                    if(set_power > 199)
                    {
                        state = BURN;
                    }
                }
            }
            else if(pulse_dedect_count < pulse_dedect_num - 4)
            {
                current_balanmce_sum += rms_current_val;
            }
            break;
        case BURN:
            if(set_power > 199)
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

