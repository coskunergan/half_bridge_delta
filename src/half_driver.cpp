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
    dedect_cutoff_limit = 0;
    cutoff_limit_count = 0;
    //dedect_current_sum = 250 * 250 * dedect_current_num[0];
    dedect_pan = false;
    state = IDLE;
    *(uint16_t *)&info &= 0xF0FF;
}

/*************************************/

bool half_driver::burn()
{
    //---------------
    // if(&next)
    // {
    //     if(next.state == DEDECT_PULSE)
    //     {
    //         if((next.pulse_dedect_count == (next.pulse_dedect_num - 2)) || (next.pulse_dedect_count == next.pulse_dedect_num - 1))
    //         {
    //             gpio_pin_set_dt(&sd_pin_spec, true);
    //             return true;
    //         }
    //     }
    // }
    //---------------

    gpio_pin_set_dt(&sd_pin_spec, false);
    available_power = active_power;
    uint16_t avb_power_igbt = convert_igbt_temp_to_power(rms_ntc_igbt_val);
    uint16_t avb_power_plate = convert_plate_temp_to_power(rms_ntc_plate_val);
    available_power = (avb_power_igbt < available_power) ? avb_power_igbt : available_power;
    available_power = (avb_power_plate < available_power) ? avb_power_plate : available_power;
    uint32_t temp = (rms_current_val * rms_current_val) / 2 + (rms_current_val * 8);// convert power
    output_power = temp / 89;// convert power
    duty = (uint16_t)pi_pwm.update(available_power, output_power);

    dedect_cutoff_limit = (9 * (available_power / 100)) + 75;
    if(duty < dedect_cutoff_limit)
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
    current_balance = (current_balance == 0) ? 1 : current_balance;
    current_balance = (current_balance + ((current_balance_sum / current_balance_num) / current_balance)) / 2;

    uint32_t temp = (rms_current_val > current_balance) ? (rms_current_val - current_balance) : 0;

    dedect_current_sum[4] -= dedect_current_sum[4] / dedect_current_num[4];
    dedect_current_sum[4] += temp * temp;
    dedect_current[4] = (dedect_current[4] == 0) ? 1 : dedect_current[4];
    dedect_current[4] = (dedect_current[4] + ((dedect_current_sum[4] / dedect_current_num[4]) / dedect_current[4])) / 2;

    duty = set_duty_min;
    gpio_pin_set_dt(&sd_pin_spec, true);
    dedect_cutoff_limit = 120;

    if(dedect_current[4] < dedect_cutoff_limit)
    {
        return true;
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
            if(++pulse_dedect_count > pulse_dedect_num)
            {
                pulse_dedect_count = 0;
            }
            duty = set_duty_min;
            if(set_power > 0)
            {
                state = DEDECT_PULSE;
            }
            break;
        case DEDECT_PULSE:
            //------- SYNC ---------
            if(&prev)
            {
                if(prev.state == DEDECT_PULSE)
                {
                    if(dedect_sync == false && (pulse_dedect_count <= (pulse_dedect_num / 2)))
                    {
                        if((prev.pulse_dedect_count - pulse_dedect_count) != (pulse_dedect_num / 4))
                        {
                            --pulse_dedect_count;
                        }
                        else
                        {
                            dedect_sync = true;
                        }
                    }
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
                current_balance_sum -= current_balance_sum / current_balance_num;
                current_balance_sum += rms_current_val * rms_current_val;
            }
            else if(pulse_dedect_count > (pulse_dedect_num - 4))
            {
                size_t index = pulse_dedect_count - (pulse_dedect_num - 3);
                uint16_t temp = (rms_current_val > current_balance) ? (rms_current_val - current_balance) : 0;

                dedect_current_sum[index] -= dedect_current_sum[index] / dedect_current_num[index];
                dedect_current_sum[index] += temp * temp;
                dedect_current[index] = (dedect_current[index] == 0) ? 1 : dedect_current[index];
                dedect_current[index] = (dedect_current[index] + ((dedect_current_sum[index] / dedect_current_num[index]) / dedect_current[index])) / 2;

                duty = (set_duty_min + ((pulse_dedect_count - (pulse_dedect_num - 4)) * 20));
            }
            break;
        case BURN:
            if(++pulse_dedect_count > pulse_dedect_num)
            {
                pulse_dedect_count = 0;
            }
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

