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
    duty_sync = false;
    duty = set_duty_min;
    duty_ramp = set_duty_min;
    pi_pwm.clear();
    active_power = 0;
    output_power = 0;
    available_power = 0;
    dedect_cutoff_limit = 0;
    output_power_sum = 0;
    available_power_sum = 0;
    cutoff_limit_count = start_cutoff_limit_num;
    dedect_current_sum = 250 * 250 * dedect_current_num;
    current_balance_sum = 250 * 250 * current_balance_num;
    dedect_pan = false;
    state = IDLE;
    dedect_current_min = 9999;
    power_limit_count = power_limit_num;
    power_low_limit_count = power_low_limit_num * 5;
    if(dedect_balance_reg < (active_dedect_limit / 2))
    {
        dedect_balance_reg += 3;
    }
    dedect_balance_count = dedect_balance_num;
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
    uint16_t avb_power_igbt = convert_igbt_temp_to_power((rms_ntc_igbt_val > rms_ntc_diode_val) ? rms_ntc_igbt_val : rms_ntc_diode_val);
    uint16_t avb_power_plate = convert_plate_temp_to_power(rms_ntc_plate_val);
    available_power = (avb_power_igbt < available_power) ? avb_power_igbt : available_power;
    available_power = (avb_power_plate < available_power) ? avb_power_plate : available_power;
    uint32_t temp = (rms_current_val * rms_current_val) / 2 + (rms_current_val * 8);// convert power
    if(available_power == 0)
    {
        return false;
    }
    output_power = temp / 101;// convert power
    if(output_power > ((active_power * 3) / 2))
    {
        if(power_limit_count)
        {
            if(--power_limit_count == 0)
            {
                return false;
            }
        }
    }
    else if(power_limit_count < power_limit_num)
    {
        power_limit_count = power_limit_num;
    }

    if(output_power < ((active_power * 2) / 3))
    {
        if(power_low_limit_count)
        {
            if(--power_low_limit_count == 0)
            {
                return false;
            }
        }
    }
    else if(power_low_limit_count < power_low_limit_num)
    {
        power_low_limit_count = power_low_limit_num;
    }

    if(&prev)
    {
        if(prev.duty_sync == true)
        {
            output_power_sum = prev.output_power_sum + output_power;
            available_power_sum = prev.available_power_sum + available_power;
        }
    }
    uint16_t temp_duty;
    if(available_power_sum)
    {
        temp_duty = (uint16_t)pi_pwm.update(available_power_sum, output_power_sum);
    }
    else
    {
        temp_duty = (uint16_t)pi_pwm.update(available_power, output_power);
    }
    //---------------
    if(&next)
    {
        if((next.state == BURN) && (next.active_power == active_power))
        {
            if(duty_ramp > next.duty)
            {
                --duty_ramp;
            }
            else if(duty_ramp < next.duty)
            {
                ++duty_ramp;
            }
            temp_duty = duty_ramp;
            duty_sync = true;
        }
        else if(duty_sync)
        {
            return false;
        }
    }

    // if(((&prev == nullptr) || (prev.duty_sync == false)) && (duty_sync))
    // {
    //     if(temp_duty < dedect_cutoff_limit)
    //     {
    //         if(cutoff_limit_count)
    //         {
    //             if(--cutoff_limit_count == 0)
    //             {
    //                 if(&next)
    //                 {
    //                     if(next.duty_sync == true)
    //                     {
    //                         //next.dedect_cutoff_limit = 999;
    //                         //next->cutoff_limit_count = 1;
    //                     }
    //                 }
    //                 return false;
    //             }
    //         }
    //     }
    //     else
    //     {
    //         if(cutoff_limit_count < cutoff_limit_num)
    //         {
    //             cutoff_limit_count = cutoff_limit_num;
    //         }
    //         else if(cutoff_limit_count > cutoff_limit_num)
    //         {
    //             --cutoff_limit_count;
    //         }
    //         else if((temp_duty > dedect_cutoff_limit_num) && (dedect_cutoff_limit < (temp_duty - 60)))
    //         {
    //             dedect_cutoff_limit += 1;
    //         }
    //         //dedect_cutoff_limit = MAX(dedect_cutoff_limit, (available_power * 10 / 41));
    //         dedect_cutoff_limit = MAX(dedect_cutoff_limit, dedect_cutoff_limit_num);
    //     }
    // }
    // else
    if(duty_sync == false)
    {
        if(dedect_balance_count)// per:~10sec
        {
            if(--dedect_balance_count == 0)
            {
                if(dedect_balance_reg)
                {
                    dedect_balance_count = dedect_balance_num;
                    --dedect_balance_reg;
                }
            }
        }

        if((temp_duty < dedect_cutoff_limit) /*|| (duty == set_duty_max)*/)
        {
            if(cutoff_limit_count)
            {
                if(--cutoff_limit_count == 0)
                {
                    return false;
                }
            }
        }
        else
        {
            if(cutoff_limit_count < cutoff_limit_num)
            {
                cutoff_limit_count = cutoff_limit_num;
            }
            else if(cutoff_limit_count > cutoff_limit_num)
            {
                --cutoff_limit_count;
            }
            else if((temp_duty > dedect_cutoff_limit_num) && (dedect_cutoff_limit < (temp_duty - 35)))
            {
                dedect_cutoff_limit += 1;
                cutoff_limit_count += 2;//for delay
            }
            //dedect_cutoff_limit = MAX(dedect_cutoff_limit, (available_power * 10 / 41));
            dedect_cutoff_limit = MAX(dedect_cutoff_limit, dedect_cutoff_limit_num);
        }
    }

    duty = (uint16_t)temp_duty;

    return true;
}

/*************************************/

bool half_driver::dedect_pulse()
{
    current_balance = (current_balance == 0) ? 1 : current_balance;
    current_balance = (current_balance + ((current_balance_sum / current_balance_num) / current_balance)) / 2;

    uint32_t temp = (rms_current_val > current_balance) ? (rms_current_val - current_balance) : 0;

    dedect_current_sum -= dedect_current_sum / dedect_current_num;
    dedect_current_sum += temp * temp;
    dedect_current = (dedect_current == 0) ? 1 : dedect_current;
    dedect_current = (dedect_current + ((dedect_current_sum / dedect_current_num) / dedect_current)) / 2;

    duty = set_duty_min;
    gpio_pin_set_dt(&sd_pin_spec, true);

    dedect_cutoff_limit = active_dedect_limit - dedect_balance_reg;

    if(dedect_balance_reg)
    {
        if(dedect_current_min > dedect_current)
        {
            dedect_current_min = dedect_current;
        }
        else if(dedect_current > (dedect_cutoff_limit + 25)) // high threshold
        {
            --dedect_balance_reg;
            if(dedect_balance_reg)
            {
                --dedect_balance_reg;
            }
        }
    }
    //--------------------------
    // if(empty_dedect == false)
    // {
    //     if(dedect_current > ((dedect_cutoff_limit * 6) / 5))  // up to %20
    //     {
    //         if(--empty_dedect_count == 0)
    //         {
    //             empty_dedect = true;
    //             empty_dedect_limit = dedect_current;
    //         }
    //     }
    //     return false;
    // }
    //--------------------------
    if(dedect_current < dedect_cutoff_limit)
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
        fan_igbt = (rms_ntc_igbt_val - 2400) / 53;
        fan_igbt = (fan_igbt > 15) ? 15 : fan_igbt;
    }
    if(rms_ntc_diode_val > 2400)
    {
        fan_diode = (rms_ntc_diode_val - 2400) / 53;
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
                stable_wait_count = 0;
                state = STABLE_WAIT;
            }
            else
            {
                *(uint16_t *)&info &= 0xF0FF;
            }
            break;
        case STABLE_WAIT:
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
                dedect_pulse();
            }
            else if(pulse_dedect_count < pulse_dedect_num - 4)
            {
                current_balance_sum -= current_balance_sum / current_balance_num;
                current_balance_sum += rms_current_val * rms_current_val;
            }
            else if(pulse_dedect_count > (pulse_dedect_num - 4))
            {
                duty = (set_duty_min + ((pulse_dedect_count - (pulse_dedect_num - 4)) * 20));
            }
            if(++stable_wait_count > stable_wait_num)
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
                dedect_pan = dedect_pulse();
                *(uint16_t *)&info &= 0xF0FF;
                if(dedect_pan)
                {
                    *(uint16_t *)&info |= 0x0F00;
                    if(set_power > 199)
                    {
                        dedect_cutoff_limit = set_duty_min;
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
                duty = (set_duty_min + ((pulse_dedect_count - (pulse_dedect_num - 4)) * 45));
            }
            break;
        case BURN:
            //--------------------

            //--------------------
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
    if(t > 3800)
    {
        return 0; //shutdown
    }
    if(t > 3790)
    {
        return max_set_power - (((t - 3200) * (6 + (t - 3790))) / 10);  // coeff : 0,6 + x
    }
    else if(t > 3200)
    {
        return max_set_power - (((t - 3200) * 6) / 10); // coeff : 0,6
    }
    return max_set_power;
}

/*************************************/

uint16_t half_driver::convert_plate_temp_to_power(uint32_t &t)
{
    if(t > 4000)
    {
        return 0; //shutdown
    }
    else if(t > 3800)
    {
        return max_set_power - ((t - 3800) * 5);
    }
    return max_set_power;
}

/*************************************/
/*************************************/
/*************************************/

