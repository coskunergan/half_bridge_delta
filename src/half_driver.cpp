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
    cutoff_limit_count = start_cutoff_limit_num;
    dedect_current_sum = 250 * 250 * dedect_current_num;
    current_balance_sum = 250 * 250 * current_balance_num;
    dedect_pan = false;
    state = IDLE;
    //temp_reducing_power = stable_dedect_power;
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
    available_power = (temp_reducing_power < available_power) ? temp_reducing_power : available_power;
    uint32_t temp = (rms_current_val * rms_current_val) / 2 + (rms_current_val * 8);// convert power
    output_power = temp / 89;// convert power
    duty = (uint16_t)pi_pwm.update(available_power, output_power);

    //dedect_cutoff_limit = (9 * (available_power / 100)) + 90;
    if(duty < dedect_cutoff_limit)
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
        if((dedect_cutoff_limit < 100) || ((duty - dedect_cutoff_limit) > (20 + duty / 10)))
        {
            dedect_cutoff_limit += 1;
        }
    }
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
    dedect_cutoff_limit = active_dedect_limit;
    //--------------------------
    if(empty_dedect == false)
    {
        if(dedect_current > ((dedect_cutoff_limit * 6) / 5))  // up to %20
        {
            if(--empty_dedect_count == 0)
            {
                empty_dedect = true;
                empty_dedect_limit = dedect_current;
            }
        }
        return false;
    }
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

    if(temp_reducing_power < max_set_power)
    {
        ++temp_reducing_power;
    }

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
            /*if(&prev != nullptr && &prev.prev != nullptr && &prev.prev.prev != nullptr)
            {
                if(prev.prev.prev.state == DEDECT_PULSE)
                {
                    if(temp_reducing_power < (stable_dedect_power + gap_stable_dedect_power))
                    {
                        if(prev.prev.prev.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_prev_prev_prev_not_dedect = prev.prev.prev.dedect_current;
                            if(backup_prev_prev_prev_not_dedect > active_dedect_limit)
                            {
                                stop_loss_prev_prev_prev_dedect =  backup_prev_prev_prev_not_dedect - active_dedect_limit;
                            }
                            else
                            {
                                stop_loss_prev_prev_prev_dedect = 1;
                            }
                        }
                    }
                    else
                    {
                        if(prev.prev.prev.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_prev_prev_prev_not_dedect = MAX(prev.prev.prev.dedect_current, backup_prev_prev_prev_not_dedect);
                            if((backup_prev_prev_prev_not_dedect - stop_loss_prev_prev_prev_dedect) > prev.prev.prev.dedect_current)
                            {
                                temp_reducing_power = stable_dedect_power;
                            }
                        }
                    }
                }
                else if(prev.prev.prev.state == STABLE_WAIT)
                {
                    temp_reducing_power = stable_dedect_power;
                }
            }
            if(&prev != nullptr && &prev.prev != nullptr)
            {
                if(prev.prev.state == DEDECT_PULSE)
                {
                    if(temp_reducing_power < (stable_dedect_power + gap_stable_dedect_power))
                    {
                        if(prev.prev.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_prev_prev_not_dedect = prev.prev.dedect_current;
                            if(backup_prev_prev_not_dedect > active_dedect_limit)
                            {
                                stop_loss_prev_prev_dedect =  backup_prev_prev_not_dedect - active_dedect_limit;
                            }
                            else
                            {
                                stop_loss_prev_prev_dedect = 1;
                            }
                        }
                    }
                    else
                    {
                        if(prev.prev.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_prev_prev_not_dedect = MAX(prev.prev.dedect_current, backup_prev_prev_not_dedect);
                            if((backup_prev_prev_not_dedect - stop_loss_prev_prev_dedect) > prev.prev.dedect_current)
                            {
                                temp_reducing_power = stable_dedect_power;
                            }
                        }
                    }
                }
                else if(prev.prev.state == STABLE_WAIT)
                {
                    temp_reducing_power = stable_dedect_power;
                }
            }
            if(&prev)
            {
                if(prev.state == DEDECT_PULSE)
                {
                    if(temp_reducing_power < (stable_dedect_power + gap_stable_dedect_power))
                    {
                        if(prev.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_prev_not_dedect = prev.dedect_current;
                            if(backup_prev_not_dedect > active_dedect_limit)
                            {
                                stop_loss_prev_dedect =  backup_prev_not_dedect - active_dedect_limit;
                            }
                            else
                            {
                                stop_loss_prev_dedect = 1;
                            }
                        }
                    }
                    else
                    {
                        if(prev.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_prev_not_dedect = MAX(prev.dedect_current, backup_prev_not_dedect);
                            if((backup_prev_not_dedect - stop_loss_prev_dedect) > prev.dedect_current)
                            {
                                temp_reducing_power = stable_dedect_power;
                            }
                        }
                    }
                }
                else if(prev.state == STABLE_WAIT)
                {
                    temp_reducing_power = stable_dedect_power;
                }
            }
            if(&next != nullptr && &next.next != nullptr && &next.next.next != nullptr)
            {
                if(next.next.next.state == DEDECT_PULSE)
                {
                    if(temp_reducing_power < (stable_dedect_power + gap_stable_dedect_power))
                    {
                        if(next.next.next.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_next_next_next_not_dedect = next.next.next.dedect_current;
                            if(backup_next_next_next_not_dedect > active_dedect_limit)
                            {
                                stop_loss_next_next_next_dedect =  backup_next_next_next_not_dedect - active_dedect_limit;
                            }
                            else
                            {
                                stop_loss_next_next_next_dedect = 1;
                            }
                        }
                    }
                    else
                    {
                        if(next.next.next.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_next_next_next_not_dedect = MAX(next.next.next.dedect_current, backup_next_next_next_not_dedect);
                            if((backup_next_next_next_not_dedect - stop_loss_next_next_next_dedect) > next.next.next.dedect_current)
                            {
                                temp_reducing_power = stable_dedect_power;
                            }
                        }
                    }
                }
            }
            if(&next != nullptr && &next.next != nullptr)
            {
                if(next.next.state == DEDECT_PULSE)
                {
                    if(temp_reducing_power < (stable_dedect_power + gap_stable_dedect_power))
                    {
                        if(next.next.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_next_next_not_dedect = next.next.dedect_current;
                            if(backup_next_next_not_dedect > active_dedect_limit)
                            {
                                stop_loss_next_next_dedect =  backup_next_next_not_dedect - active_dedect_limit;
                            }
                            else
                            {
                                stop_loss_next_next_dedect = 1;
                            }
                        }
                    }
                    else
                    {
                        if(next.next.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_next_next_not_dedect = MAX(next.next.dedect_current, backup_next_next_not_dedect);
                            if((backup_next_next_not_dedect - stop_loss_next_next_dedect) > next.next.dedect_current)
                            {
                                temp_reducing_power = stable_dedect_power;
                            }
                        }
                    }
                }
            }
            if(&next)
            {
                if(next.state == DEDECT_PULSE)
                {
                    if(temp_reducing_power < (stable_dedect_power + gap_stable_dedect_power))
                    {
                        if(next.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_next_not_dedect = next.dedect_current;
                            if(backup_next_not_dedect > active_dedect_limit)
                            {
                                stop_loss_next_dedect =  backup_next_not_dedect - active_dedect_limit;
                            }
                            else
                            {
                                stop_loss_next_dedect = 1;
                            }
                        }
                    }
                    else
                    {
                        if(next.dedect_pan)
                        {
                            temp_reducing_power = stable_dedect_power;
                        }
                        else
                        {
                            backup_next_not_dedect = MAX(next.dedect_current, backup_next_not_dedect);
                            if((backup_next_not_dedect - stop_loss_next_dedect) > next.dedect_current)
                            {
                                temp_reducing_power = stable_dedect_power;
                            }
                        }
                    }
                }
                else if(next.state == STABLE_WAIT)
                {
                    temp_reducing_power = stable_dedect_power;
                }
            }*/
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

