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
    duty = 0;
    rms_duty = set_duty_min;
    rms_duty_sum = set_duty_min * set_duty_min * rms_duty_num;
    duty_ramp = set_duty_min;
    pi_pwm.clear();
    active_power = 0;
    available_power = 0;
    dedect_cutoff_limit = 0;
    available_power_sum = 0;
    cutoff_limit_count = start_cutoff_limit_num;
    dedect_current_sum = dedect_current_no_pan_num * dedect_current_no_pan_num * dedect_current_num;
    current_balance_sum = 60 * 60 * current_balance_num;
    current_balance = 60;
    dedect_current = dedect_current_no_pan_num;
    dedect_pan = false;
    state = IDLE;
    dedect_current_min = 9999;
    if((dedect_balance_reg < (active_dedect_limit / 2)) /*&& (set_power > 0)*/)
    {
        dedect_balance_reg += 3;
    }
    dedect_balance_count = dedect_balance_num;
}

/*************************************/

Signal_State_t half_driver::get_duty_state()
{
    uint16_t duty_temp = duty;
    rms_duty_sum -= rms_duty_sum / rms_duty_num;
    rms_duty_sum += duty_temp * duty_temp;
    rms_duty = (rms_duty == 0) ? 1 : rms_duty;
    rms_duty = (rms_duty + ((rms_duty_sum / rms_duty_num) / rms_duty)) / 2;

    if((rms_duty - duty_state_gap) > duty_temp)
    {
        return FALING;
    }
    else if((rms_duty + duty_state_gap) < duty_temp)
    {
        return RISING;
    }
    return STABLE;
}

/*************************************/

bool half_driver::burn()
{
    available_power = active_power;
    uint16_t avb_power_igbt = convert_igbt_temp_to_power((rms_ntc_igbt_val > rms_ntc_diode_val) ? rms_ntc_igbt_val : rms_ntc_diode_val);
    uint16_t avb_power_plate = convert_plate_temp_to_power(rms_ntc_plate_val);
    available_power = (avb_power_igbt < available_power) ? avb_power_igbt : available_power;
    available_power = (avb_power_plate < available_power) ? avb_power_plate : available_power;

    if(available_power == 0)
    {
        return false;
    }

    get_duty_state();

    //--------------------------
    referance_ratio = 9999;
    referance_duty = 0;
    if(next_ptr)
    {
        if((next_ptr->state == BURN) && (next_ptr->active_power == active_power))
        {
            if((next_ptr->rms_duty != next_ptr->set_duty_max) && (next_ptr->available_power > (next_ptr->rms_power / 20) * 19))
            {
                uint32_t temp = ((uint32_t)next_ptr->rms_power * 100) / next_ptr->rms_duty;
                if(referance_ratio > temp)
                {
                    referance_ratio = temp;
                    referance_duty = next_ptr->rms_duty;
                }
            }
            /*if((&next.next) && (next.next.state == BURN) && (next.next.active_power == active_power))
            {
                if((next.next.rms_duty != next.next.set_duty_max) && (next.next.available_power > (next.next.rms_power / 20) * 19))
                {
                    uint32_t temp = ((uint32_t)next.next.rms_power * 100) / next.next.rms_duty;
                    if(referance_ratio > temp)
                    {
                        referance_ratio = temp;
                        referance_duty = next.next.rms_duty;
                    }
                }
            }*/
        }
    }
    if(prev_ptr)
    {
        if((prev_ptr->state == BURN) && (prev_ptr->active_power == active_power))
        {
            if((prev_ptr->rms_duty != prev_ptr->set_duty_max) && (prev_ptr->available_power > (prev_ptr->rms_power / 20) * 19))
            {
                uint32_t temp = ((uint32_t)prev_ptr->rms_power * 100) / prev_ptr->rms_duty;
                if(referance_ratio > temp)
                {
                    referance_ratio = temp;
                    referance_duty = prev_ptr->rms_duty;
                }
            }
            /*if((&prev.prev) && (prev.prev.state == BURN) && (prev.prev.active_power == active_power))
            {
                if((prev.prev.rms_duty != prev.prev.set_duty_max) && (prev.prev.available_power > (prev.prev.rms_power / 20) * 19))
                {
                    uint32_t temp = ((uint32_t)prev.prev.rms_power * 100) / prev.prev.rms_duty;
                    if(referance_ratio > temp)
                    {
                        referance_ratio = temp;
                        referance_duty = prev.prev.rms_duty;
                    }
                }
            }*/
        }
    }

    if(referance_ratio > (((uint32_t)rms_power * 100) / rms_duty))
    {
        dedect_cutoff_limit = (((available_power - 200) * 15) / 100) + 168; // normal duty nin % 30 altı
    }
    else
    {
        dedect_cutoff_limit = (referance_duty * 7) / 10; //   %30 eksiltilir
    }

    dedect_cutoff_limit = MAX(dedect_cutoff_limit, dedect_cutoff_limit_num);

    //--------------------------
    uint16_t temp_duty = (uint16_t)pi_pwm.update(available_power, instant_power);
    //--------------------------

    if(dedect_balance_count)// per:~10sec
    {
        if(--dedect_balance_count == 0)
        {
            dedect_balance_reg = 0;
        }
    }

    if((temp_duty < dedect_cutoff_limit) || (rms_power < (available_power / 10) * 7)) // %30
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
    }

    duty = (uint16_t)temp_duty;

    return true;
}

/*************************************/

bool half_driver::dedect_pulse()
{
    uint32_t temp = rms_current_val + ((current_balance * 32) / 100);
    dedect_current_sum -= dedect_current_sum / dedect_current_num;
    dedect_current_sum += temp * temp;
    dedect_current = (dedect_current == 0) ? 1 : dedect_current;
    dedect_current = (dedect_current + ((dedect_current_sum / dedect_current_num) / dedect_current)) / 2;

    duty = 0;

    dedect_cutoff_limit = active_dedect_limit - dedect_balance_reg;

    if(dedect_balance_reg)
    {
        if(dedect_current_min > dedect_current)
        {
            dedect_current_min = dedect_current;
            dedect_balance_count = 6; // per:~3sec
        }
        else if(dedect_current > (dedect_cutoff_limit + 25)) // high threshold
        {
            if(dedect_balance_count)
            {
                --dedect_balance_count;
            }
            else
            {
                if(--dedect_balance_reg > 1)
                {
                    dedect_balance_reg -= 2;
                }
            }
        }
        else
        {
            dedect_balance_count = 6; // per:~3sec;
        }
    }

    if(dedect_current < dedect_cutoff_limit)
    {
        return true;
    }
#ifdef TEST_CODE
    return true;
#else
    return false;
#endif
}

/*************************************/

void half_driver::zero_cross_tick()
{
    rms_neg_current_val = (rms_neg_current_val == 0) ? 1 : rms_neg_current_val;
    rms_neg_current_val = (rms_neg_current_val + ((rms_neg_current_sum / rms_curr_sample_num) / rms_neg_current_val)) / 2;

    rms_pos_current_val = (rms_pos_current_val == 0) ? 1 : rms_pos_current_val;
    rms_pos_current_val = (rms_pos_current_val + ((rms_pos_current_sum / rms_curr_sample_num) / rms_pos_current_val)) / 2;

    rms_current_val = (rms_pos_current_val > rms_neg_current_val) ? (rms_pos_current_val - rms_neg_current_val) : 0;

    uint32_t temp = (rms_current_val * rms_current_val) / 2 + (rms_current_val * 8);// convert power
    temp /= POWER_COEFF;// convert power

    instant_power = temp;

    rms_power_sum -= rms_power_sum / rms_power_num;
    rms_power_sum += temp * temp;
    rms_power = (rms_power == 0) ? 1 : rms_power;
    rms_power = (rms_power + ((rms_power_sum / rms_power_num) / rms_power)) / 2;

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
    if(*reinterpret_cast<uint8_t *>(&info) & 0xF)
    {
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
    }
    else
    {
        if(rms_ntc_igbt_val > 2460)
        {
            fan_igbt = (rms_ntc_igbt_val - 2400) / 53;
            fan_igbt = (fan_igbt > 15) ? 15 : fan_igbt;
        }
        if(rms_ntc_diode_val > 2460)
        {
            fan_diode = (rms_ntc_diode_val - 2400) / 53;
            fan_diode = (fan_diode > 15) ? 15 : fan_diode;
        }
    }
    *reinterpret_cast<uint8_t *>(&info) &= 0xF0;
    *reinterpret_cast<uint8_t *>(&info) |= MAX(fan_igbt, fan_diode);

    switch(state)
    {
        default:
        case IDLE:
            duty = 0;
            convert_plate_temp_to_power(rms_ntc_plate_val);
            if(dedect_calibration == false)
            {
                rms_duty = pulse_duty_val;
            }
            if(++pulse_dedect_count > pulse_dedect_num)
            {
                pulse_dedect_count = 0;
            }
            if(set_power > 0)
            {
#ifndef TEST_CODE
                if((voltage > (min_operation_voltage + gap_operation_voltage)) &&
                        (voltage < (max_operation_voltage - gap_operation_voltage)) &&
                        (rms_frequency_val > (min_operation_frequency + gap_operation_frequency)) &&
                        (rms_frequency_val < (max_operation_frequency - gap_operation_frequency)))
#endif
                {
                    pulse_duty_val %= max_pulse_duty + 1;
                    stable_wait_count = 0;
                    state = STABLE_WAIT;
                }
            }
            else
            {
                *reinterpret_cast<uint16_t *>(&info) &= 0xF0FF;
            }
            break;
        case STABLE_WAIT:
            //-----------------------
            ++pulse_dedect_count;
            if(set_power == 0)
            {
                stop();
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
                current_balance = (current_balance == 0) ? 1 : current_balance;
                current_balance = (current_balance + ((current_balance_sum / current_balance_num) / current_balance)) / 2;
            }
            else //if(pulse_dedect_count >= (pulse_dedect_num - 4))
            {
                duty = (set_duty_min + ((pulse_dedect_count - (pulse_dedect_num - 4)) * 5));
                if(dedect_calibration == false)
                {
                    rms_duty = pulse_duty_val;
                }
            }
            if(++stable_wait_count > stable_wait_num)
            {
                state = DEDECT_PULSE;
            }
            break;
        case DEDECT_PULSE:
            //------- SYNC ---------
            if(prev_ptr)
            {
                if(prev_ptr->state == DEDECT_PULSE)
                {
                    if(dedect_sync == false && (pulse_dedect_count <= (pulse_dedect_num / 2)))
                    {
                        if((prev_ptr->pulse_dedect_count - pulse_dedect_count) != (pulse_dedect_num / 4))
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
            else if(pulse_dedect_count > pulse_dedect_num)
            {
                pulse_dedect_count = 0;
                convert_igbt_temp_to_power((rms_ntc_igbt_val > rms_ntc_diode_val) ? rms_ntc_igbt_val : rms_ntc_diode_val);
                convert_plate_temp_to_power(rms_ntc_plate_val);
                dedect_pan = dedect_pulse();
                //---------------------
                uint32_t temp;
                if(dedect_pan == false)
                {
                    temp = 14 - ((dedect_current - dedect_cutoff_limit) / 5);
                    if(temp > 14)
                    {
                        temp = 0;
                    }
                    if(total_power > 0)
                    {
                        temp = 0;
                    }
                }
                else
                {
                    temp = 15;
                }
                *reinterpret_cast<uint16_t *>(&info) &= 0xF0FF;
                *reinterpret_cast<uint16_t *>(&info) |= ((temp) << 8);
                //---------------------
                if(dedect_calibration == true)
                {
                    if(calibrasion_count == 0)
                    {
                        if(smooth_dedect_val == 0)
                        {
                            smooth_dedect_sum += dedect_current;
                            if(++smooth_dedect_count > smooth_dedect_num)
                            {
                                smooth_dedect_val = smooth_dedect_sum / smooth_dedect_num; // ~12sn
                                pulse_duty_val = max_pulse_duty;
                                calibrasion_count = 5; // delay 2 sec
                                smooth_dedect_count = 0;
                            }
                        }
                        else
                        {
                            if(prev_ptr)
                            {
                                calibrasion_count = (prev_ptr->smooth_dedect_val == 0) ? 1 : calibrasion_count;
                                if(prev_ptr->prev_ptr)
                                {
                                    calibrasion_count = (prev_ptr->prev_ptr->smooth_dedect_val == 0) ? 1 : calibrasion_count;
                                    if(prev_ptr->prev_ptr->prev_ptr)
                                    {
                                        calibrasion_count = (prev_ptr->prev_ptr->prev_ptr->smooth_dedect_val == 0) ? 1 : calibrasion_count;
                                    }
                                }
                            }
                            if(next_ptr)
                            {
                                calibrasion_count = (next_ptr->smooth_dedect_val == 0) ? 1 : calibrasion_count;
                                if(next_ptr->next_ptr)
                                {
                                    calibrasion_count = (next_ptr->next_ptr->smooth_dedect_val == 0) ? 1 : calibrasion_count;
                                    if(next_ptr->next_ptr->next_ptr)
                                    {
                                        calibrasion_count = (next_ptr->next_ptr->next_ptr->smooth_dedect_val == 0) ? 1 : calibrasion_count;
                                    }
                                }
                            }
                            if(calibrasion_count == 0)
                            {
                                smooth_dedect_sum = smooth_dedect_val;
                                if(prev_ptr)
                                {
                                    smooth_dedect_sum += prev_ptr->smooth_dedect_val;
                                    if(prev_ptr->prev_ptr)
                                    {
                                        smooth_dedect_sum += prev_ptr->prev_ptr->smooth_dedect_val;
                                        if(prev_ptr->prev_ptr->prev_ptr)
                                        {
                                            smooth_dedect_sum += prev_ptr->prev_ptr->prev_ptr->smooth_dedect_val;
                                        }
                                    }
                                }
                                if(next_ptr)
                                {
                                    smooth_dedect_sum += next_ptr->smooth_dedect_val;
                                    if(next_ptr->next_ptr)
                                    {
                                        smooth_dedect_sum += next_ptr->next_ptr->smooth_dedect_val;
                                        if(next_ptr->next_ptr->next_ptr)
                                        {
                                            smooth_dedect_sum += next_ptr->next_ptr->next_ptr->smooth_dedect_val;
                                        }
                                    }
                                }
                                smooth_dedect_avg = smooth_dedect_sum / 4;
                                if(pulse_duty_val <= 15)
                                {
                                    dedect_calibration = false;
                                }
                                else if(dedect_current > smooth_dedect_avg)
                                {
                                    --pulse_duty_val;
                                    smooth_dedect_count = 0;
                                }
                                else if(++smooth_dedect_count > 3)
                                {
                                    dedect_calibration = false;
                                }
                                active_dedect_limit = ((smooth_dedect_avg * 42) / 100);// %42
                            }
                        }
                    }
                    else
                    {
                        --calibrasion_count;
                    }
                }
                else if(dedect_pan)
                {
                    if(set_power >= min_set_power)
                    {
                        dedect_balance_count = dedect_balance_num;
                        state = BURN;
                    }
                    calibrasion_count = calibrasion_num;
                }
                else
                {
                    calibrasion_count = calibrasion_num;
                }
            }
            else if(pulse_dedect_count >= (pulse_dedect_num - 4))
            {
                switch(pulse_dedect_count - (pulse_dedect_num - 4))
                {
                    case 0:
                        duty = (pulse_duty_val); // % 100
                        break;
                    case 1:
                        duty = ((pulse_duty_val * 3) / 2); // % 150
                        break;
                    case 2:
                        duty = ((pulse_duty_val * 5) / 2);  // % 250
                        break;
                    default:
                        duty = ((pulse_duty_val * 5) / 2);  // % 250
                        break;
                }
                if(dedect_calibration == false)
                {
                    rms_duty = pulse_duty_val;
                }
            }
            else if(pulse_dedect_count >= pulse_dedect_num - 8)
            {
                current_balance_sum -= current_balance_sum / current_balance_num;
                current_balance_sum += rms_current_val * rms_current_val;
                current_balance = (current_balance == 0) ? 1 : current_balance;
                current_balance = (current_balance + ((current_balance_sum / current_balance_num) / current_balance)) / 2;
            }
            break;
        case BURN:
            //--------------------
            if(++pulse_dedect_count > pulse_dedect_num)
            {
                pulse_dedect_count = 0;
            }
            if(set_power >= min_set_power)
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
#ifndef TEST_CODE
    if((voltage < min_operation_voltage) ||
            (voltage > max_operation_voltage) ||
            (rms_frequency_val < min_operation_frequency) ||
            (rms_frequency_val > max_operation_frequency))
    {
        stop();
        dedect_balance_reg = 0;
    }
    else if(gpio_pin_get_dt(&sd_pin_spec) || fail_data.fail_flag)
    {
        fail_data.fail_flag = false;
        fail_data.clr_fail_flag = true;
        gpio_pin_set_dt(&dedector_pin_spec, false);
        if(state == BURN)
        {
            stop();
        }
    }
    else if(fail_data.clr_fail_flag)
    {
        fail_data.clr_fail_flag = false;
        gpio_pin_set_dt(&dedector_pin_spec, true);
        ++fail_data.fail_count;
    }
#endif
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
    info.igbt_high_temp = (t > 3800) ? true : (t < 3200) ? false : info.igbt_high_temp;
    if((t > 3800) || (t < ntc_min_value_num))
    {
        set_power = 0;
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
#ifndef TEST_CODE
    info.plate_high_temp = (t > 4000) ? true : (t < 3000) ? false : info.plate_high_temp;
    info.plate_hot_warn = (t > 605) ? true : false;
    if((t < ntc_min_value_num) || (t > 4000))
    {
        set_power = 0;
        return 0; //shutdown
    }
    else if(t > 3800)
    {
        return max_set_power - ((t - 3800) * 5);
    }
#endif
    return max_set_power;
}

/*************************************/
/*************************************/
/*************************************/

