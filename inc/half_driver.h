/*
    Half Bridge Driver Project HEADER file

    Created on: June 27, 2024

    Author: Coskun ERGAN
*/

#pragma once
#include <stdio.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/pwm.h>
#include <fsl_ftm.h>
#include "pi_controller.h"
#include "math.h"

#define CONVERT_VOLTAGE(u)    ((u * 100) / 428)
#define POWER_COEFF   100

typedef enum
{
    IDLE = 0,
    STABLE_WAIT,
    DEDECT_PULSE,
    BURN
} State_t;

struct mcux_ftm_config
{
    FTM_Type *base;
};

typedef struct
{
    uint32_t pan_state      : 1,
             stable_state   : 1,
             burn_state     : 1,
             zero_cross     : 1,
             ppg_limit_flag : 1,
             ppg_max_flag   : 1;
} System_Flags_t;

typedef struct
{
    uint16_t fan_speed_b0       : 1,
             fan_speed_b1       : 1,
             fan_speed_b2       : 1,
             fan_speed_b3       : 1,
             plate_hot_warn     : 1,
             plate_high_temp    : 1,
             surge_error        : 1,
             igbt_high_temp     : 1,
             pan_fb_b0          : 1,
             pan_fb_b1          : 1,
             pan_fb_b2          : 1,
             pan_fb_b3          : 1,
             plate_ntc_error    : 1,
             igbt_ntc_error     : 1,
             low_volt_frk_error : 1,
             high_volt_frk_error: 1;
} Info_Flags_t;

struct fail_data_t
{
    struct gpio_callback gpio_cb;
    bool fail_flag;
    bool clr_fail_flag;
    uint16_t fail_count;
};

static void fail_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pin)
{
    struct fail_data_t *data = CONTAINER_OF(cb, struct fail_data_t, gpio_cb);
    data->fail_flag = true;
}

class half_driver
{
public:
    half_driver(const struct pwm_dt_spec &pwm, const struct gpio_dt_spec &dp, const struct gpio_dt_spec &sd, const half_driver &prev, const half_driver &next) :
        pwm_spec(pwm), dedector_pin_spec(dp), sd_pin_spec(sd), prev_ptr(&prev), next_ptr(&next)
    {
        gpio_pin_configure_dt(&sd_pin_spec, GPIO_INPUT);
        gpio_pin_interrupt_configure_dt(&sd_pin_spec, GPIO_INT_EDGE_FALLING);
        gpio_init_callback(&fail_data.gpio_cb, fail_isr, BIT(sd_pin_spec.pin));
        gpio_add_callback(sd_pin_spec.port, &fail_data.gpio_cb);
        fail_data.fail_count = 0xFFFF;
        fail_data.fail_flag = true;
        gpio_pin_configure_dt(&dedector_pin_spec, GPIO_OUTPUT_ACTIVE);
        pwm_set_pulse_dt(&pwm_spec, 0);
        period = resonant_period;
        stop();
    }
    inline uint16_t get_period()
    {
        return period;
    }
    inline void set_period(const uint16_t &v)// ??
    {
        period = v;
    }
    inline uint16_t get_duty()
    {
        return rms_duty;
    }
    inline uint16_t &get_pulse_duty_reg()
    {
        return pulse_duty_val;
    }
    inline uint16_t get_power()
    {
        return (state == BURN) ? rms_power : 0;
    }
    inline uint16_t &get_dedect_limit_reg()
    {
        return active_dedect_limit;
    }
    inline uint16_t get_freq()//Hz
    {
        return rms_frequency_val;
    }
    inline uint16_t get_voltage()
    {
        return voltage;
    }
    inline uint16_t get_info_flags()
    {
        return  *reinterpret_cast<uint16_t *>(&info);
    }
    inline void set_set_power(const uint16_t &v)
    {
        if(v > max_set_power)
        {
            set_power = max_set_power;
        }
        else
        {
            set_power = v;
        }
    }
    void start_dedect_calibraiton()
    {
        rms_duty = 123;
        pulse_duty_val = set_duty_min;
        smooth_dedect_val = 0;
        dedect_balance_reg = 0;
        smooth_dedect_sum = 0;
        smooth_dedect_count = 0;
        calibrasion_count = (set_power == 0) ? 40 : 20; // 20sn  / 10sn
        set_power = 1;
        dedect_calibration = true;
    }
    inline void set_current_raw(const int16_t &v)
    {
        if(2048 > v)
        {
            rms_neg_current_sum -= rms_neg_current_sum / rms_curr_sample_num;
            rms_neg_current_sum += (v * v);
            rms_pos_current_sum -= rms_pos_current_sum / rms_curr_sample_num;
            rms_pos_current_sum += (2048 * 2048);
        }
        else if(2048 < v)
        {
            rms_pos_current_sum -= rms_pos_current_sum / rms_curr_sample_num;
            rms_pos_current_sum += (v * v);
            rms_neg_current_sum -= rms_neg_current_sum / rms_curr_sample_num;
            rms_neg_current_sum += (2048 * 2048);
        }
        else
        {
            rms_pos_current_sum -= rms_pos_current_sum / rms_curr_sample_num;
            rms_pos_current_sum += (2048 * 2048);
            rms_neg_current_sum -= rms_neg_current_sum / rms_curr_sample_num;
            rms_neg_current_sum += (2048 * 2048);
        }
    }
    inline uint16_t get_current_raw()
    {
        return smooth_current_val;
    }
    inline uint16_t get_noisy_count()
    {
        return current_balance;
    }
    inline uint16_t get_fail_count()
    {
        return fail_data.fail_count;
    }
    inline void set_input_volt_raw(const uint16_t &v)
    {
        rms_input_volt_sum -= rms_input_volt_sum / rms_input_volt_sample_num;
        rms_input_volt_sum += (v * v);
    }
    inline void set_ntc_igbt_raw(const uint16_t &v)
    {
        rms_ntc_igbt_sum -= rms_ntc_igbt_sum / rms_sample_num;
        rms_ntc_igbt_sum += (v * v);
    }
    inline uint16_t get_ntc_igbt_raw()
    {
        return rms_ntc_igbt_val;
    }
    inline void set_ntc_diode_raw(const uint16_t &v)
    {
        rms_ntc_diode_sum -= rms_ntc_diode_sum / rms_sample_num;
        rms_ntc_diode_sum += (v * v);
    }
    inline uint16_t get_ntc_diode_raw()
    {
        return rms_ntc_diode_val;
    }
    inline void set_ntc_plate_raw(const uint16_t &v)
    {
        rms_ntc_plate_sum -= rms_ntc_plate_sum / rms_sample_num;
        rms_ntc_plate_sum += (v * v);
    }
    inline void set_total_power(const uint16_t &v)
    {
        total_power = v;
    }
    inline uint16_t get_ntc_plate_raw()
    {
        return rms_ntc_plate_val;
    }
    inline uint16_t get_limits_val()
    {
        return dedect_cutoff_limit;
    }
    inline uint16_t get_dedect_current()
    {
        return dedect_current;
    }
    void zero_cross_tick();
    void second_tick();
private:
    struct fail_data_t fail_data;
    const struct pwm_dt_spec &pwm_spec;
    const struct gpio_dt_spec &dedector_pin_spec;
    const struct gpio_dt_spec &sd_pin_spec;
    const half_driver *prev_ptr;
    const half_driver *next_ptr;
    const struct mcux_ftm_config *config
    {
        (struct mcux_ftm_config *)pwm_spec.dev->config
    };
    uint16_t convert_igbt_temp_to_power(uint32_t &);
    uint16_t convert_plate_temp_to_power(uint32_t &);
    void stop();
    bool burn();
    bool dedect_pulse();
    bool dedect_power();
    const uint16_t rms_duty_num{64};
    const uint16_t duty_state_gap{10};
    uint32_t rms_duty_sum;
    uint16_t rms_duty;
    Info_Flags_t info;
    System_Flags_t flags;
    State_t state{IDLE};
    bool dedect_pan{false};
    bool dedect_sync{false};
    bool empty_dedect{false};
    bool dedect_calibration{false};
    const uint16_t calibrasion_num{10}; // 5 sn
    uint16_t calibrasion_count{calibrasion_num};
    uint16_t current;
    uint16_t voltage;
    uint16_t frequency;
    uint16_t instant_power;
    uint16_t rms_power;
    uint32_t rms_power_sum;
    const uint32_t rms_power_num{32};
    uint32_t smooth_current_sum;
    const uint32_t smooth_current_num{32};
    uint16_t set_power;
    uint16_t active_power;
    uint16_t duty_ramp;
    uint16_t cutoff_limit_count;
    uint16_t pulse_dedect_count;
    uint16_t available_power;
    uint16_t available_power_sum;
    uint16_t total_power;
    uint16_t dedect_cutoff_limit;
    uint16_t referance_ratio;
    uint16_t referance_duty;
    uint16_t power_ratio;
    uint16_t dedect_current;
    uint16_t &duty{(uint16_t &)config->base->CONTROLS[pwm_spec.channel].CnV};
    uint16_t &period{(uint16_t &)config->base->MOD};
    const int set_duty_min{45};
    const int set_duty_max{430};
    pi_controller pi_pwm{16, 384, set_duty_min, set_duty_max};
    pi_controller pi_efficiency{16, 384, 0, 100};
    const uint32_t rms_sample_num{8};
    const uint32_t rms_freq_sample_num{8};
    const uint32_t rms_input_volt_sample_num{256};
    const uint32_t rms_curr_sample_num{128};
    const uint16_t pulse_dedect_num{50}; // ~0,5sec
    const uint16_t cutoff_limit_num{3}; // ~30mSec
    const uint16_t start_cutoff_limit_num{150}; // ~1.5sec
    const uint16_t pre_burn_delay_num{200}; // ~2sec
    uint16_t pulse_duty_val{static_cast<uint16_t>(set_duty_min)};
    uint16_t pre_burn_delay_count{0};
    uint64_t rms_neg_current_sum{0};
    uint32_t rms_neg_current_val{0};
    uint64_t rms_pos_current_sum{0};
    uint32_t rms_pos_current_val{0};
    uint32_t rms_current_val{0};
    uint32_t smooth_current_val{0};
    uint32_t rms_input_volt_sum;
    uint32_t rms_input_volt_val{0};
    uint32_t rms_ntc_diode_sum{2400 * 2400 * rms_sample_num};
    uint32_t rms_ntc_diode_val{0};
    uint32_t rms_ntc_igbt_sum{2400 * 2400 * rms_sample_num};
    uint32_t rms_ntc_igbt_val{0};
    uint32_t rms_ntc_plate_sum;
    uint32_t rms_ntc_plate_val{0};
    uint32_t rms_frequency_sum{0};
    uint32_t rms_frequency_val{50};
    uint16_t zero_cross_count{0};
    const uint32_t max_operation_voltage{450};
    const uint32_t min_operation_voltage{185};
    const uint32_t gap_operation_voltage{10};
    const uint32_t max_operation_frequency{65};
    const uint32_t min_operation_frequency{40};
    const uint32_t gap_operation_frequency{3};
    uint16_t current_balance{0};
    uint32_t dedect_current_sum{0};
    uint32_t current_balance_sum{0};
    uint16_t backup_prev_not_dedect;
    uint16_t backup_prev_prev_not_dedect;
    uint16_t backup_prev_prev_prev_not_dedect;
    uint16_t backup_next_not_dedect;
    uint16_t backup_next_next_not_dedect;
    uint16_t backup_next_next_next_not_dedect;
    const uint16_t dedect_current_no_pan_num{260};
    const uint16_t ntc_min_value_num{150};
    const uint16_t current_balance_num{4};
    const uint16_t dedect_current_num{4};
    const uint16_t max_set_power{1200};
    const uint16_t min_set_power{300};
    const uint16_t resonant_period{2760/*2470*/};// 19.45KHz(like delta 2470)
    const uint16_t empty_dedect_num{12}; // ~6sn
    const uint16_t stable_wait_num{200}; // ~2sn
    const uint16_t dedect_cutoff_limit_num{160};
    const uint16_t smooth_dedect_num{32};
    const uint16_t max_pulse_duty{55};
    const uint16_t dedect_limit_percent{49};// burada %49 civarı denenecek
    uint16_t active_dedect_limit{static_cast<uint16_t>((dedect_current_no_pan_num * dedect_limit_percent) / 100)};//%x
    uint32_t smooth_dedect_sum{0};
    uint16_t smooth_dedect_count{0};
    uint16_t smooth_dedect_val;
    uint16_t smooth_dedect_avg;
    uint16_t power_up_try_count;
    const uint16_t power_up_try_num{3};
    uint16_t power_limit;
    uint16_t power_low_limit_count;
    uint16_t empty_dedect_count{empty_dedect_num};
    uint16_t stable_wait_count{stable_wait_num};
    uint16_t dedect_balance_reg{0};
    uint16_t dedect_current_min{0};
    const uint16_t dedect_balance_num{1000}; // ~10sn
    uint16_t dedect_balance_count{0};
    const uint16_t fan_startup_num{100}; // 1000ms 
    uint16_t fan_startup_count{fan_startup_num};
};
