/*
    Task Management lib

    Created on: July 10, 2024

    Author: Coskun ERGAN
*/

#pragma once
#include <stdio.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/pwm.h>
#include <fsl_ftm.h>

#include <zpp.hpp>
#include <zpp/timer.hpp>
#include <chrono>
#include <vector>
#include <functional>
#include <list>
#include <math.h>

#include "modbus_drv.h"
#include "fan_control.h"
#include "adc_io.h"
#include "pi_controller.h"

#define CONVERT_POWER(u,i)    ((u * i) / 330)
#define CONVERT_VOLTAGE(u)    ((u * 100) / 586)

struct mcux_ftm_config
{
    FTM_Type *base;
};

namespace namespace_management
{
    using namespace zpp;
    using namespace std::chrono;
    using namespace device_modbus_drv;
    using namespace device_fan;
    using namespace device_adc;
    ZPP_THREAD_STACK_DEFINE(management_stack, 1024);
    static const struct pwm_dt_spec pwm_relay = PWM_DT_SPEC_GET(DT_ALIAS(pwm_relay));
    static const struct pwm_dt_spec pwm_ch1 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch1));
    static const struct pwm_dt_spec pwm_ch2 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch2));
    static const struct pwm_dt_spec pwm_ch3 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch3));
    static const struct pwm_dt_spec pwm_ch4 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch4));
    static const struct gpio_dt_spec pwm_sd1 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd1), gpios);
    static const struct gpio_dt_spec pwm_sd2 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd2), gpios);
    static const struct gpio_dt_spec pwm_sd3 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd3), gpios);
    static const struct gpio_dt_spec pwm_sd4 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd4), gpios);
    static const struct gpio_dt_spec phase = GPIO_DT_SPEC_GET(DT_ALIAS(phase), gpios);
    const struct mcux_ftm_config *config_ch1 = (struct mcux_ftm_config *)pwm_ch1.dev->config;
    const struct mcux_ftm_config *config_ch2 = (struct mcux_ftm_config *)pwm_ch2.dev->config;
    const struct mcux_ftm_config *config_ch3 = (struct mcux_ftm_config *)pwm_ch3.dev->config;
    const struct mcux_ftm_config *config_ch4 = (struct mcux_ftm_config *)pwm_ch4.dev->config;
    const struct mcux_ftm_config *config_relay = (struct mcux_ftm_config *)pwm_ch2.dev->config;
    uint16_t &duty_ch1 = (uint16_t &)config_ch1->base->CONTROLS[1].CnV;
    uint16_t &duty_ch2 = (uint16_t &)config_ch2->base->CONTROLS[0].CnV;
    uint16_t &duty_ch3 = (uint16_t &)config_ch3->base->CONTROLS[6].CnV;
    uint16_t &duty_ch4 = (uint16_t &)config_ch4->base->CONTROLS[4].CnV;
    uint16_t &duty_relay = (uint16_t &)config_relay->base->CONTROLS[5].CnV;
    uint16_t &period_ch1 = (uint16_t &)config_ch1->base->MOD;
    uint16_t &period_ch2 = (uint16_t &)config_ch2->base->MOD;
    uint16_t &period_ch3 = (uint16_t &)config_ch3->base->MOD;
    uint16_t &period_ch4 = (uint16_t &)config_ch4->base->MOD;
    const size_t auto_system_off_count{5};
    const uint32_t rms_sample_num{8};
    const uint32_t rms_freq_sample_num{8};
    const uint32_t rms_curr_sample_num{256};
    uint16_t zero_cross_count{0};
    bool relay_state{false};
    static struct gpio_callback phase_cb_data;
    struct k_work work_second;
    struct k_work work;
    uint16_t available_power;
    uint16_t output_power;
    uint16_t set_duty;
    const int set_pwm_min{40};
    const int set_pwm_max{400/*1250*/};
    pi_controller pi_pwm_ch1{16, 128, set_pwm_min, set_pwm_max};
    pi_controller pi_pwm_ch2{16, 128, set_pwm_min, set_pwm_max};
    pi_controller pi_pwm_ch3{16, 128, set_pwm_min, set_pwm_max};
    pi_controller pi_pwm_ch4{16, 128, set_pwm_min, set_pwm_max};
    void *self;

    static inline void update_ch(const struct mcux_ftm_config *config)
    {
        config->base->PWMLOAD |= FTM_PWMLOAD_LDOK_MASK;
    }

    typedef enum
    {
        adc_plate_ntc_ch_a = 0,
        adc_plate_ntc_ch_b,
        adc_plate_ntc_ch_c,
        adc_plate_ntc_ch_d,
        adc_current_a,
        adc_current_b,
        adc_current_c,
        adc_current_d,
        adc_ntc_diode,
        adc_ntc_igbt,
        adc_input_volt,
        number_of_adc_ch,
    } adc_t;

    ADC adc;

    uint32_t rms_plate_ntc_a_val;
    uint32_t rms_plate_ntc_b_val;
    uint32_t rms_plate_ntc_c_val;
    uint32_t rms_plate_ntc_d_val;

    uint32_t rms_plate_ntc_a_sum;
    uint32_t rms_plate_ntc_b_sum;
    uint32_t rms_plate_ntc_c_sum;
    uint32_t rms_plate_ntc_d_sum;

    uint32_t rms_current_a_val;
    uint32_t rms_current_b_val;
    uint32_t rms_current_c_val;
    uint32_t rms_current_d_val;

    uint32_t rms_current_a_sum;
    uint32_t rms_current_b_sum;
    uint32_t rms_current_c_sum;
    uint32_t rms_current_d_sum;

    uint32_t rms_ntc_diode_val;
    uint32_t rms_ntc_diode_sum;
    uint32_t rms_ntc_igbt_val;
    uint32_t rms_ntc_igbt_sum;

    uint32_t rms_frequency_sum;
    uint32_t rms_frequency_val;

    uint32_t rms_input_volt_sum;
    uint32_t rms_input_volt_val;

    class management
    {
    public:
        fan_control fan;
        management() : second_timer(basic_timer(second_timer_callback))
        {
            namespace_management::self = this;
            static thread_data tcb;
            static thread t;
            const thread_attr attrs(
                thread_prio::preempt(10),
                thread_inherit_perms::no,
                thread_suspend::no
            );
            pi_pwm_ch1.clear();
            pi_pwm_ch2.clear();
            pi_pwm_ch3.clear();
            pi_pwm_ch4.clear();
            t = thread(tcb, management_stack(), attrs, task_management, this);
            second_timer.start(3s, 1s);
            k_work_init(&work, calc_work);
            k_work_init(&work_second, second_work);
        }

    private:
        basic_timer<void(*)(timer_base *)> second_timer;
        static void second_timer_callback(timer_base *t)
        {
            k_work_submit(&work_second);
        }

        static void phase_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pin) noexcept
        {
            k_work_submit(&work);
        }

        static void second_work(struct k_work *work)
        {
            management *mng = (management *)namespace_management::self;
            //----- relay control ------
            static uint32_t off_count = 0;
            if(mng->fan.get_fan_speed() | modbus_regs.set_power_a | modbus_regs.set_power_b | modbus_regs.set_power_c | modbus_regs.set_power_d)
            {
                off_count = 0;
                relay_state = true;
            }
            else if(++off_count > auto_system_off_count)
            {
                relay_state = false;
            }
            //------ freq control ------
            rms_frequency_sum -= rms_frequency_sum / rms_freq_sample_num;
            uint16_t frequency = zero_cross_count / 2;
            rms_frequency_sum += frequency * frequency;
            rms_frequency_val = (rms_frequency_val == 0) ? 1 : rms_frequency_val;
            rms_frequency_val = (rms_frequency_val + ((rms_frequency_sum / rms_freq_sample_num) / rms_frequency_val)) / 2;
            zero_cross_count = 0;
            //--------------------------
        }

        static uint16_t convert_igbt_temp_to_power(uint32_t &t)
        {
            return 1200;
        }

        static uint16_t convert_plate_temp_to_power(uint32_t &t)
        {
            return 1200;
        }

        static void calc_work(struct k_work *work)
        {
            management *mng = (management *)namespace_management::self;
            ++zero_cross_count;
            rms_plate_ntc_a_val = (rms_plate_ntc_a_val == 0) ? 1 : rms_plate_ntc_a_val;
            rms_plate_ntc_a_val = (rms_plate_ntc_a_val + ((rms_plate_ntc_a_sum / rms_sample_num) / rms_plate_ntc_a_val)) / 2;
            rms_plate_ntc_b_val = (rms_plate_ntc_b_val == 0) ? 1 : rms_plate_ntc_b_val;
            rms_plate_ntc_b_val = (rms_plate_ntc_b_val + ((rms_plate_ntc_b_sum / rms_sample_num) / rms_plate_ntc_b_val)) / 2;
            rms_plate_ntc_c_val = (rms_plate_ntc_c_val == 0) ? 1 : rms_plate_ntc_c_val;
            rms_plate_ntc_c_val = (rms_plate_ntc_c_val + ((rms_plate_ntc_c_sum / rms_sample_num) / rms_plate_ntc_c_val)) / 2;
            rms_plate_ntc_d_val = (rms_plate_ntc_d_val == 0) ? 1 : rms_plate_ntc_d_val;
            rms_plate_ntc_d_val = (rms_plate_ntc_d_val + ((rms_plate_ntc_d_sum / rms_sample_num) / rms_plate_ntc_d_val)) / 2;

            rms_current_a_val = (rms_current_a_val == 0) ? 1 : rms_current_a_val;
            rms_current_a_val = (rms_current_a_val + ((rms_current_a_sum / rms_curr_sample_num) / rms_current_a_val)) / 2;
            rms_current_b_val = (rms_current_b_val == 0) ? 1 : rms_current_b_val;
            rms_current_b_val = (rms_current_b_val + ((rms_current_b_sum / rms_curr_sample_num) / rms_current_b_val)) / 2;
            rms_current_c_val = (rms_current_c_val == 0) ? 1 : rms_current_c_val;
            rms_current_c_val = (rms_current_c_val + ((rms_current_c_sum / rms_curr_sample_num) / rms_current_c_val)) / 2;
            rms_current_d_val = (rms_current_d_val == 0) ? 1 : rms_current_d_val;
            rms_current_d_val = (rms_current_d_val + ((rms_current_d_sum / rms_curr_sample_num) / rms_current_d_val)) / 2;

            rms_ntc_diode_val = (rms_ntc_diode_val == 0) ? 1 : rms_ntc_diode_val;
            rms_ntc_diode_val = (rms_ntc_diode_val + ((rms_ntc_diode_sum / rms_sample_num) / rms_ntc_diode_val)) / 2;
            rms_ntc_igbt_val = (rms_ntc_igbt_val == 0) ? 1 : rms_ntc_igbt_val;
            rms_ntc_igbt_val = (rms_ntc_igbt_val + ((rms_ntc_igbt_sum / rms_sample_num) / rms_ntc_igbt_val)) / 2;

            rms_input_volt_val = (rms_input_volt_val == 0) ? 1 : rms_input_volt_val;
            rms_input_volt_val = (rms_input_volt_val + ((rms_input_volt_sum / rms_sample_num) / rms_input_volt_val)) / 2;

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
            mng->fan.fan_speed(MAX(fan_igbt, fan_diode));

            //--------------
            uint16_t avb_power_igbt = convert_igbt_temp_to_power(rms_ntc_igbt_val);
            uint16_t avb_power_plate = convert_plate_temp_to_power(rms_plate_ntc_d_val);

            available_power =  modbus_regs.set_power_a;
            available_power = (avb_power_igbt < available_power) ? avb_power_igbt : available_power;
            available_power = (avb_power_plate < available_power) ? avb_power_plate : available_power;
            output_power = CONVERT_POWER(rms_input_volt_val, rms_current_a_val);
            modbus_regs.get_power_a = output_power;
            duty_ch1 = (uint16_t)pi_pwm_ch1.update(available_power, output_power);

            available_power =  modbus_regs.set_power_b;
            available_power = (avb_power_igbt < available_power) ? avb_power_igbt : available_power;
            available_power = (avb_power_plate < available_power) ? avb_power_plate : available_power;
            output_power = CONVERT_POWER(rms_input_volt_val, rms_current_b_val);
            modbus_regs.get_power_b = output_power;
            duty_ch2 = (uint16_t)pi_pwm_ch2.update(available_power, output_power);

            available_power =  modbus_regs.set_power_c;
            available_power = (avb_power_igbt < available_power) ? avb_power_igbt : available_power;
            available_power = (avb_power_plate < available_power) ? avb_power_plate : available_power;
            output_power = CONVERT_POWER(rms_input_volt_val, rms_current_c_val);
            modbus_regs.get_power_c = output_power;
            duty_ch3 = (uint16_t)pi_pwm_ch3.update(available_power, output_power);

            available_power =  modbus_regs.set_power_d;
            available_power = (avb_power_igbt < available_power) ? avb_power_igbt : available_power;
            available_power = (avb_power_plate < available_power) ? avb_power_plate : available_power;
            output_power = CONVERT_POWER(rms_input_volt_val, rms_current_d_val);
            modbus_regs.get_power_d = output_power;
            duty_ch4 = (uint16_t)pi_pwm_ch4.update(available_power, output_power);

            period_ch1 = modbus_regs.resonant_a;// TEST
            period_ch2 = modbus_regs.resonant_b;// TEST
            period_ch3 = modbus_regs.resonant_c;// TEST
            period_ch4 = modbus_regs.resonant_d;// TEST
            update_ch(config_ch1);
            update_ch(config_ch2);
            update_ch(config_ch3);
            update_ch(config_ch4);
            //--------------
        }

        static void task_management(management *mng) noexcept
        {
            mutex mb_mutex;
            unique_lock lk(mb_mutex);

            gpio_pin_configure_dt(&pwm_sd1, GPIO_OUTPUT_ACTIVE);
            gpio_pin_configure_dt(&pwm_sd2, GPIO_OUTPUT_ACTIVE);
            gpio_pin_configure_dt(&pwm_sd3, GPIO_OUTPUT_ACTIVE);
            gpio_pin_configure_dt(&pwm_sd4, GPIO_OUTPUT_ACTIVE);
            gpio_pin_configure_dt(&phase, GPIO_INPUT);
            gpio_pin_interrupt_configure_dt(&phase, GPIO_INT_EDGE_BOTH);
            gpio_init_callback(&phase_cb_data, phase_isr, BIT(phase.pin));
            gpio_add_callback(phase.port, &phase_cb_data);

            adc.set_channel_repeat(adc_current_a, 32);
            adc.set_channel_repeat(adc_current_b, 32);
            adc.set_channel_repeat(adc_current_c, 32);
            adc.set_channel_repeat(adc_current_d, 32);

            adc.readAsyncISR(0us, [&](size_t idx, int16_t val)
            {
                switch((adc_t)idx)
                {
                    case adc_plate_ntc_ch_a:
                        rms_plate_ntc_a_sum -= rms_plate_ntc_a_sum / rms_sample_num;
                        rms_plate_ntc_a_sum += (val * val);
                        break;
                    case adc_plate_ntc_ch_b:
                        rms_plate_ntc_b_sum -= rms_plate_ntc_b_sum / rms_sample_num;
                        rms_plate_ntc_b_sum += (val * val);
                        break;
                    case adc_plate_ntc_ch_c:
                        rms_plate_ntc_c_sum -= rms_plate_ntc_c_sum / rms_sample_num;
                        rms_plate_ntc_c_sum += (val * val);
                        break;
                    case adc_plate_ntc_ch_d:
                        rms_plate_ntc_d_sum -= rms_plate_ntc_d_sum / rms_sample_num;
                        rms_plate_ntc_d_sum += (val * val);
                        break;
                    case adc_current_a:
                        rms_current_a_sum -= rms_current_a_sum / rms_curr_sample_num;
                        val -= 2048;
                        rms_current_a_sum += (val * val);
                        break;
                    case adc_current_b:
                        rms_current_b_sum -= rms_current_b_sum / rms_curr_sample_num;
                        val -= 2048;
                        rms_current_b_sum += (val * val);
                        break;
                    case adc_current_c:
                        rms_current_c_sum -= rms_current_c_sum / rms_curr_sample_num;
                        val -= 2048;
                        rms_current_c_sum += (val * val);
                        break;
                    case adc_current_d:
                        rms_current_d_sum -= rms_current_d_sum / rms_curr_sample_num;
                        val -= 2048;
                        rms_current_d_sum += (val * val);
                        break;
                    case adc_ntc_diode:
                        rms_ntc_diode_sum -= rms_ntc_diode_sum / rms_sample_num;
                        rms_ntc_diode_sum += (val * val);
                        break;
                    case adc_ntc_igbt:
                        rms_ntc_igbt_sum -= rms_ntc_igbt_sum / rms_sample_num;
                        rms_ntc_igbt_sum += (val * val);
                        break;
                    case adc_input_volt:
                        rms_input_volt_sum -= rms_input_volt_sum / rms_sample_num;
                        rms_input_volt_sum += (val * val);
                        break;
                    default:
                        break;
                }
            });

            modbus_regs.resonant_a = 2500;
            modbus_regs.resonant_b = 2500;
            modbus_regs.resonant_c = 2500;
            modbus_regs.resonant_d = 2500;
            pwm_set_pulse_dt(&pwm_ch1, pwm_ch1.period / 32);
            pwm_set_pulse_dt(&pwm_ch2, pwm_ch2.period / 32);
            pwm_set_pulse_dt(&pwm_ch3, pwm_ch3.period / 32);
            pwm_set_pulse_dt(&pwm_ch4, pwm_ch4.period / 32);
            pwm_set_pulse_dt(&pwm_relay, 0);

            while(1)
            {
                (void)modbus.mb_read_cv().try_wait_for(lk, 500ms);
                //this_thread::sleep_for(500ms);

                modbus_regs.plate_temp_a = rms_plate_ntc_a_val;
                modbus_regs.plate_temp_b = rms_plate_ntc_b_val;
                modbus_regs.plate_temp_c = rms_plate_ntc_c_val;
                modbus_regs.plate_temp_d = rms_plate_ntc_d_val;

                modbus_regs.current_a = rms_current_a_val;
                modbus_regs.current_b = rms_current_b_val;
                modbus_regs.current_c = rms_current_c_val;
                modbus_regs.current_d = rms_current_d_val;

                modbus_regs.duty_a = duty_ch1;
                modbus_regs.duty_b = duty_ch2;
                modbus_regs.duty_c = duty_ch3;
                modbus_regs.duty_d = duty_ch4;

                modbus_regs.igbt_temp_a = rms_ntc_diode_val;
                modbus_regs.igbt_temp_b = rms_ntc_igbt_val;

                modbus_regs.input_volt = CONVERT_VOLTAGE(rms_input_volt_val);
                modbus_regs.input_freq = rms_frequency_val;

                *(uint16_t *)&modbus_regs.info_flags_a &= 0xFFF0;
                *(uint16_t *)&modbus_regs.info_flags_b &= 0xFFF0;
                *(uint16_t *)&modbus_regs.info_flags_c &= 0xFFF0;
                *(uint16_t *)&modbus_regs.info_flags_d &= 0xFFF0;
                *(uint16_t *)&modbus_regs.info_flags_a |= mng->fan.get_fan_speed();
                *(uint16_t *)&modbus_regs.info_flags_b |= mng->fan.get_fan_speed();
                *(uint16_t *)&modbus_regs.info_flags_c |= mng->fan.get_fan_speed();
                *(uint16_t *)&modbus_regs.info_flags_d |= mng->fan.get_fan_speed();

                if(mng->fan.get_fan_error())
                {
                    modbus_regs.set_power_a = 0;
                    modbus_regs.set_power_b = 0;
                    modbus_regs.set_power_c = 0;
                    modbus_regs.set_power_d = 0;
                }

                if(!modbus_regs.set_power_a)
                {
                    pi_pwm_ch1.clear();
                    gpio_pin_set_dt(&pwm_sd1, true);
                }
                else
                {
                    gpio_pin_set_dt(&pwm_sd1, false);
                }
                if(!modbus_regs.set_power_b)
                {
                    pi_pwm_ch2.clear();
                    gpio_pin_set_dt(&pwm_sd2, true);
                }
                else
                {
                    gpio_pin_set_dt(&pwm_sd2, false);
                }
                if(!modbus_regs.set_power_c)
                {
                    pi_pwm_ch3.clear();
                    gpio_pin_set_dt(&pwm_sd3, true);
                }
                else
                {
                    gpio_pin_set_dt(&pwm_sd3, false);
                }
                if(!modbus_regs.set_power_d)
                {
                    pi_pwm_ch4.clear();
                    gpio_pin_set_dt(&pwm_sd4, true);
                }
                else
                {
                    gpio_pin_set_dt(&pwm_sd4, false);
                }                                

                if(relay_state)
                {
                    duty_relay = modbus_regs.resonant_b / 2;
                }
                else
                {
                    duty_relay = 0;
                }

                period_ch1 = modbus_regs.resonant_a;// TEST
                period_ch2 = modbus_regs.resonant_b;// TEST
                period_ch3 = modbus_regs.resonant_c;// TEST
                period_ch4 = modbus_regs.resonant_d;// TEST
                update_ch(config_ch1);//TEST
                update_ch(config_ch2);//TEST
                update_ch(config_ch3);//TEST
                update_ch(config_ch4);//TEST

                //k_work_submit(&work);// TEST ***
            }
        }
    };
    management managements;
}


