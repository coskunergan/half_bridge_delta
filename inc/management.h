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

namespace namespace_management
{
    using namespace zpp;
    using namespace std::chrono;
    using namespace device_modbus_drv;
    using namespace device_fan;
    using namespace device_adc;
    ZPP_THREAD_STACK_DEFINE(management_stack, 1024);
    const milliseconds calc_timer_procces{200ms};
    static const struct gpio_dt_spec relay = GPIO_DT_SPEC_GET(DT_ALIAS(relay), gpios);
    static const struct pwm_dt_spec pwm_ch1 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch1));
    static const struct pwm_dt_spec pwm_ch2 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch2));
    static const struct pwm_dt_spec pwm_ch3 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch3));
    static const struct pwm_dt_spec pwm_ch4 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch4));
    static const struct gpio_dt_spec pwm_sd1 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd1), gpios);
    static const struct gpio_dt_spec pwm_sd2 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd2), gpios);
    static const struct gpio_dt_spec pwm_sd3 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd3), gpios);
    static const struct gpio_dt_spec pwm_sd4 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd4), gpios);
    const size_t auto_system_off_count{30};
    void *self;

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

    const uint32_t rms_sample_num{16};
    const uint32_t rms_curr_sample_num{256};

    class management
    {
    public:
        fan_control fan;
        management() :
            calc_timer(basic_timer(calc_timer_callback)),
            second_timer(basic_timer(second_timer_callback))
        {
            namespace_management::self = this;
            static thread_data tcb;
            static thread t;
            const thread_attr attrs(
                thread_prio::preempt(10),
                thread_inherit_perms::no,
                thread_suspend::no
            );
            t = thread(tcb, management_stack(), attrs, task_management, this);
            calc_timer.start(calc_timer_procces, calc_timer_procces);
            second_timer.start(1s, 1s);
        }

    private:
        basic_timer<void(*)(timer_base *)> calc_timer;
        basic_timer<void(*)(timer_base *)> second_timer;
        static void second_timer_callback(timer_base *t)
        {
            management *mng = (management *)namespace_management::self;
            static uint32_t off_count = 0;
            if(mng->fan.get_fan_speed() | modbus_regs.set_power_a | modbus_regs.set_power_b | modbus_regs.set_power_c | modbus_regs.set_power_d)
            {
                off_count = 0;
                gpio_pin_set_dt(&relay, true);
            }
            else if(++off_count > auto_system_off_count)
            {
                gpio_pin_set_dt(&relay, false);
            }
        }
        static void calc_timer_callback(timer_base *t)
        {
            //management *mng = (management *)namespace_management::self;
            //gpio_pin_toggle_dt(&led0);
        }
        static void task_management(management *mng) noexcept
        {
            mutex mb_mutex;
            unique_lock lk(mb_mutex);

            gpio_pin_configure_dt(&pwm_sd1, GPIO_OUTPUT_ACTIVE);
            gpio_pin_configure_dt(&pwm_sd2, GPIO_OUTPUT_ACTIVE);
            gpio_pin_configure_dt(&pwm_sd3, GPIO_OUTPUT_ACTIVE);
            gpio_pin_configure_dt(&pwm_sd4, GPIO_OUTPUT_ACTIVE);
            gpio_pin_configure_dt(&relay, GPIO_OUTPUT_INACTIVE);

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
                    default:
                        break;
                }
            });

            while(1)
            {
                //(void)modbus.mb_read_cv().try_wait_for(lk, 500ms);
                this_thread::sleep_for(500ms);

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

                modbus_regs.plate_temp_a = rms_plate_ntc_a_val;
                modbus_regs.plate_temp_b = rms_plate_ntc_b_val;
                modbus_regs.plate_temp_c = rms_plate_ntc_c_val;
                modbus_regs.plate_temp_d = rms_plate_ntc_d_val;

                modbus_regs.current_a = rms_current_a_val;
                modbus_regs.current_b = rms_current_b_val;
                modbus_regs.current_c = rms_current_c_val;
                modbus_regs.current_d = rms_current_d_val;

                modbus_regs.igbt_temp_a = rms_ntc_diode_val;
                modbus_regs.igbt_temp_b = rms_ntc_igbt_val;

                mng->fan.fan_speed((*(uint16_t *)&modbus_regs.info_flags_a & 0xF) |
                                   (*(uint16_t *)&modbus_regs.info_flags_b & 0xF) |
                                   (*(uint16_t *)&modbus_regs.info_flags_c & 0xF) |
                                   (*(uint16_t *)&modbus_regs.info_flags_d & 0xF));

                if(mng->fan.get_fan_error())
                {
                    modbus_regs.set_power_a = 0;
                    modbus_regs.set_power_b = 0;
                    modbus_regs.set_power_c = 0;
                    modbus_regs.set_power_d = 0;
                }

                pwm_set_pulse_dt(&pwm_ch1, pwm_ch1.period / (2000 / modbus_regs.set_power_a));
                pwm_set_pulse_dt(&pwm_ch2, pwm_ch2.period / (2000 / modbus_regs.set_power_b));
                pwm_set_pulse_dt(&pwm_ch3, pwm_ch3.period / (2000 / modbus_regs.set_power_c));
                pwm_set_pulse_dt(&pwm_ch4, pwm_ch4.period / (2000 / modbus_regs.set_power_d));

                gpio_pin_set_dt(&pwm_sd1, !modbus_regs.set_power_a);
                gpio_pin_set_dt(&pwm_sd2, !modbus_regs.set_power_b);
                gpio_pin_set_dt(&pwm_sd3, !modbus_regs.set_power_c);
                gpio_pin_set_dt(&pwm_sd4, !modbus_regs.set_power_d);
            }
        }
    };
    management managements;
}

