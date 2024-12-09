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
#include <zephyr/drivers/watchdog.h>
#include <zephyr/drivers/eeprom.h>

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
#include "half_driver.h"

#define IWDT_ADC_NUMBER         1
#define IWDT_ZERO_CROSS_NUMBER  2
#define IWDT_MODBUS_NUMBER      4
#define IWDT_CHECK_NUMBER ( IWDT_ADC_NUMBER + IWDT_ZERO_CROSS_NUMBER + IWDT_MODBUS_NUMBER )
#define EEPROM_CH_A_DUTY_ID     10
#define EEPROM_CH_B_DUTY_ID     20
#define EEPROM_CH_C_DUTY_ID     30
#define EEPROM_CH_D_DUTY_ID     40
#define EEPROM_DEDECT_LIMIT_ID  50

namespace namespace_management
{
    using namespace zpp;
    using namespace std::chrono;
    using namespace device_modbus_drv;
    using namespace device_fan;
    using namespace device_adc;
    ZPP_THREAD_STACK_DEFINE(management_stack, 2048);
    static const struct pwm_dt_spec pwm_relay = PWM_DT_SPEC_GET(DT_ALIAS(pwm_relay));
    static const struct gpio_dt_spec phase = GPIO_DT_SPEC_GET(DT_ALIAS(phase), gpios);
    static const struct pwm_dt_spec pwm_ch1 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch1));
    static const struct pwm_dt_spec pwm_ch2 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch2));
    static const struct pwm_dt_spec pwm_ch3 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch3));
    static const struct pwm_dt_spec pwm_ch4 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_ch4));
    static const struct gpio_dt_spec pwm_sd1 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd1), gpios);
    static const struct gpio_dt_spec pwm_sd2 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd2), gpios);
    static const struct gpio_dt_spec pwm_sd3 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd3), gpios);
    static const struct gpio_dt_spec pwm_sd4 = GPIO_DT_SPEC_GET(DT_ALIAS(pwm_sd4), gpios);
    static const struct gpio_dt_spec dedector_pin = GPIO_DT_SPEC_GET(DT_ALIAS(dedector_pin), gpios);
    static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
    static const struct device *eeprom = DEVICE_DT_GET(DT_ALIAS(eeprom_1));
    const struct mcux_ftm_config *config_relay = (struct mcux_ftm_config *)pwm_relay.dev->config;
    uint16_t &duty_relay = (uint16_t &)config_relay->base->CONTROLS[pwm_relay.channel].CnV;
    const size_t auto_system_off_count{5};
    const uint32_t rms_sample_num{8};
    const uint32_t rms_freq_sample_num{8};
    const uint32_t rms_curr_sample_num{256};
    uint16_t zero_cross_count{0};
    bool relay_state{false};
    static struct gpio_callback phase_cb_data;
    struct k_work work_second;
    struct k_work work_zero_cross;
    int wdt_channel_id;
    const struct device *const wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));
    const uint32_t phase_event_minimum_msec{5};
    uint32_t af_button_previous_event{0};
    uint32_t second_count{0};
    uint32_t connection_timeout{0};
    int iwdt_count{0};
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
        adc_input_volt,
        number_of_adc_ch,
    } adc_t;

    ADC adc;

    const half_driver &toReference(const half_driver *pointer)
    {
        return *pointer;
    }

    class management
    {
    public:
        fan_control fan;
        management() : second_timer(basic_timer(second_timer_callback))
        {
            namespace_management::self = this;
            //-------------------------------
            if(!device_is_ready(wdt))
            {
                printk("%s: device not ready.\n", wdt->name);
                return;
            }
            struct wdt_timeout_cfg wdt_config;
            wdt_config.flags = WDT_FLAG_RESET_SOC;
            wdt_config.window.min = 0U;
            wdt_config.window.max = 6000U;

            wdt_channel_id = wdt_install_timeout(wdt, &wdt_config);
            if(wdt_channel_id == -ENOTSUP)
            {
                printk("Callback support rejected, continuing anyway\n");
                wdt_config.callback = NULL;
                wdt_channel_id = wdt_install_timeout(wdt, &wdt_config);
                return;
            }
            if(wdt_channel_id < 0)
            {
                printk("Watchdog install error\n");
                return;
            }
            int err = wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG);
            if(err < 0)
            {
                printk("Watchdog setup error\n");
                return;
            }
            //-------------------------------
            static thread_data tcb;
            static thread t;
            const thread_attr attrs(
                thread_prio::preempt(10),
                thread_inherit_perms::no,
                thread_suspend::no
            );
            t = thread(tcb, management_stack(), attrs, task_management, this);
            second_timer.start(3s, 1s);
            k_work_init(&work_zero_cross, zero_cross_work);
            k_work_init(&work_second, second_work);
        }

    private:
        half_driver ch_a{pwm_ch1, dedector_pin, pwm_sd1, toReference(nullptr), ch_b};
        half_driver ch_b{pwm_ch2, dedector_pin, pwm_sd2, ch_a, ch_c};
        half_driver ch_c{pwm_ch3, dedector_pin, pwm_sd3, ch_b, ch_d};
        half_driver ch_d{pwm_ch4, dedector_pin, pwm_sd4, ch_c, toReference(nullptr)};
        basic_timer<void(*)(timer_base *)> second_timer;
        static void second_timer_callback(timer_base *t)
        {
            k_work_submit(&work_second);
        }

        static void phase_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pin) noexcept
        {
            uint32_t af_button_current_event = k_uptime_get_32();
            if((af_button_current_event - af_button_previous_event) < phase_event_minimum_msec)
            {
                return;
            }
            k_work_submit(&work_zero_cross);
            af_button_previous_event = af_button_current_event;
        }

        static void second_work(struct k_work *work)
        {
            management *mng = (management *)namespace_management::self;
            //----- relay control ------
            ++second_count;
            //---------------------------
            mng->ch_a.second_tick();
            mng->ch_b.second_tick();
            mng->ch_c.second_tick();
            mng->ch_d.second_tick();
            if(iwdt_count == IWDT_CHECK_NUMBER)
            {
                wdt_feed(wdt, wdt_channel_id);
            }
            iwdt_count = 0;
        }

        static void zero_cross_work(struct k_work *work)
        {
            management *mng = (management *)namespace_management::self;
            mng->ch_a.zero_cross_tick();
            mng->ch_b.zero_cross_tick();
            mng->ch_c.zero_cross_tick();
            mng->ch_d.zero_cross_tick();
            iwdt_count |= IWDT_ZERO_CROSS_NUMBER;
        }

        static void task_management(management *mng) noexcept
        {
            mutex mb_mutex;
            unique_lock lk(mb_mutex);
            bool calibration_done[4] = {true, true, true, true};
            uint16_t &pulse_duty_a = mng->ch_a.get_pulse_duty_reg();
            uint16_t &pulse_duty_b = mng->ch_b.get_pulse_duty_reg();
            uint16_t &pulse_duty_c = mng->ch_c.get_pulse_duty_reg();
            uint16_t &pulse_duty_d = mng->ch_d.get_pulse_duty_reg();
            uint16_t &dedect_lim_a = mng->ch_a.get_dedect_limit_reg();
            uint16_t &dedect_lim_b = mng->ch_b.get_dedect_limit_reg();
            uint16_t &dedect_lim_c = mng->ch_c.get_dedect_limit_reg();
            uint16_t &dedect_lim_d = mng->ch_d.get_dedect_limit_reg();
            uint16_t temp;
            eeprom_read(eeprom, EEPROM_DEDECT_LIMIT_ID, &temp, sizeof(temp));
            if(temp > 60 && temp < 300)
            {
                dedect_lim_a = temp;
                dedect_lim_b = temp;
                dedect_lim_c = temp;
                dedect_lim_d = temp;
                eeprom_read(eeprom, EEPROM_CH_A_DUTY_ID, &pulse_duty_a, sizeof(pulse_duty_a));
                eeprom_read(eeprom, EEPROM_CH_B_DUTY_ID, &pulse_duty_b, sizeof(pulse_duty_b));
                eeprom_read(eeprom, EEPROM_CH_C_DUTY_ID, &pulse_duty_c, sizeof(pulse_duty_c));
                eeprom_read(eeprom, EEPROM_CH_D_DUTY_ID, &pulse_duty_d, sizeof(pulse_duty_d));
            }

            gpio_pin_configure_dt(&phase, GPIO_INPUT);
            gpio_pin_interrupt_configure_dt(&phase, GPIO_INT_EDGE_BOTH);
            gpio_init_callback(&phase_cb_data, phase_isr, BIT(phase.pin));
            gpio_add_callback(phase.port, &phase_cb_data);
            gpio_pin_configure_dt(&led0, GPIO_OUTPUT_ACTIVE);

            adc.set_channel_repeat(adc_current_a, 32);
            adc.set_channel_repeat(adc_current_b, 32);
            adc.set_channel_repeat(adc_current_c, 32);
            adc.set_channel_repeat(adc_current_d, 32);

            adc.readAsyncISR(0us, [&](size_t idx, int16_t val)
            {
                switch((adc_t)idx)
                {
                    case adc_plate_ntc_ch_a:
                        mng->ch_a.set_ntc_plate_raw(val);
                        break;
                    case adc_plate_ntc_ch_b:
                        mng->ch_b.set_ntc_plate_raw(val);
                        break;
                    case adc_plate_ntc_ch_c:
                        mng->ch_c.set_ntc_plate_raw(val);
                        break;
                    case adc_plate_ntc_ch_d:
                        mng->ch_d.set_ntc_plate_raw(val);
                        break;
                    case adc_current_a:
                        mng->ch_a.set_current_raw(val);
                        break;
                    case adc_current_b:
                        mng->ch_b.set_current_raw(val);
                        break;
                    case adc_current_c:
                        mng->ch_c.set_current_raw(val);
                        break;
                    case adc_current_d:
                        mng->ch_d.set_current_raw(val);
                        break;
                    case adc_ntc_diode:
                        mng->ch_a.set_ntc_diode_raw(val);
                        mng->ch_b.set_ntc_diode_raw(val);
                        mng->ch_c.set_ntc_diode_raw(val);
                        mng->ch_d.set_ntc_diode_raw(val);
                        break;
                    case adc_ntc_igbt:
                        mng->ch_a.set_ntc_igbt_raw(val);
                        mng->ch_b.set_ntc_igbt_raw(val);
                        mng->ch_c.set_ntc_igbt_raw(val);
                        mng->ch_d.set_ntc_igbt_raw(val);
                        break;
                    case adc_input_volt:
                        mng->ch_a.set_input_volt_raw(val);
                        mng->ch_b.set_input_volt_raw(val);
                        mng->ch_c.set_input_volt_raw(val);
                        mng->ch_d.set_input_volt_raw(val);
                        iwdt_count |= IWDT_ADC_NUMBER;
                        break;
                    default:
                        break;
                }
            });

            //this_thread::sleep_for(10ms);

            pwm_set_pulse_dt(&pwm_relay, 0);

            const struct mcux_ftm_config *config_1
            {
                (struct mcux_ftm_config *)pwm_ch1.dev->config
            };
            const struct mcux_ftm_config *config_2
            {
                (struct mcux_ftm_config *)pwm_ch2.dev->config
            };
            const struct mcux_ftm_config *config_3
            {
                (struct mcux_ftm_config *)pwm_ch3.dev->config
            };
            const struct mcux_ftm_config *config_4
            {
                (struct mcux_ftm_config *)pwm_ch4.dev->config
            };

            arch_irq_lock();
            config_1->base->PWMLOAD |= FTM_PWMLOAD_LDOK_MASK;// update
            config_2->base->PWMLOAD |= FTM_PWMLOAD_LDOK_MASK;// update
            config_3->base->PWMLOAD |= FTM_PWMLOAD_LDOK_MASK;// update
            config_4->base->PWMLOAD |= FTM_PWMLOAD_LDOK_MASK;// update
            config_1->base->CNT = 0;// FOR SYNC
            config_2->base->CNT = 0;// FOR SYNC
            config_3->base->CNT = 0;// FOR SYNC
            config_4->base->CNT = 0;// FOR SYNC
            config_1->base->PWMLOAD |= FTM_PWMLOAD_LDOK_MASK;// update
            config_2->base->PWMLOAD |= FTM_PWMLOAD_LDOK_MASK;// update
            config_3->base->PWMLOAD |= FTM_PWMLOAD_LDOK_MASK;// update
            config_4->base->PWMLOAD |= FTM_PWMLOAD_LDOK_MASK;// update
            arch_irq_unlock(0);

            while(1)
            {
                if(modbus.mb_read_cv().try_wait_for(lk, 500ms))
                {
                    connection_timeout = 0;
                }
                else if(++connection_timeout > 6) // ~3sn
                {
                    modbus_regs.set_power_a = 0;
                    modbus_regs.set_power_b = 0;
                    modbus_regs.set_power_c = 0;
                    modbus_regs.set_power_d = 0;
                }
                gpio_pin_toggle_dt(&led0);
                if(modbus_regs.set_power_a | modbus_regs.set_power_b | modbus_regs.set_power_c | modbus_regs.set_power_d)
                {
                    second_count = 0;
                    if(relay_state == false)
                    {
                        relay_state = true;
                        duty_relay = 1000;
                    }
                }
                else if(second_count > auto_system_off_count)
                {
                    if(relay_state == true)
                    {
                        relay_state = false;
                        duty_relay = 0;
                    }
                }

                modbus_regs.plate_temp_a = mng->ch_a.get_ntc_plate_raw();
                modbus_regs.plate_temp_b = mng->ch_b.get_ntc_plate_raw();
                modbus_regs.plate_temp_c = mng->ch_c.get_ntc_plate_raw();
                modbus_regs.plate_temp_d = mng->ch_d.get_ntc_plate_raw();

                modbus_regs.info_flags_a.plate_hot_warn = (modbus_regs.plate_temp_a > 605) ? true : false;
                modbus_regs.info_flags_b.plate_hot_warn = (modbus_regs.plate_temp_b > 605) ? true : false;
                modbus_regs.info_flags_c.plate_hot_warn = (modbus_regs.plate_temp_c > 605) ? true : false;
                modbus_regs.info_flags_d.plate_hot_warn = (modbus_regs.plate_temp_d > 605) ? true : false;

                modbus_regs.fail_count_a = mng->ch_a.get_fail_count();
                modbus_regs.fail_count_b = mng->ch_b.get_fail_count();
                modbus_regs.fail_count_c = mng->ch_c.get_fail_count();
                modbus_regs.fail_count_d = mng->ch_d.get_fail_count();

                modbus_regs.get_power_a = mng->ch_a.get_power();
                modbus_regs.get_power_b = mng->ch_b.get_power();
                modbus_regs.get_power_c = mng->ch_c.get_power();
                modbus_regs.get_power_d = mng->ch_d.get_power();

                modbus_regs.resonant_a = mng->ch_a.get_period();
                modbus_regs.resonant_b = mng->ch_b.get_period();
                modbus_regs.resonant_c = mng->ch_c.get_period();
                modbus_regs.resonant_d = mng->ch_d.get_period();

                modbus_regs.duty_a = mng->ch_a.get_duty();
                modbus_regs.duty_b = mng->ch_b.get_duty();
                modbus_regs.duty_c = mng->ch_c.get_duty();
                modbus_regs.duty_d = mng->ch_d.get_duty();

                modbus_regs.igbt_temp_a = mng->ch_a.get_ntc_diode_raw();
                modbus_regs.igbt_temp_b = mng->ch_a.get_ntc_igbt_raw();

                //-------- igbt temp ------
#ifndef TEST_CODE
                modbus_regs.info_flags_a.igbt_high_temp = (modbus_regs.igbt_temp_b > 3800) ? true : (modbus_regs.igbt_temp_b < 3200) ? false : modbus_regs.info_flags_a.igbt_high_temp;
                modbus_regs.info_flags_b.igbt_high_temp = (modbus_regs.igbt_temp_b > 3800) ? true : (modbus_regs.igbt_temp_b < 3200) ? false : modbus_regs.info_flags_b.igbt_high_temp;
                modbus_regs.info_flags_c.igbt_high_temp = (modbus_regs.igbt_temp_b > 3800) ? true : (modbus_regs.igbt_temp_b < 3200) ? false : modbus_regs.info_flags_c.igbt_high_temp;
                modbus_regs.info_flags_d.igbt_high_temp = (modbus_regs.igbt_temp_b > 3800) ? true : (modbus_regs.igbt_temp_b < 3200) ? false : modbus_regs.info_flags_d.igbt_high_temp;
#endif
                modbus_regs.set_power_a = (modbus_regs.info_flags_a.igbt_high_temp) ? 0 : modbus_regs.set_power_a;
                modbus_regs.set_power_b = (modbus_regs.info_flags_b.igbt_high_temp) ? 0 : modbus_regs.set_power_b;
                modbus_regs.set_power_c = (modbus_regs.info_flags_c.igbt_high_temp) ? 0 : modbus_regs.set_power_c;
                modbus_regs.set_power_d = (modbus_regs.info_flags_d.igbt_high_temp) ? 0 : modbus_regs.set_power_d;

                //------- plate temp --------
#ifndef TEST_CODE
                modbus_regs.info_flags_a.plate_high_temp = (modbus_regs.plate_temp_a > 4000) ? true : (modbus_regs.plate_temp_a < 3000) ? false : modbus_regs.info_flags_a.plate_high_temp;
                modbus_regs.info_flags_b.plate_high_temp = (modbus_regs.plate_temp_b > 4000) ? true : (modbus_regs.plate_temp_b < 3000) ? false : modbus_regs.info_flags_b.plate_high_temp;
                modbus_regs.info_flags_c.plate_high_temp = (modbus_regs.plate_temp_c > 4000) ? true : (modbus_regs.plate_temp_c < 3000) ? false : modbus_regs.info_flags_c.plate_high_temp;
                modbus_regs.info_flags_d.plate_high_temp = (modbus_regs.plate_temp_d > 4000) ? true : (modbus_regs.plate_temp_d < 3000) ? false : modbus_regs.info_flags_d.plate_high_temp;
#endif
                modbus_regs.set_power_a = (modbus_regs.info_flags_a.plate_high_temp) ? 0 : modbus_regs.set_power_a;
                modbus_regs.set_power_b = (modbus_regs.info_flags_b.plate_high_temp) ? 0 : modbus_regs.set_power_b;
                modbus_regs.set_power_c = (modbus_regs.info_flags_c.plate_high_temp) ? 0 : modbus_regs.set_power_c;
                modbus_regs.set_power_d = (modbus_regs.info_flags_d.plate_high_temp) ? 0 : modbus_regs.set_power_d;

                modbus_regs.input_volt = mng->ch_a.get_voltage();
                modbus_regs.input_freq = mng->ch_a.get_freq();

                *(Info_Flags_t *)&modbus_regs.info_flags_a = mng->ch_a.get_info_flags();
                *(Info_Flags_t *)&modbus_regs.info_flags_b = mng->ch_b.get_info_flags();
                *(Info_Flags_t *)&modbus_regs.info_flags_c = mng->ch_c.get_info_flags();
                *(Info_Flags_t *)&modbus_regs.info_flags_d = mng->ch_d.get_info_flags();

                uint8_t fan_speed = *(uint8_t *)&modbus_regs.info_flags_a & 0xF;
                fan_speed = MAX(fan_speed, *(uint8_t *)&modbus_regs.info_flags_b & 0xF);
                fan_speed = MAX(fan_speed, *(uint8_t *)&modbus_regs.info_flags_c & 0xF);
                fan_speed = MAX(fan_speed, *(uint8_t *)&modbus_regs.info_flags_d & 0xF);
                mng->fan.fan_speed(fan_speed);
#ifndef TEST_CODE
                if(mng->fan.get_fan_error())
                {
                    *(uint8_t *)&modbus_regs.info_flags_a &= 0xF;
                    *(uint8_t *)&modbus_regs.info_flags_a |= 0x1;
                    *(uint8_t *)&modbus_regs.info_flags_b &= 0xF;
                    *(uint8_t *)&modbus_regs.info_flags_b |= 0x3;
                    *(uint8_t *)&modbus_regs.info_flags_c &= 0xF;
                    *(uint8_t *)&modbus_regs.info_flags_c |= 0x7;
                    *(uint8_t *)&modbus_regs.info_flags_d &= 0xF;
                    *(uint8_t *)&modbus_regs.info_flags_d |= 0xF;
                    modbus_regs.set_power_a = 0;
                    modbus_regs.set_power_b = 0;
                    modbus_regs.set_power_c = 0;
                    modbus_regs.set_power_d = 0;
                }
#endif
                if(modbus_regs.set_power_e == 123)
                {
                    modbus_regs.set_power_e = 0;
                    modbus_regs.set_power_a = 1;
                    modbus_regs.set_power_b = 1;
                    modbus_regs.set_power_c = 1;
                    modbus_regs.set_power_d = 1;
                    calibration_done[0] = false;
                    calibration_done[1] = false;
                    calibration_done[2] = false;
                    calibration_done[3] = false;
                    mng->ch_a.start_dedect_calibraiton();
                    mng->ch_b.start_dedect_calibraiton();
                    mng->ch_c.start_dedect_calibraiton();
                    mng->ch_d.start_dedect_calibraiton();
                }

                if(calibration_done[0] == false && mng->ch_a.get_duty() < 123)
                {
                    calibration_done[0] = true;
                    eeprom_write(eeprom, EEPROM_CH_A_DUTY_ID, &pulse_duty_a, sizeof(pulse_duty_a));
                }
                if(calibration_done[1] == false && mng->ch_b.get_duty() < 123)
                {
                    calibration_done[1] = true;
                    eeprom_write(eeprom, EEPROM_CH_B_DUTY_ID, &pulse_duty_b, sizeof(pulse_duty_b));
                }
                if(calibration_done[2] == false && mng->ch_c.get_duty() < 123)
                {
                    calibration_done[2] = true;
                    eeprom_write(eeprom, EEPROM_CH_C_DUTY_ID, &pulse_duty_c, sizeof(pulse_duty_c));
                }
                if(calibration_done[3] == false && mng->ch_d.get_duty() < 123)
                {
                    calibration_done[3] = true;
                    eeprom_write(eeprom, EEPROM_CH_D_DUTY_ID, &pulse_duty_d, sizeof(pulse_duty_d));
                    eeprom_write(eeprom, EEPROM_DEDECT_LIMIT_ID, &dedect_lim_d, sizeof(dedect_lim_d));
                }

                mng->ch_a.set_set_power(modbus_regs.set_power_a);
                mng->ch_b.set_set_power(modbus_regs.set_power_b);
                mng->ch_c.set_set_power(modbus_regs.set_power_c);
                mng->ch_d.set_set_power(modbus_regs.set_power_d);

                // mng->ch_a.set_period(modbus_regs.resonant_a);// TEST
                // mng->ch_b.set_period(modbus_regs.resonant_b);// TEST
                // mng->ch_c.set_period(modbus_regs.resonant_c);// TEST
                // mng->ch_d.set_period(modbus_regs.resonant_d);// TEST

                modbus_regs.igbt_temp_c = mng->ch_a.get_limits_val();
                modbus_regs.igbt_temp_d = mng->ch_b.get_limits_val();
                modbus_regs.igbt_temp_e = mng->ch_c.get_limits_val();
                modbus_regs.reserved[0] = mng->ch_d.get_limits_val();

                modbus_regs.reserved[1] = mng->ch_a.get_dedect_current();
                modbus_regs.reserved[2] = mng->ch_b.get_dedect_current();
                modbus_regs.reserved[3] = mng->ch_c.get_dedect_current();
                modbus_regs.reserved[4] = mng->ch_d.get_dedect_current();

                uint16_t total_power = mng->ch_a.get_power();
                total_power += mng->ch_b.get_power();
                total_power += mng->ch_c.get_power();
                total_power += mng->ch_d.get_power();

                mng->ch_a.set_total_power(total_power);
                mng->ch_b.set_total_power(total_power);
                mng->ch_c.set_total_power(total_power);
                mng->ch_d.set_total_power(total_power);

#ifdef TEST_CODE
                k_work_submit(&work_zero_cross);// TEST ************ !!!!! ***
#endif

                iwdt_count |= IWDT_MODBUS_NUMBER;
            }
        }
    };
    management managements;
}


