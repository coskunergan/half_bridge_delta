/*
    Fan Control Lib

    Created on: July 16, 2024

    Author: Coskun ERGAN
*/

#pragma once
#include <stdio.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>

#include <zpp.hpp>
#include <zpp/timer.hpp>
#include <chrono>
#include <forward_list>
#include <zpp/thread.hpp>
#include <zpp/fmt.hpp>

namespace device_fan
{
    using namespace zpp;
    using namespace std::chrono;
#if !DT_NODE_EXISTS(DT_NODELABEL(fan))
#error "Overlay for gipo node not properly defined."
#endif
    static const struct gpio_dt_spec fan_pin =
        GPIO_DT_SPEC_GET_OR(DT_NODELABEL(fan), gpios,
                            {
                                0
                            });
    const milliseconds pwm_period_ms{16};
    milliseconds pwm_high_ms{pwm_period_ms / 2};
    milliseconds pwm_low_ms{pwm_period_ms / 2};
    void *self;

    class fan_control
    {
    public:
        fan_control() : tmr(basic_timer(timer_callback))
        {
            device_fan::self = this;
            gpio_pin_configure_dt(&fan_pin, GPIO_OUTPUT_INACTIVE);
        }
        ~fan_control() = default;
        fan_control(fan_control &&) = delete;
        fan_control &operator=(fan_control &&) = delete;
        fan_control(const fan_control &) = delete;
        fan_control &operator=(const fan_control &) = delete;

        void fan_speed(uint8_t set)/*  0 -> 15 */
        {
            if(m_set != set)
            {
                if(set == 0)
                {
                    tmr.stop();
                    gpio_pin_set_dt(&fan_pin, false);
                }
                else
                {
                    pwm_high_ms = (pwm_period_ms / 16) * set;
                    pwm_low_ms = pwm_period_ms - pwm_high_ms;
                }
                if(m_set == 0)
                {
                    gpio_pin_set_dt(&fan_pin, true);
                    tmr.start(pwm_high_ms);
                }
                m_set = set;
            }
        }

    private:
        uint8_t m_set {0};
        basic_timer<void(*)(timer_base *)> tmr;
        static void timer_callback(timer_base *t)
        {
            fan_control *slf = (fan_control *)device_fan::self;
            if(gpio_pin_get_dt(&fan_pin))
            {
                gpio_pin_set_dt(&fan_pin, false);
                slf->tmr.start(pwm_low_ms);
            }
            else
            {
                gpio_pin_set_dt(&fan_pin, true);
                slf->tmr.start(pwm_high_ms);
            }
        }
    };
}
