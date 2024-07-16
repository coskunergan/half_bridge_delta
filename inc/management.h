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

#include <zpp.hpp>
#include <zpp/timer.hpp>
#include <chrono>
#include <vector>
#include <functional>
#include <list>
#include <math.h>

#include "modbus_drv.h"
#include "fan_control.h"

namespace namespace_management
{
    using namespace zpp;
    using namespace std::chrono;
    using namespace device_modbus_drv;
    using namespace device_fan;
    ZPP_THREAD_STACK_DEFINE(management_stack, 512);
    const milliseconds timeout_timer_procces{200ms};
    void *self;

    class management
    {
    public:
        fan_control fan;
        management() :
            timeout_timer(basic_timer(timeout_timer_callback))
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
            timeout_timer.start(timeout_timer_procces, timeout_timer_procces);
        }

    private:
        basic_timer<void(*)(timer_base *)> timeout_timer;

        static void timeout_timer_callback(timer_base *t)
        {
            //management *mng = (management *)namespace_management::self;
            //gpio_pin_toggle_dt(&led0);
        }
        static void task_management(management *mng) noexcept
        {
            mutex mb_mutex;
            unique_lock lk(mb_mutex);

            while(1)
            {
                (void)modbus.mb_read_cv().try_wait_for(lk, 500ms);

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
                //--------------
                //gpio_pin_toggle_dt(&led0);
                //--------------
            }
        }
    };
    management managements;
}

