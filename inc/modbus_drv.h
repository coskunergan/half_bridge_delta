/*
    Driver Modbus Lib

    Created on: July 10, 2024

    Author: Coskun ERGAN
*/

#pragma once
#include <stdio.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include "modbus_slave.h"

#include <zpp.hpp>
#include <zpp/timer.hpp>
#include <chrono>

namespace device_modbus_drv
{
    using namespace zpp;
    using namespace std::chrono;
    using namespace device_modbus_slave;
    ZPP_THREAD_STACK_DEFINE(drv_modbus_stack, 1024);
    const uint16_t drv_slave_id{3}; //  IPC-3{3(FSW0000233)} , IPC-2{1(FSW0000232)}(slave) , IPC-1{2(FSW0000231)}
    const size_t drv_modbus_try_count{5};// ~5sn
    const milliseconds modbus_stream_check_delay{3s};
    static condition_variable modbus_read_cv;
    static condition_variable modbus_write_cv;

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
    } info_flags_t;

    struct drv_registers
    {
        uint16_t drv_checksum;
        uint16_t drv_version;
        uint16_t input_volt;
        uint16_t input_freq;
        uint16_t reserve;
        uint16_t current_a;
        uint16_t current_b;
        uint16_t current_c;
        uint16_t current_d;
        uint16_t current_e;
        uint16_t duty_a;
        uint16_t duty_b;
        uint16_t duty_c;
        uint16_t duty_d;
        uint16_t duty_e;
        uint16_t resonant_a;
        uint16_t resonant_b;
        uint16_t resonant_c;
        uint16_t resonant_d;
        uint16_t resonant_e;
        uint16_t set_power_a;
        uint16_t set_power_b;
        uint16_t set_power_c;
        uint16_t set_power_d;
        uint16_t set_power_e;
        uint16_t get_power_a;
        uint16_t get_power_b;
        uint16_t get_power_c;
        uint16_t get_power_d;
        uint16_t get_power_e;
        info_flags_t info_flags_a;
        info_flags_t info_flags_b;
        info_flags_t info_flags_c;
        info_flags_t info_flags_d;
        info_flags_t info_flags_e;
        uint16_t plate_temp_a;
        uint16_t plate_temp_b;
        uint16_t plate_temp_c;
        uint16_t plate_temp_d;
        uint16_t plate_temp_e;
        uint16_t igbt_temp_a;
        uint16_t igbt_temp_b;
        uint16_t igbt_temp_c;
        uint16_t igbt_temp_d;
        uint16_t igbt_temp_e;
        uint16_t reserved[5];
    };

    drv_registers modbus_regs;

    static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

    static int holding_reg_rd(uint16_t addr, uint16_t *reg)
    {
        if(addr >= (sizeof(modbus_regs) / 2))
        {
            return -ENOTSUP;
        }
        else
        {
            (void)modbus_read_cv.notify_all();
        }

        *reg = ((uint16_t *)&modbus_regs)[addr];

        LOG_INF("Holding register read, addr %u", addr);

        return 0;
    }

    static int holding_reg_wr(uint16_t addr, uint16_t reg)
    {
        if(addr > 24 || addr < 20)
        {
            return -ENOTSUP;
        }
        else
        {
            (void)modbus_write_cv.notify_all();
        }

        ((uint16_t *)&modbus_regs)[addr] = reg;

        LOG_INF("Holding register write, addr %u", addr);

        return 0;
    }

    static struct modbus_user_callbacks mbs_cbs =
    {
        .coil_rd = nullptr,
        .coil_wr = nullptr,
        .input_reg_rd = holding_reg_rd,
        .holding_reg_rd = holding_reg_rd,
        .holding_reg_wr = holding_reg_wr,
    };
    const static struct modbus_iface_param client_param =
    {
        .mode = MODBUS_MODE_RTU,
        //.rx_timeout = 500000, // 500mSn
        .server = {
            .user_cb = &mbs_cbs,
            .unit_id = drv_slave_id,
        },
        .serial = {
            .baud = 9600,
            .parity = UART_CFG_PARITY_NONE,
            .stop_bits_client = UART_CFG_STOP_BITS_1,
        },
    };

    class modbus_drv : public modbus_slave
    {
    public:
        modbus_drv() : modbus_slave("modbus0", client_param)
        {
            static thread_data tcb;
            static thread t;
            const thread_attr attrs(
                thread_prio::preempt(10),
                thread_inherit_perms::no,
                thread_suspend::no
            );
            t = thread(tcb, drv_modbus_stack(), attrs, task_modbus_drv, this);
            gpio_pin_configure_dt(&led0, GPIO_OUTPUT_ACTIVE);
        }
        ~modbus_drv() = default;
        modbus_drv(modbus_drv &&) = delete;
        modbus_drv &operator=(modbus_drv &&) = delete;
        modbus_drv(const modbus_drv &) = delete;
        modbus_drv &operator=(const modbus_drv &) = delete;

        condition_variable &mb_read_cv()
        {
            return modbus_read_cv;
        }

        condition_variable &mb_write_cv()
        {
            return modbus_write_cv;
        }

    private:
        static void task_modbus_drv(modbus_drv *mb) noexcept
        {
            uint8_t count{0};
            mutex mb_mutex;
            unique_lock lk(mb_mutex);
            modbus_regs.drv_checksum = 0x1234;
            modbus_regs.drv_version = DRV_VERSION;

            while(1)
            {
                if(mb->mb_read_cv().try_wait_for(lk, 1000ms))
                {
                    count = 0;
                }
                else if(++count > 3)
                {
                    modbus_regs.set_power_a = 0;
                    modbus_regs.set_power_b = 0;
                    modbus_regs.set_power_c = 0;
                    modbus_regs.set_power_d = 0;
                }
                gpio_pin_toggle_dt(&led0);
            }
        }
    };

    modbus_drv modbus;
}
