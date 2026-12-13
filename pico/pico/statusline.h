#pragma once

#include <cstdio>
#include <cstdarg>

#include "wheel.h"

struct StatusLine
{
    bool invalid;
    char tacho_counter_str[256];
    int last_tacho_counter = -1;
    int last_wheel_position = -1;
    int last_motor_status = -1;

    static constexpr int extra_sz = 255;
    char extra_str[extra_sz + 1];
    int printf_pos = 0;

    Wheel& wheel;
    Motor& motor;

    StatusLine(Wheel &wheel, Motor& motor): wheel(wheel), motor(motor)
    {}

    void printf(const char *fmt, ...)
    {
        if (printf_pos >= extra_sz)
            return; // buffer full, drop further output
        va_list args;
        va_start(args, fmt);
        int n = std::vsnprintf(extra_str + printf_pos,
                extra_sz - printf_pos, fmt, args);
        va_end(args);
        if (n < 0)
            return;
        printf_pos += n;
        if (printf_pos > extra_sz)
            printf_pos = extra_sz;
        invalidate();
    }

    void paint()
    {
        if (!invalid) 
            return;

        invalid = false;

        last_tacho_counter = tacho_get_counter();
        last_wheel_position = wheel.get_position();
        last_motor_status = motor.get_status();

#if WITH_NEWTACH
        int32_t tc2 = tacho_get_secondary_counter();

        snprintf(tacho_counter_str, sizeof(tacho_counter_str) - 1, 
                "  %+05d:%+05d    %s\033[K", last_tacho_counter, tc2, extra_str);
#else
        snprintf(tacho_counter_str, sizeof(tacho_counter_str) - 1, 
                "  %+05d    %s\033[K", last_tacho_counter, extra_str);
#endif
        printf_pos = 0;

        int bgcolor = last_motor_status ? 44 : 42;
        switch (last_wheel_position) {
            case WP_STOP:
                blink_off();
                print_color(bgcolor, 37, "\r   STOP  ", tacho_counter_str);
                break;
            case WP_PLAY:
                blink_on();
                print_color(bgcolor, 37, "\r <|PLAY  ", tacho_counter_str);
                break;
            case WP_FF:
                blink_on();
                print_color(bgcolor, 37, "\r  <<FF   ", tacho_counter_str);
                break;
            case WP_REW:
                blink_on();
                print_color(bgcolor, 37, "\r  REW>>  ", tacho_counter_str);
                break;
        }
    }

    void invalidate_if_changed()
    {
        invalid |= 
            tacho_get_counter() != last_tacho_counter
            || wheel.get_position() != last_wheel_position
            || motor.get_status() != last_motor_status;
    }

    void invalidate()
    {
        invalid = true;
    }

};


