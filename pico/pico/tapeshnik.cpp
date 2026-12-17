/**
 * Copyright (c) 2023 svofski
 */

#include <pico/error.h>
#include <cstdio>
#include <cstring>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

#include "config.h"

#include "debounce.h"
#include "wheel.h"
#include "mainloop.h"
#include "tacho.h"
#include "bitstream.h"
#include "util.h"
#include "beepdetect.h"
#include "statusline.h"
#include "sequenceplayer.h"

volatile int mainloop_request = ML_NO_REQUEST;

Boost boost(GPIO_EBOOST);
Motor motor(boost, GPIO_MOTOR_CONTROL);
Solenoid solenoid(GPIO_SOLENOID_CONTROL);
Wheel wheel(motor, solenoid, GPIO_MODE_ENTRY);
Bitstream bstream(wheel, GPIO_RDHEAD, GPIO_WRHEAD, GPIO_WREN, GPIO_READ_LED,
        GPIO_WRITE_LED);

Beepdetect beepdetect;
StatusLine statusline(wheel, motor);
SequencePlayer splayer(statusline, beepdetect);

void request_wheel_stop()
{
    mainloop_request = ML_STOP_REQUEST;
}

int slice_num;

void freq_sweep()
{
    gpio_set_function(GPIO_WRHEAD, GPIO_FUNC_PWM);
    slice_num = pwm_gpio_to_slice_num(GPIO_WRHEAD);   // GP16, pin 21
    pwm_set_clkdiv_int_frac(slice_num, 62, 8);   // pwm slice frequency 125MHz/62.5 = 2MHz
    // useful sweep range: 100Hz..20000Hz
    // wrap = [2e6/100..2e6/20000] = [20000..100]
    pwm_set_enabled(slice_num, true);
    
    printf("linear sweep %d..%d Hz... on pin 21 ", 2000000/20000, 2000000/100);
    for (int i = 20000; i >= 100; --i) {
        pwm_set_wrap(slice_num, i);
        pwm_set_chan_level(slice_num, PWM_CHAN_A, i >> 1);
        sleep_ms(2);
    }
    pwm_set_enabled(slice_num, false);
    printf("done\n");
}

void freq_8(int hz)
{
    bstream.init();
    bstream.write_enable(true);

    gpio_set_function(GPIO_WRHEAD, GPIO_FUNC_PWM);
    auto slice_num = pwm_gpio_to_slice_num(GPIO_WRHEAD);   // GP16, pin 21
    pwm_set_clkdiv_int_frac(slice_num, 62, 8);   // pwm slice frequency 125MHz/62.5 = 2MHz
    // useful sweep range: 100Hz..20000Hz
    // wrap = [2e6/100..2e6/20000] = [20000..100]
    pwm_set_enabled(slice_num, true);
    
    printf("%d Hz... on pin 21, any key to abort ", hz);
    int div = static_cast<int>(125000000/62.5/hz);
    pwm_set_wrap(slice_num, div);
    pwm_set_chan_level(slice_num, PWM_CHAN_A, div >> 1);

    // wait until key press
    for (;;) {
        int c = getchar_timeout_us(1000); 
        if (c != PICO_ERROR_TIMEOUT) {
            printf("aborted\n");
            break;
        }
    }

    pwm_set_enabled(slice_num, false);
    gpio_set_function(GPIO_WRHEAD, GPIO_FUNC_NULL);
    printf("done\n");

    bstream.write_enable(false);
}

void freq_stop()
{
    pwm_set_enabled(slice_num, false);
    gpio_set_function(GPIO_WRHEAD, GPIO_FUNC_NULL);
}

#if (WITH_NEWTACH) && (NEWTACH_IS_BUTTON)
int prev_tacho2 = 0;
int tacho_button_delay = 0;
#endif

// SEEKMODE_BEEP

int main() {
    stdio_init_all();

    printf("tapeshnik\n");

    debounce_init();
    //wheel_init(GPIO_MOTOR_CONTROL, GPIO_SOLENOID_CONTROL, GPIO_MODE_ENTRY);

    tacho_init(GPIO_TACHO);

    wheel.init();

    beepdetect.begin();

    //gpio_disable_pulls(GPIO_RDHEAD);
    //gpio_pull_up(GPIO_RDHEAD);
    //gpio_set_dir(GPIO_RDHEAD, /* out */ true);
    //gpio_put(GPIO_RDHEAD, 1);

    // Wait forever
    while (1) {
        splayer.playloop();

        int c = mainloop_request;
        mainloop_request = ML_NO_REQUEST;
        if (c == ML_NO_REQUEST) {
            c = getchar_timeout_us(100);
#if (WITH_NEWTACH) && (NEWTACH_IS_BUTTON)
            if (c == PICO_ERROR_TIMEOUT) {
                int tacho2 = tacho_get_secondary_counter();
                if (tacho_button_delay > 0) {
                    --tacho_button_delay;
                    prev_tacho2 = tacho2;
                }
                if (tacho_button_delay == 0 && tacho2 > prev_tacho2) {
                    prev_tacho2 = tacho2;
                    tacho_button_delay = 10000;
                    //printf("tacho2 input as button: %d\n", tacho2);
                    if (wheel.get_position() != wheel_position_t::WP_PLAY) {
                        wheel.play();
                    }
                    else {
                        wheel.stop();
                    }
                }
            }
#endif
            if (mainloop_request != ML_NO_REQUEST) {
                c = mainloop_request;
            }
        }

        c = splayer.inputloop(c);

        switch (c) {
            case 'z': solenoid.pulse_ms(50);
                      break;
            case 'm': motor.enable(!motor.get_status());
                      printf("motor=%d\n", motor.get_status());
                      break;
            case ' ': wheel.stop();
                      freq_stop();
                      break;
            case 'p': wheel.play();
                      break;
            case 'f': wheel.ff();
                      break;
            case 'r': wheel.rew();
                      break;
            case 'g': splayer.begin_input(SequencePlayer::state_t::S_CINPUT);
                      statusline.printf("counter: ");
                      break;
            case 'h': splayer.begin_input(SequencePlayer::state_t::S_PINPUT);
                      statusline.printf("pulses: ");
                      break;
            case 't': splayer.begin_input(SequencePlayer::state_t::S_TINPUT);
                      statusline.printf("hours,minutes: ", "");
                      break;
            case 'R': splayer.begin_input(SequencePlayer::S_PLAYBACK_FF);
                      splayer.add_seq(SequencePlayer::item_kind_t::SI_SEEK_EOT, 0);
                      splayer.start_playback(SequencePlayer::S_PLAYBACK_FF);
                      statusline.printf("SEEK EOT");
                      break;
            case 'y': splayer.begin_input(SequencePlayer::state_t::S_RINPUT);
                      statusline.printf("[REW] hours, minutes: ");
                      break;
            case '0': tacho_set_counter(0);
                      break;
            case 's': freq_sweep();
                      break;
            case '1': freq_8(1000);
                      break;
            case '4': freq_8(4000);
                      break;
            case '8': freq_8(8000);
                      break;
            case '2': freq_8(20000);
                      break;
            case '3': freq_8(30000);
                      break;
                      //case '5': bstream.test();
                      //          break;
                      //case 'w': bstream.test(BS_TX);
                      //          break;
                      //case 'l': bstream.test(BS_RX);
                      //          break;
                      //case 'e': bstream.test_sector_rewrite();
                      //          break;
            case 'F': bstream.llformat();
                      break;
            case 'l': bstream.sector_scan(65535);
                      break;
            case 'w': bstream.test_write();
                      break;
            case 10:
            case 13:
                      info_println("\nHelp: m=motor, p=play, f=ff, r=rew, space=stop, 0=zero counter\n"
                              "z: solenoid pulse, s: freq_sweep, 1: 1000, 4: 4000, 8: 8000, 2: 20000, 3: 30000\n"
                              "F: llformat, l: sector_scan, w: test_write\n");
                      break;
        }

        statusline.invalidate_if_changed();

        if (statusline.invalid)
            statusline.paint();

    };

    return 0;
}

