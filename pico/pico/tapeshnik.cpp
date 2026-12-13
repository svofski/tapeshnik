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

#define ML_NO_REQUEST   0
#define ML_STOP_REQUEST ' '
volatile int mainloop_request = ML_NO_REQUEST;

Boost boost(GPIO_EBOOST);
Motor motor(boost, GPIO_MOTOR_CONTROL);
Solenoid solenoid(GPIO_SOLENOID_CONTROL);
Wheel wheel(motor, solenoid, GPIO_MODE_ENTRY);
Bitstream bstream(wheel, GPIO_RDHEAD, GPIO_WRHEAD, GPIO_WREN, GPIO_READ_LED,
        GPIO_WRITE_LED);

Beepdetect beepdetect;

StatusLine statusline(wheel, motor);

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

struct SequencePlayer
{
    static constexpr ssize_t SEQ_LEN = 8;
    static constexpr ssize_t INPUT_BUF_LEN = 32;

    enum item_kind_t {
        SI_STOP, SI_FF, SI_PLAY, SI_REW
    };
    static const inline char * S_IK[] = {"SI_STOP", "SI_FF", "SI_PLAY", "SI_REW"};

    enum state_t {
        S_IDLE, S_CINPUT, S_PINPUT, S_TINPUT, S_PLAYBACK,
    };

    enum input_what_t {
        I_HOURS, I_MINUTES
    };

    struct seq_step_t {
        item_kind_t kind;
        int value;
    };

    // playback sequence
    seq_step_t sequence[SEQ_LEN];

    // input buffer
    char input_buf[INPUT_BUF_LEN + 1];
    int input_buf_pos = 0;

    int write_pos = 0;
    input_what_t input_what = I_HOURS;
    int read_pos = 0;
    bool first_time = true;

    int64_t debounce_us = time_us_64();
    int current_beep = 0;

    state_t state = S_IDLE;

    // add_seq(SI_FF, 5)  FF, stop after beep 5
    // add_seq(SI_PLAY, 2000) play 2000 ms
    // add_seq(SI_REW, 10) REW, stop after beep 10 
    // beep positions are absolute starting from BOT
    void add_seq(item_kind_t kind, int value)
    {
        if (write_pos >= SEQ_LEN)
            return;

        sequence[write_pos] = {kind, value};
        write_pos++;
    }

    void print_sequence()
    {
        statusline.printf("playback sequence: ");
        for (auto i = 0; i < write_pos; ++i) {
            statusline.printf("(%s,%d), ", S_IK[static_cast<int>(sequence[i].kind)],
                    sequence[i].value);
        }
    }

    void begin_input(state_t mode)
    {
        reset();
        state = mode;
        input_buf_pos = 0;
    }

    void reset()
    {
        current_beep = 0;
        read_pos = 0;
        write_pos = 0;
        input_what = I_HOURS;
        first_time = false;
        memset(sequence, 0, sizeof(sequence));
        state = S_IDLE;
    }

    int inputloop(int c)
    {
        switch (state) {
            case S_IDLE:
                return c;

            case S_CINPUT:    // counter input (not supporty!)
                return c;
            case S_PINPUT:    // beep input
            case S_TINPUT:    // hours, minutes: adds translation
                if (((c >= '0' && c <= '9') || (c == '-')) && input_buf_pos < INPUT_BUF_LEN) {
                    input_buf[input_buf_pos++] = c;
                    input_buf[input_buf_pos] = 0;
                    putchar(c);
                }
                else if (c == '\r' || c == '\n' || c == ',') {
                    putchar(c);
                    int new_ctr = atoi(input_buf);
                    input_buf_pos = 0;

                    int inf = 0, sup = 72;
                    if (state == S_TINPUT) {
                        switch (input_what) {
                            case I_HOURS:
                                // 1 is the initial beep + half the hours num
                                new_ctr = 1 + new_ctr / 2;
                                input_what = I_MINUTES;
                                break;
                            case I_MINUTES:
                                new_ctr = 13 + new_ctr / 2;
                                input_what = I_HOURS;
                                break;
                        }
                    }

                    if (!(new_ctr >= inf && new_ctr <= sup)) {
                        statusline.printf("error: input should be in [%d,%d]", inf, sup);
                        state = S_IDLE;
                    }
                    else {
                        add_seq(item_kind_t::SI_FF, new_ctr);
                        add_seq(item_kind_t::SI_PLAY, 2200);
                        if (write_pos == SEQ_LEN || c == '\r' || c == '\n') {
                            print_sequence();
                          
                            state = S_PLAYBACK;
                            read_pos = 0;
                            first_time = true;
                        }
                    }
                }

                if (input_buf_pos == INPUT_BUF_LEN) {
                    statusline.printf("error: sequence too long");
                    state = S_IDLE;
                }

                return ML_NO_REQUEST; // consume char
            case S_PLAYBACK:
                break;
            default:
                break;
        }

        return c;
    }

    void next_read_pos()
    {
        read_pos++;
        first_time = true;
    }

    void si_ff()
    {
        //if (first_time) printf("si_ff: first_time=%d\n", first_time);

        if (first_time) {
            first_time = false;
            mainloop_request = 'f';
            //printf("si_ff: first_time, request=f\n");
        }

        // normal beep interval is 170..180ms
        // consider 90 ms double-beep as a minutes block marker?
        if (beepdetect.detect_timestamp) {
            int dt = beepdetect.detect_timestamp - debounce_us;
            if (dt > 40'000) {
                debounce_us = time_us_64();
                current_beep++;
                statusline.printf("BEEP #%02d (%dms)", current_beep, dt/1000);

                if (current_beep == sequence[read_pos].value) {
                    add_alarm_in_ms(BEEPDETECT_DELAY_FF_MS,
                            delayed_next_read_pos, this, false);
                }
            }
            beepdetect.detect_timestamp = 0;
        }
    }

    static int64_t delayed_next_read_pos(alarm_id_t id, void * user_data)
    {
        SequencePlayer* that = static_cast<SequencePlayer *>(user_data);
        that->next_read_pos();
        return 0; // do not reschedule
    }

    void si_rew()
    {
        //if (first_time) printf("si_rew: first_time=%d\n", first_time);
    }

    void si_play()
    {
        //if (first_time) printf("si_play: first_time=%d\n", first_time);
        if (first_time) {
            first_time = false;
            mainloop_request = 'p';
            add_alarm_in_ms(sequence[read_pos].value, delayed_stop_cb, this, false);
            //printf("si_ff: first_time, request=p\n");
        }
    }

    void si_stop()
    {
        //if (first_time) printf("si_stop: first_time=%d\n", first_time);
        if (first_time) {
            first_time = false;
            mainloop_request = ' ';
            state = S_IDLE;
        }
    }

    void playloop()
    {
        if (state != S_PLAYBACK)
            return;

        beepdetect.loop();

        int old_pos;
        do {
            old_pos = read_pos;
            switch (sequence[read_pos].kind) {
                case SI_FF:
                    si_ff();
                    break;
                case SI_REW:
                    si_rew();
                    break;
                case SI_PLAY:
                    si_play();
                    break;
                case SI_STOP:
                    si_stop();
                    break;
            }
        } while (read_pos > old_pos);
    }

    static int64_t delayed_stop_cb(alarm_id_t id, void * user_data)
    {
        SequencePlayer* that = static_cast<SequencePlayer *>(user_data);
        that->next_read_pos();
        return 0; // to not reschedule
    }

};

#if (WITH_NEWTACH) && (NEWTACH_IS_BUTTON)
int prev_tacho2 = 0;
int tacho_button_delay = 0;
#endif


// SEEKMODE_BEEP

SequencePlayer splayer;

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

