#pragma once


extern volatile int mainloop_request;

struct SequencePlayer
{
    static constexpr ssize_t SEQ_LEN = 8;
    static constexpr ssize_t INPUT_BUF_LEN = 32;

    enum item_kind_t {
        SI_STOP, SI_FF, SI_PLAY, SI_REW, SI_SEEK_EOT,
    };
    static const inline char * S_IK[] = {"STOP", "FF", "PLAY", "REW", "SEEK_EOT"};

    enum state_t {
        S_IDLE, S_CINPUT, S_PINPUT, S_TINPUT, S_RINPUT, S_PLAYBACK_FF, S_PLAYBACK_REW,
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
    int doublebeep = 0;

    uint8_t lrselect = 0;   // even (0)/odd (1) numbers, left/right track relay 

    state_t state = S_IDLE;

    StatusLine& statusline;
    Beepdetect& beepdetect;

    SequencePlayer(StatusLine& statusline, Beepdetect& beepdetect) :
        statusline(statusline), beepdetect(beepdetect)
    {}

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

        lrselect = 0;
        gpio_init(GPIO_LRSELECT);
        gpio_set_dir(GPIO_LRSELECT, /* out */ true);
        gpio_put(GPIO_LRSELECT, 0);
    }

    int inputloop(int c)
    {
        if (c <= 0) return c;

        switch (state) {
            case S_IDLE:
                return c;

            case S_CINPUT:    // counter input (not supporty!)
                return c;
            case S_PINPUT:    // beep input
            case S_TINPUT:    // hours, minutes: adds translation
            case S_RINPUT:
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
                    else if (state == S_RINPUT) {
                        switch (input_what) {
                            case I_HOURS:
                                lrselect = new_ctr % 2;
                                new_ctr = new_ctr / 2;
                                input_what = I_MINUTES;
                                break;
                            case I_MINUTES:
                                lrselect = new_ctr % 2;
                                new_ctr = new_ctr / 2;
                                input_what = I_HOURS;
                                break;
                        }
                    }

                    if (!(new_ctr >= inf && new_ctr <= sup)) {
                        statusline.printf("error: input should be in [%d,%d]", inf, sup);
                        state = S_IDLE;
                    }
                    else {
                        if (state == S_TINPUT) {
                            add_seq(item_kind_t::SI_FF, new_ctr);
                            add_seq(item_kind_t::SI_PLAY, 2200);
                            if (write_pos == SEQ_LEN || c == '\r' || c == '\n') {
                                print_sequence();
                              
                                start_playback(S_PLAYBACK_FF);
                            }
                        }
                        else if (state == S_RINPUT) {
                            add_seq(item_kind_t::SI_REW, new_ctr);
                            add_seq(item_kind_t::SI_PLAY, 2300);
                            if (write_pos == SEQ_LEN || c == '\r' || c == '\n') {
                                add_seq(item_kind_t::SI_SEEK_EOT, 0);
                                print_sequence();
                              
                                start_playback(S_PLAYBACK_REW);
                            }
                        }
                    }
                }

                if (input_buf_pos == INPUT_BUF_LEN) {
                    statusline.printf("error: sequence too long");
                    state = S_IDLE;
                }

                return ML_NO_REQUEST; // consume char
                
            case S_PLAYBACK_FF:
            case S_PLAYBACK_REW:
                break;
            default:
                break;
        }

        return c;
    }

    void start_playback(state_t setstate)
    {
        state = setstate;
        substate = 0;
        read_pos = 0;
        first_time = true;
    }

    void next_read_pos()
    {
        read_pos++;
        first_time = true;
    }

    void si_ff()
    {
        //if (first_time) printf("si_ff: first_time=%d\n", first_time);

        beepdetect.listen_to = Beepdetect::BEEP_FF;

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

    // fast-forward until end of tape marker detected
    // EOT = triple beep
    void si_seek_eot()
    {
        beepdetect.listen_to = Beepdetect::BEEP_FF;

        if (first_time) {
            first_time = false;
            mainloop_request = 'f';
            doublebeep = 0;
        }

        if (beepdetect.detect_timestamp) {
            int dt = beepdetect.detect_timestamp - debounce_us;
            beepdetect.detect_timestamp = 0;
            if (dt < 40'000)
                return;
            
            debounce_us = time_us_64();
            if (dt < 110'000) {
                ++doublebeep;   // short interval, count
            }
            else {
                doublebeep = 0; // long interval, reset
            }
            ++current_beep;

            printf("\nSEEK EOT: BEEP #%02d (%dms) DOUBLE: %d", current_beep, dt/1000, doublebeep);
            statusline.printf("SEEK EOT: BEEP #%02d (%dms) DOUBLE: %d", current_beep, dt/1000, doublebeep);

            if (doublebeep == 2) {
                // that's our EOT
                add_alarm_in_ms(BEEPDETECT_DELAY_FF_EOT_MS, delayed_stop_cb, this, false);
            }
        }
    }

    static int64_t delayed_next_read_pos(alarm_id_t id, void * user_data)
    {
        SequencePlayer* that = static_cast<SequencePlayer *>(user_data);
        that->next_read_pos();
        return 0; // do not reschedule
    }

    bool after_22_hour = false;
    int substate = 0;

    void si_rew()
    {
        //if (first_time) printf("si_rew: first_time=%d\n", first_time);
        beepdetect.listen_to = Beepdetect::BEEP_REW;

        if (first_time) {
            first_time = false;
            mainloop_request = 'r';
            current_beep = -1000;
            doublebeep = 0;
        }

        // normal beep interval in rewind: ~80ms
        // beep duration ~10ms
        if (beepdetect.detect_timestamp) {
            int dt = beepdetect.detect_timestamp - debounce_us;
            beepdetect.detect_timestamp = 0;
            if (dt < 20'000)
                return;

            debounce_us = time_us_64();

            if (dt < 50'000) {
                ++doublebeep;
            }
            else {
                doublebeep = 0;
            }

            int delay = BEEPDETECT_DELAY_REW_MS;

            if (doublebeep == 1) {
                current_beep = -1;
                // enter minutes
                if (read_pos > 0) {
                    if (sequence[read_pos].value == 0) {
                        // minutes (todo: substate)
                        current_beep = 0; // minutes have double beep then a pause
                        delay = 5; // stop early for "o'clock"
                    }
                    else {
                        // but! same beep works for minutes 2,3, just different delay
                        if (sequence[read_pos].value == 1) {
                            delay = 80;
                        }
                        current_beep = 1; // count from 1
                    }
                }
            }
            else if (doublebeep == 2) {
                current_beep = 0;   // because there's a triple boop at the start...
            }
            else {
                // ignore short beeps like in doubleclicks
                if (dt > 50'000 && dt < 140'000) {
                    current_beep++;
                }
                else if (after_22_hour) {
                    // can't catch the double beep immediately after 22 hours
                    // but we know where we are, so simply start counting minutes here
                    if (sequence[read_pos].value == 0) {
                        current_beep = 0;
                        after_22_hour = 0;
                        delay = 0;  // stop asap
                    } 
                    else {
                        current_beep = 1;
                        if (sequence[read_pos].value == 1) {
                            delay = 80;
                        }
                    }
                }
            }

            printf("\nRBEEP #%02d (%dms) DOUBLE: %d\n", current_beep, dt/1000, doublebeep);
            statusline.printf("BEEP #%02d (%dms)", current_beep, dt/1000);

            if (current_beep >= sequence[read_pos].value) {
                after_22_hour = current_beep == 11 && read_pos == 0;
                
                add_alarm_in_ms(delay, delayed_next_read_pos, this, false);
            }
        }
    }

    void out_lrselect(uint8_t value)
    {
        printf("\nLRSELECT=%d\n", value);
        gpio_put(GPIO_LRSELECT, value);
    }

    void si_play()
    {
        //if (first_time) printf("si_play: first_time=%d\n", first_time);
        if (first_time) {
            first_time = false;
            mainloop_request = 'p';
            add_alarm_in_ms(sequence[read_pos].value, delayed_stop_cb, this, false);
            out_lrselect(lrselect);
            //printf("si_ff: first_time, request=p\n");
        }
    }

    void si_stop()
    {
        //if (first_time) printf("si_stop: first_time=%d\n", first_time);
        if (first_time) {
            first_time = false;
            mainloop_request = ' ';
            out_lrselect(0);
            state = S_IDLE;
        }
    }

    void playloop()
    {
        if (state != S_PLAYBACK_FF && state != S_PLAYBACK_REW)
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
                case SI_SEEK_EOT:
                    si_seek_eot();
                    break;
            }
        } while (read_pos > old_pos);
    }

    static int64_t delayed_stop_cb(alarm_id_t id, void * user_data)
    {
        SequencePlayer* that = static_cast<SequencePlayer *>(user_data);
        that->next_read_pos();
        that->out_lrselect(0);
        return 0; // to not reschedule
    }

};


