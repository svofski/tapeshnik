#pragma once

#include <cstdio>
#include <cmath>
#include <cstdint>

#ifdef RASPBERRYPI_PICO
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#endif

#define BIGINT int32_t
#define BIGUINT uint32_t

#ifdef RASPBERRYPI_PICO
#define SAMPLE_RATE     16000   // 16 kHz (5.33 samples per 3 kHz cycle)
#else
#define SAMPLE_RATE     48000
#endif

#define WINDOW_MS          5       // scan using 5ms windows back to back
#define TARGET_FREQ_REW    2800    // beeps during rewind
#define TARGET_FREQ_FF     1325    // beeps during ff
#define BLOCK_SIZE      ((WINDOW_MS * SAMPLE_RATE) / 1000)    // 80

// correlator sample
template <int TARGET_FREQ>
class Correlator
{
public:
    static inline int16_t sin_lut[BLOCK_SIZE];
    static inline int16_t cos_lut[BLOCK_SIZE];

    inline static const bool initialized = []() {
        for (int n = 0; n < BLOCK_SIZE; n++) {
            float angle = 2.0f * M_PI * TARGET_FREQ * n / SAMPLE_RATE;
            sin_lut[n] = (int16_t)(sinf(angle) * 256.0f);
            cos_lut[n] = (int16_t)(cosf(angle) * 256.0f);
        }

        return true;
    }();

    public:

    Correlator()
    {
        (void)initialized;
    }

    // works on a block, true if beep (from gemini)
    bool detect(const int16_t *samples, uint32_t min_energy, uint32_t purity_percent) {
        BIGINT corr_i = 0;
        BIGINT corr_q = 0;
        BIGUINT total_energy = 0;
    
        for (int i = 0; i < BLOCK_SIZE; i++) {
            int32_t ac = samples[i];
            corr_i += ac * cos_lut[i];
            corr_q += ac * sin_lut[i];
            total_energy += (BIGUINT)(ac * ac);
        }
    
        // 3. Noise floor gate (ignore silence / background hiss)
        if (total_energy < min_energy) {
            //printf("total energy %d < min_energy %d\n", total_energy, min_energy);
            return false;
        }

        //printf("total energy: %d\n", total_energy);
    
        // 4. Remove Q8 scaling (divide by 256)
        corr_i >>= 8;
        corr_q >>= 8;
    
        // Tone power scaled so a pure sine wave equals ~total_energy
        // Theoretical max of (I^2 + Q^2) for a pure sine is (N/2) * total_energy
        BIGUINT tone_power = (BIGUINT)(corr_i * corr_i + corr_q * corr_q);
        BIGUINT expected_max = total_energy * (BLOCK_SIZE / 2);

        //printf("tone_power=%lld expected_max=%lld\n", tone_power, expected_max);
    
        // Check if tone purity exceeds threshold (e.g., 65% of total block energy)
        bool result =  (tone_power * 100ULL) > (expected_max * purity_percent);
        return result;
    }
};

class Beepdetect
{
    // Tuning parameters:
    // MIN_ENERGY: minimum AC amplitude^2 sum across window 
    // PURITY_PERCENT: 60-75% 
    const uint32_t MIN_ENERGY = 20000;//80000 * 4000; 

    // 60 works well but maybe skips a beep 
    const uint32_t PURITY_PERCENT = 50;

private:
    Correlator<TARGET_FREQ_FF> correlator_ff;
    Correlator<TARGET_FREQ_REW> correlator_rew;

    uint16_t buf_a[BLOCK_SIZE];
    uint16_t buf_b[BLOCK_SIZE];

    uint16_t *active_buf = buf_a;
    uint16_t *next_buf = buf_b;

    int write_pos;

    int dma_chan;
#ifdef RASPBERRYPI_PICO
    dma_channel_config dma_cfg;
#endif

public:
    int64_t detect_timestamp;

    enum beep_kind_t { BEEP_FF, BEEP_REW };

    beep_kind_t listen_to = BEEP_FF;

public:
    Beepdetect()
    {
    }

    void begin()
    {
#ifdef RASPBERRYPI_PICO
        adc_init();
        adc_gpio_init(26 + BEEPDETECT_ADC_CHANNEL);
        adc_select_input(BEEPDETECT_ADC_CHANNEL);
        adc_fifo_setup(true, true, 1, false, false);

        // 48 MHz / 16000 Hz = 3000 -> clkdiv = 2999.0f
        adc_set_clkdiv((48'000'000.0f / SAMPLE_RATE) - 1.0f);

        dma_chan = dma_claim_unused_channel(true);
        dma_cfg = dma_channel_get_default_config(dma_chan);
        channel_config_set_transfer_data_size(&dma_cfg, DMA_SIZE_16);
        channel_config_set_read_increment(&dma_cfg, false);
        channel_config_set_write_increment(&dma_cfg, true);
        channel_config_set_dreq(&dma_cfg, DREQ_ADC);

        dma_channel_configure(dma_chan, &dma_cfg, buf_a, &adc_hw->fifo,
                BLOCK_SIZE, true);
        adc_run(true);

#endif
    }

    void end()
    {
#ifdef RASPBERRYPI_PICO
        adc_run(false);
        dma_channel_unclaim(dma_chan);
#endif
    }

    void loop()
    {
#ifdef RASPBERRYPI_PICO
        if (dma_channel_is_busy(dma_chan))
            return;
        //dma_channel_wait_for_finish_blocking(dma_chan);
        dma_channel_configure(dma_chan, &dma_cfg, next_buf, &adc_hw->fifo, BLOCK_SIZE, true);

        preprocess_buffer((int16_t *)active_buf);

        if (listen_to == BEEP_FF) {
            if (correlator_ff.detect((const int16_t *)active_buf, 
                        MIN_ENERGY, PURITY_PERCENT)) {
                detect_timestamp = (int64_t)time_us_64();
            }
        }
        else {
            if (correlator_rew.detect((const int16_t *)active_buf, MIN_ENERGY, 35))
            {
                detect_timestamp = (int64_t)time_us_64();
            }
        }

        uint16_t *temp = active_buf;
        active_buf = next_buf;
        next_buf = temp;
#endif
    }

    void sample_in(int samp)
    {
        static int global_pos = 0;
        static int beep_start = -1;
        static int beep_dur = 0;

        active_buf[write_pos++] = 128 + samp / (256 * 1);
        global_pos++;
        if (write_pos == BLOCK_SIZE) {
            if (correlator_ff.detect((const int16_t *)active_buf, MIN_ENERGY, PURITY_PERCENT)) {
                if (beep_start == -1) {
                    beep_start = global_pos;
                }
                beep_dur += BLOCK_SIZE;
            } 
            else {
                if (beep_start >= 0) {
                    printf("Beep detected! @%d %02ds+%05dsamples duration=%d samples\n",
                            beep_start, 
                            beep_start / SAMPLE_RATE,
                            beep_start % SAMPLE_RATE,
                            beep_dur);

                    beep_start = -1;
                    beep_dur = 0;
                }
            }

            uint16_t *temp = active_buf;
            active_buf = next_buf;
            next_buf = temp;
            write_pos = 0;
        }
    }

    void preprocess_buffer(int16_t *samples)
    {
        int32_t sum = 0;
        for (int i = 0; i < BLOCK_SIZE; i++) {
            sum += samples[i] >> 4;
        }
        int32_t dc_offset = sum / BLOCK_SIZE;
    
        for (int i = 0; i < BLOCK_SIZE; i++) {
            samples[i] = (samples[i] >> 4)  - dc_offset;
        }
    }
};
