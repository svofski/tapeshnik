#include <array>
#include <cstdint>
#include <cstdio>

namespace {

constexpr std::array<uint16_t, 256> make_fm_encode_lut()
{
    std::array<uint16_t, 256> lut{};
    for (int b = 0; b < 256; ++b) {
        uint8_t level = 0;
        uint16_t fm = 0;
        for (int i = 0; i < 8; ++i) {
            uint8_t clock = 1u - level;
            uint8_t bit = (b >> (7 - i)) & 1;
            if (!bit) {
                level = 1u - level;
            }
            fm = static_cast<uint16_t>((fm << 2) | (clock << 1) | level);
        }
        lut[b] = fm;
    }
    return lut;
}

constexpr std::array<uint16_t, 256> make_mfm_encode_lut()
{
    std::array<uint16_t, 256> lut{};
    for (int b = 0; b < 256; ++b) {
        uint8_t level = 0;
        uint8_t lastbit = 0;
        uint16_t mfm = 0;
        for (int i = 0; i < 8; ++i) {
            uint8_t clock = 0;
            uint8_t bit = (b >> (7 - i)) & 1;
            if (bit == 0) {
                clock = lastbit ? level : static_cast<uint8_t>(1u - level);
                level = clock;
            }
            else {
                clock = level;
                level = 1u - level;
            }
            mfm = static_cast<uint16_t>((mfm << 2) | (clock << 1) | level);
            lastbit = bit;
        }
        lut[b] = mfm;
    }
    return lut;
}

constexpr auto fm_encode_lut = make_fm_encode_lut();
constexpr auto mfm_encode_lut = make_mfm_encode_lut();

inline void decode_twobyte_flux(uint32_t word, uint8_t * c1, uint8_t * c2, uint8_t *prev_level)
{
    // Each data bit (odd positions 1, 3, ..., 31 from MSB) is the flux reversal
    // between the preceding clock bit and the data bit itself:
    //   bit(30 - 2k) ^ bit(31 - 2k) for k = 0..15.
    uint32_t x = (word ^ (word >> 1)) & 0x55555555u;
    x = (x | (x >> 1)) & 0x33333333u;
    x = (x | (x >> 2)) & 0x0F0F0F0Fu;
    x = (x | (x >> 4)) & 0x00FF00FFu;

    *prev_level = static_cast<uint8_t>(word & 1u);
    *c1 = static_cast<uint8_t>(x >> 16);
    *c2 = static_cast<uint8_t>(x);
}

} // namespace

// fm doesn't need prev_bit, but nice to have it for uniformity
uint32_t fm_encode_twobyte(uint8_t c1, uint8_t c2, uint8_t *cur_level, uint8_t *prev_bit)
{
    (void)prev_bit;
    uint16_t inv1 = static_cast<uint16_t>(-static_cast<uint16_t>(*cur_level & 1u));
    uint16_t hi = static_cast<uint16_t>(fm_encode_lut[c1] ^ inv1);
    uint16_t inv2 = static_cast<uint16_t>(-static_cast<uint16_t>(hi & 1u));
    uint16_t lo = static_cast<uint16_t>(fm_encode_lut[c2] ^ inv2);

    *cur_level = static_cast<uint8_t>(lo & 1u);
    return (static_cast<uint32_t>(hi) << 16) | lo;
}

// input is levels, translate into flux reversals
// drop all clock bits from mfm, resulting in two data bytes c1 and c2
void fm_decode_twobyte(uint32_t fm, uint8_t * c1, uint8_t * c2, uint8_t *prev_level)
{
    decode_twobyte_flux(fm, c1, c2, prev_level);
}



// 8 data bits -> 16 mfm-bits, updates cur_level and prev_bit for subsequent calling
// the result is in terms of absolute values, flux reversals implied
uint32_t mfm_encode_twobyte(uint8_t c1, uint8_t c2, uint8_t *cur_level, uint8_t *prev_bit)
{
    uint8_t level = *cur_level & 1u;
    uint8_t lastbit = *prev_bit & 1u;

    // Flipping initial level inverts all 16 output bits; when lastbit == 1 and
    // the byte's MSB is 0, suppressing the first clock flip also inverts all 16 bits.
    uint16_t inv1 = static_cast<uint16_t>(
        -static_cast<uint16_t>(level ^ (lastbit & ((c1 >> 7) ^ 1u))));
    uint16_t hi = static_cast<uint16_t>(mfm_encode_lut[c1] ^ inv1);

    level = static_cast<uint8_t>(hi & 1u);
    lastbit = static_cast<uint8_t>(c1 & 1u);

    uint16_t inv2 = static_cast<uint16_t>(
        -static_cast<uint16_t>(level ^ (lastbit & ((c2 >> 7) ^ 1u))));
    uint16_t lo = static_cast<uint16_t>(mfm_encode_lut[c2] ^ inv2);

    *prev_bit = static_cast<uint8_t>(c2 & 1u);
    *cur_level = static_cast<uint8_t>(lo & 1u);

    return (static_cast<uint32_t>(hi) << 16) | lo;
}


// input is levels, translate into flux reversals
// drop all clock bits from mfm, resulting in two data bytes c1 and c2
void mfm_decode_twobyte(uint32_t mfm, uint8_t * c1, uint8_t * c2, uint8_t *prev_level)
{
    decode_twobyte_flux(mfm, c1, c2, prev_level);
}

