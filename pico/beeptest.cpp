#define PCTEST

#include <vector>

#include "pico/beepdetect.h"
#include "test/wav.h"
#include "test/util.h"

Beepdetect beepdet;
Wav wav;

int main()
{
    //wav.set_bytes(util::load_binfile("testdata/test20x.wav"));
    wav.set_bytes(util::load_binfile("testdata/sampled-ff-then-rew.wav"));

    beepdet.begin();

    for (size_t pos = 0; pos < wav.size(); ++pos) {
        int samp = wav.sample_at(pos);
        beepdet.sample_in(samp);
    }

    return 0;
}
