#include "../src/eddy_waveform.hpp"
#include <iostream>

using Wave = agv_bridge::EddyWaveform;
#define CHECK(test) do { if (!(test)) { std::cerr << "failed: " #test << '\n'; return 1; } } while (0)

int main() {
    Wave wave;
    Wave::Samples samples{};
    samples[8] = 111;
    samples[9] = -111;
    samples[8*12+3] = 32767;
    samples[8*13+3] = -32768;
    wave.push(0xffffffffu, 100000000, samples);
    samples.fill(900);
    wave.push(0, 102000000, samples);
    auto batch = wave.take();
    CHECK(batch.size()==2 && wave.take().empty());
    CHECK(batch[0].filtered[8]==11 && batch[0].filtered[9]==-11);
    CHECK(batch[0].filtered[16]==9 && batch[0].filtered[17]==-9);
    CHECK(batch[1].tick==20 && batch[1].filtered[2]==90 && wave.breaks()==0);
    auto packed = Wave::pack(batch);
    CHECK(packed.size()==1360 && packed[40]==20);
    CHECK(packed[8+6]==13 && packed[8+7]==12);
    CHECK(packed[24+6]==13 && packed[24+7]==12);
    for (unsigned f=0; f<2; ++f) for (unsigned c=0; c<16; ++c) {
        const auto& expected = c<8 ? batch[f].raw : batch[f].filtered;
        for (unsigned i=0; i<20; ++i) {
            const auto k = 80 + c*80 + f*20 + i;
            CHECK((packed[k] | packed[k+40]<<8)==uint16_t(expected[i*8+c%8]));
        }
    }
    wave.push(1, 104000000, samples);
    CHECK(wave.take().front().filtered[2]>90); // preserve filter across sends
    wave.push(3, 108000000, samples);
    auto after = wave.take().front();
    CHECK(after.tick==80 && after.filtered[2]==900 && wave.breaks()==1);
    wave.push(4, 208000000, samples);
    CHECK(wave.take().front().tick==1080 && wave.breaks()==2);
    wave.invalidate();
    wave.push(5, 210000000, samples);
    CHECK(wave.take().front().tick==1120 && wave.breaks()==3);
    for (unsigned i=0;i<300;++i) wave.push(i+6,212000000+i*2000000,samples);
    CHECK(wave.overflows()==44 && wave.take().size()==256);
    return 0;
}
