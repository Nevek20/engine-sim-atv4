#include <gtest/gtest.h>

#include "../include/synthesizer.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

void setupStandardSynthesizer(Synthesizer &synth) {
    Synthesizer::Parameters params;
    params.audioBufferSize = 512 * 16;
    params.audioSampleRate = 16;
    params.inputBufferSize = 256;
    params.inputChannelCount = 8;
    params.inputSampleRate = 32;

    Synthesizer::AudioParameters audioParams;
    audioParams.airNoise = 0.0;
    audioParams.inputSampleNoise = 0.0;
    audioParams.levelerMaxGain = 1.0;
    audioParams.levelerMinGain = 1.0;
    audioParams.dF_F_mix = 0.0;
    params.initialAudioParameters = audioParams;

    synth.initialize(params);
}

void setupSynchronizedSynthesizer(Synthesizer &synth) {
    Synthesizer::Parameters params;
    params.audioBufferSize = 512 * 16;
    params.audioSampleRate = 32;
    params.inputBufferSize = 1024;
    params.inputChannelCount = 8;
    params.inputSampleRate = 32;

    Synthesizer::AudioParameters audioParams;
    audioParams.airNoise = 0.0;
    audioParams.inputSampleNoise = 0.0;
    audioParams.levelerMaxGain = 1.0;
    audioParams.levelerMinGain = 1.0;
    audioParams.dF_F_mix = 0.0;
    params.initialAudioParameters = audioParams;

    synth.initialize(params);
}

TEST(SynthesizerTests, SynthesizerSanityCheck) {
    Synthesizer synth;
    setupStandardSynthesizer(synth);
    synth.destroy();
}
/*
TEST(SynthesizerTests, SynthesizerConversionTest) {
    Synthesizer synth;
    setupStandardSynthesizer(synth);

    EXPECT_NEAR(synth.inputSampleToTimeOffset(0.0), 0.0, 1E-6);
    EXPECT_NEAR(synth.inputSampleToTimeOffset(1.0), 1 / 32.0, 1E-6);

    EXPECT_NEAR(synth.audioSampleToTimeOffset(0), -0.5, 1E-6);

    synth.destroy();
}

TEST(SynthesizerTests, SynthesizerTrimTest) {
    Synthesizer synth;
    setupStandardSynthesizer(synth);

    const double timeOffset0 = synth.audioSampleToTimeOffset(0);

    synth.trimInput(0.5, false);

    const double timeOffset1 = synth.audioSampleToTimeOffset(8);

    EXPECT_NEAR(timeOffset1, timeOffset0, 1E-6);

    synth.destroy();
}

TEST(SynthesizerTests, SynthesizerSampleTest) {
    Synthesizer synth;
    setupStandardSynthesizer(synth);

    for (int i = 0; i < 1024; ++i) {
        const double v = (double)i;
        const double data[] = { v, v, v, v, v, v, v, v };
        synth.writeInput(data);
    }

    const double end_t = 1023 / 32.0;

    const double v0 = synth.sampleInput(end_t, 0);
    const double v1 = synth.sampleInput(end_t - 1 / 64.0, 0);

    EXPECT_NEAR(v0, 1023.0, 1E-6);
    EXPECT_NEAR(v1, 1022.5, 1E-6);

    synth.trimInput(0.5);

    const double v0_trim = synth.sampleInput(end_t, 0);
    const double v1_trim = synth.sampleInput(end_t - 1 / 64.0, 0);

    EXPECT_NEAR(v0, v0_trim, 1E-6);
    EXPECT_NEAR(v1, v1_trim, 1E-6);

    synth.destroy();
}
*/

// The synthesizer as the simulator sets it up: 10 kHz physics, 44.1 kHz sound
void setupRealSynthesizer(Synthesizer &synth) {
    Synthesizer::Parameters params;
    params.audioBufferSize = 44100;
    params.audioSampleRate = 44100;
    params.inputBufferSize = 44100;
    params.inputChannelCount = 2;
    params.inputSampleRate = 10000;
    synth.initialize(params);

    // Drop the silence that initialize() fills the output with
    std::vector<int16_t> silence(params.audioBufferSize);
    synth.readAudioOutput(params.audioBufferSize, silence.data());
}

constexpr int TestBlocks = 100;
constexpr int StepsPerBlock = 100;  // 10 ms

// One block of exhaust pulses, 100 per second
void writePulses(Synthesizer &synth, int block, double amplitude) {
    for (int i = 0; i < StepsPerBlock; ++i) {
        const double t = (block * StepsPerBlock + i) / 10000.0;
        const double phase = std::fmod(100.0 * t, 1.0);
        const double v = amplitude * std::exp(-8.0 * phase);
        const double data[] = { v, 0.5 * v };
        synth.writeInput(data);
    }
}

void readAvailable(Synthesizer &synth, std::vector<int16_t> &output) {
    std::vector<int16_t> buffer(4096);
    const int n = synth.readAudioOutput((int)buffer.size(), buffer.data());
    output.insert(output.end(), buffer.begin(), buffer.begin() + n);
}

std::vector<int16_t> renderSingleThread(double amplitude) {
    Synthesizer synth;
    setupRealSynthesizer(synth);

    std::vector<int16_t> output;
    for (int block = 0; block < TestBlocks; ++block) {
        writePulses(synth, block, amplitude);
        synth.endInputBlock();
        synth.renderAudio();
        readAvailable(synth, output);
    }

    synth.endInputBlock();
    synth.destroy();
    return output;
}

TEST(SynthesizerTests, SilenceStaysSilent) {
    const std::vector<int16_t> output = renderSingleThread(0.0);
    EXPECT_NEAR(output.size(), 44100.0, 5.0);

    int peak = 0;
    for (int16_t x : output) peak = std::max(peak, std::abs((int)x));
    EXPECT_EQ(peak, 0);
}

TEST(SynthesizerTests, PulsesAreHeardWhateverTheirLevel) {
    // The leveler brings weak and strong engines to a similar level, and the
    // limiter keeps them inside 16 bits
    for (const double amplitude : { 1.0, 1E3, 1E6 }) {
        const std::vector<int16_t> output = renderSingleThread(amplitude);
        int peak = 0;
        for (int16_t x : output) peak = std::max(peak, std::abs((int)x));
        EXPECT_EQ(peak > 3000, true);
        EXPECT_EQ(peak <= 32767, true);
    }
}

TEST(SynthesizerTests, AudioThreadGivesTheSameSound) {
    const std::vector<int16_t> expected = renderSingleThread(1E3);

    Synthesizer synth;
    setupRealSynthesizer(synth);
    synth.startAudioRenderingThread();

    std::vector<int16_t> output;
    for (int block = 0; block < TestBlocks; ++block) {
        writePulses(synth, block, 1E3);
        synth.endInputBlock();
        synth.waitProcessed();
        readAvailable(synth, output);
    }

    // The thread may have taken a block before it was complete: let it finish
    for (int i = 0; i < 1000 && output.size() < expected.size(); ++i) {
        synth.endInputBlock();
        std::this_thread::sleep_for(1ms);
        readAvailable(synth, output);
    }

    synth.endAudioRenderingThread();
    synth.destroy();

    EXPECT_EQ(output.size(), expected.size());
    EXPECT_EQ(output == expected, true);
}
