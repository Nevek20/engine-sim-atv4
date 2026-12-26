#include "../include/synthesizer.h"

#include "../include/utilities.h"
#include "../include/impulse_response_tone.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <cstring>

#undef min
#undef max

namespace {
    // Relative gains of the different sound layers. They are expressed
    // relative to the exhaust pressure signal, which keeps them consistent
    // with existing engine scripts (audio_volume, impulse responses, etc.).
    // Rasp level relative to the peak of the radiated exhaust pulse
    constexpr float RaspGain = 0.75f;

    // Exhaust pipe resonance: share of the wave that comes back from each
    // round trip at low frequencies (open end x engine end x losses). The
    // muffler (impulse response) already has resonances of its own; at 0.6
    // the peaks were +8 dB and the engine harmonics flared up one by one
    // while sweeping through them as the revs dropped (a "wah-wah" warble).
    // 0.3 gives +3 / -2 dB.
    constexpr float PipeFeedback = 0.3f;
    // Gas in the pipe heats up quickly under load and cools down slowly
    constexpr float PipeHeatingTime = 0.8f;    // [s]
    constexpr float PipeCoolingTime = 3.0f;    // [s]
    constexpr float RaspQ = 0.7f;

    // Exhaust jet (tailpipe flow) noise
    constexpr float JetGain = 0.05f;
    constexpr float JetStrouhal = 0.2f;
    constexpr float JetQ = 0.6f;
    constexpr float JetMinFrequency = 120.0f;   // [Hz]
    constexpr float JetMaxFrequency = 2500.0f;  // [Hz]
    constexpr float JetReferenceVelocity = 100.0f;  // [m/s]
    constexpr float JetExponent = 2.5f;
    constexpr float JetMaxLevel = 2.0f;

    // Share of the engine's "jitter" left at idle, and the tailpipe gas
    // speed at which it reaches full strength
    constexpr float JitterFloor = 0.2f;
    constexpr float JitterFullVelocity = 60.0f;  // [m/s]
    // The rasp sits in the 1-6 kHz band. Below ~1 kHz, pulse-modulated noise
    // reads as a "raspberry" (fart) instead of an exhaust.
    constexpr float RaspMinFrequency = 1000.0f;
    constexpr float RaspMaxFrequency = 6000.0f;
    // Short release: the noise comes in bursts locked to each exhaust pulse,
    // so it rides on the firing rhythm instead of becoming a steady hiss.
    constexpr float RaspRelease = 0.0015f;
    constexpr float IntakeDerivativeMix = 0.0006f;
    constexpr float IntakeHissGain = 0.35f;
    constexpr float BlockGain = 0.3f;
    constexpr float ValveTickGain = 0.5f;

    // Mix of the leveled layers relative to the exhaust (amplitude)
    constexpr float IntakeMix = 0.3f;
    constexpr float MechanicalMix = 0.1f;

    // Starter motor, relative to the leveler target (amplitude)
    constexpr float StarterMix = 0.5f;
    constexpr float StarterMeshGain = 0.6f;
    constexpr float StarterMotorGain = 0.5f;
    constexpr float StarterClickGain = 0.25f;
    constexpr float StarterMeshCutoff = 1800.0f;   // [Hz] gear whine through the housing

    // Compression of the final mix (the layers are already compressed)
    constexpr float MasterCompression = 0.3f;

    // Output limiter
    constexpr float LimiterThreshold = 0.89f * 32767.0f;   // ~ -1 dBFS
    constexpr float SoftClipKnee = 0.92f * 32767.0f;
    constexpr float SoftClipCeiling = 32767.0f;
}

Synthesizer::Synthesizer() {
    m_inputChannels = nullptr;
    m_inputChannelCount = 0;
    m_inputBufferSize = 0;
    m_inputWriteOffset = 0.0;
    m_inputSamplesRead = 0;
    m_latency = 0;

    m_audioBufferSize = 0;

    m_inputSampleRate = 0.0;
    m_audioSampleRate = 0.0;
    m_antialiasingSampleRate = 0.0;

    m_lastInputSampleOffset = 0.0;

    std::memset(m_limiterDelay, 0, sizeof(m_limiterDelay));
    m_limiterIndex = 0;
    m_limiterHold = 0;
    m_limiterHoldGain = 1.0f;
    m_limiterGain = 1.0f;
    m_limiterRelease = 0.0f;
    m_filterUpdateCounter = 0;

    m_run = true;
    m_processed = true;
    m_thread = nullptr;
    m_filters = nullptr;
    m_engineBayFilters = nullptr;
}

Synthesizer::~Synthesizer() {
    assert(m_inputChannels == nullptr);
    assert(m_thread == nullptr);
    assert(m_filters == nullptr);
    assert(m_engineBayFilters == nullptr);
}

void Synthesizer::initialize(const Parameters &p) {
    m_inputChannelCount = p.inputChannelCount;
    m_inputBufferSize = p.inputBufferSize;
    m_inputWriteOffset = p.inputBufferSize;
    m_audioBufferSize = p.audioBufferSize;
    m_inputSampleRate = p.inputSampleRate;
    m_audioSampleRate = p.audioSampleRate;
    m_audioParameters = p.initialAudioParameters;
    m_renderParameters = m_audioParameters;

    m_inputSamplesRead = 0;

    m_inputWriteOffset = 0;
    m_processed = true;

    m_audioBuffer.initialize(p.audioBufferSize);

    // The last input channel carries the engine bay (intake + mechanical)
    m_inputChannels = new InputChannel[p.inputChannelCount + 1];
    for (int i = 0; i < p.inputChannelCount + 1; ++i) {
        for (int s = 0; s < StreamCount; ++s) {
            m_inputChannels[i].transferBuffer[s] = new float[p.inputBufferSize];
            m_inputChannels[i].data[s].initialize(p.inputBufferSize);
        }

        if (i < p.inputChannelCount) {
            m_inputChannels[i].streamCount = ExhaustStreamCount;
            m_inputChannels[i].antialiased[Stream_Pressure] = true;
        }
        else {
            m_inputChannels[i].streamCount = EngineBayStreamCount;
            m_inputChannels[i].antialiased[Stream_Intake] = true;
            m_inputChannels[i].antialiased[Stream_Combustion] = true;
        }
    }

    const float fs = m_audioSampleRate;

    m_filters = new ProcessingFilters[p.inputChannelCount];
    for (int i = 0; i < p.inputChannelCount; ++i) {
        ProcessingFilters &f = m_filters[i];

        f.airNoiseLowPass.setCutoffFrequency(
            m_audioParameters.airNoiseFrequencyCutoff, fs);

        f.derivative.m_dt = 1 / fs;

        f.inputDcFilter.setCutoffFrequency(10.0);
        f.inputDcFilter.m_dt = 1 / fs;

        f.jitterFilter.initialize(
            10,
            m_audioParameters.inputSampleNoiseFrequencyCutoff,
            fs);

        // Turbulence bursts last a few milliseconds per exhaust event
        f.turbulenceEnvelope.setCutoff(300.0f, fs);
        f.pulseMagnitudeEnvelope.setCutoff(300.0f, fs);
        f.pulsePeakRelease = 1.0f - std::exp(-1.0f / (RaspRelease * fs));
        f.turbulenceFrequency.setCutoff(40.0f, fs);
        f.turbulenceFrequency.reset(1600.0f);
        f.turbulenceFilter.setParameters(1600.0f, RaspQ, fs);
        f.outletVelocity.setCutoff(15.0f, fs);
        f.jetFilter.setParameters(300.0f, JetQ, fs);

        f.pipe.initialize(fs, 0.12f);
        f.pipe.setGeometry(1.0f, 0.025f);
        f.pipeTemperature = 300.0f;
        f.noise.seed(0x1234567u + 7919u * i);
    }

    m_engineBayFilters = new EngineBayFilters;
    {
        EngineBayFilters &b = *m_engineBayFilters;
        b.intakeDcFilter.setCutoffFrequency(25.0f);
        b.intakeHighPass.setHighPass(60.0f, 0.707f, fs);
        b.intakeDcFilter.m_dt = 1 / fs;
        b.intakeDerivative.m_dt = 1 / fs;
        b.intakeBody.setLowPass(1400.0f, 0.8f, fs);
        b.intakeResonance.setPeak(220.0f, 1.2f, 4.0f, fs);
        b.intakeTurbulenceEnvelope.setCutoff(12.0f, fs);
        b.intakeNoiseFilter.setParameters(1600.0f, 0.6f, fs);

        b.combustionHighPass[0].setHighPass(500.0f, 0.707f, fs);
        b.combustionHighPass[1].setHighPass(500.0f, 0.707f, fs);
        b.blockResonance[0].setBandPass(1150.0f, 2.5f, fs);
        b.blockResonance[1].setBandPass(2400.0f, 3.5f, fs);
        b.blockResonance[2].setBandPass(4300.0f, 4.0f, fs);

        b.valveResonance[0].setBandPass(2900.0f, 2.2f, fs);
        b.valveResonance[1].setBandPass(6200.0f, 2.8f, fs);
        b.activity.setTimeConstant(0.2f, fs);
        b.valveEnvelope = 0.0f;
        b.valveDecay = std::exp(-1.0f / (0.0007f * fs));

        // Starter motor
        b.starterEnvelope.setTimeConstant(0.015f, fs);
        b.gearRattle.setCutoff(180.0f, fs);
        b.brushNoise.setParameters(1500.0f, 0.9f, fs);
        b.clickThump.setParameters(140.0f, 5.0f, fs);
        b.clickMetal[0].setParameters(3100.0f, 18.0f, fs);
        b.clickMetal[1].setParameters(5700.0f, 22.0f, fs);
        b.clickBurstDecay = std::exp(-1.0f / (0.0015f * fs));
        b.starterHighPass.setHighPass(90.0f, 0.707f, fs);
        b.starterHousing.setPeak(1800.0f, 1.5f, 4.0f, fs);

        b.noise.seed(0xBADC0DEu);
    }

    m_antialiasingSampleRate = 0.0f;
    updateInputAntialiasing();

    m_levelingFilter.p_target = m_audioParameters.levelerTarget;
    m_levelingFilter.p_maxLevel = m_audioParameters.levelerMaxGain;
    m_levelingFilter.p_minLevel = m_audioParameters.levelerMinGain;
    m_levelingFilter.p_compression = MasterCompression;
    m_levelingFilter.setSampleRate(fs);

    LevelingFilter *buses[] = { &m_exhaustBus, &m_intakeBus, &m_mechanicalBus };
    for (LevelingFilter *bus : buses) {
        bus->p_target = m_audioParameters.levelerTarget;
        bus->p_minLevel = 0.0f;
        bus->p_maxLevel = 1E12f;
        bus->p_compression = m_audioParameters.levelerCompression;
        bus->setSampleRate(fs);
        bus->setMaxGainRise(30.0f);
        bus->setLimits(60.0f, 10.0f);
    }
    // The exhaust drops by ~20 dB whenever nothing burns: lifting off at
    // high rpm, or the rev limiter cutting the ignition. A fast detector
    // (held for longer than one firing interval, so it does not ripple
    // inside an engine cycle) lets the compressor fill those gaps instead
    // of the sound fading out at high rpm.
    m_exhaustBus.setPeakTiming(0.06f, 0.02f);
    m_exhaustBus.setMaxGainRise(200.0f);
    m_antialiasing.setCutoffFrequency(m_audioSampleRate * 0.45f, m_audioSampleRate);
    m_rawAntialiasing.setCutoffFrequency(m_audioSampleRate * 0.45f, m_audioSampleRate);

    std::memset(m_limiterDelay, 0, sizeof(m_limiterDelay));
    m_limiterIndex = 0;
    m_limiterHold = 0;
    m_limiterHoldGain = 1.0f;
    m_limiterGain = 1.0f;
    m_limiterRelease = 1.0f - std::exp(-1.0f / (0.12f * fs));

    for (int i = 0; i < m_audioBufferSize; ++i) {
        m_audioBuffer.write(0);
    }
}

void Synthesizer::setExhaustPipe(int index, float length, float radius) {
    if (index < 0 || index >= m_inputChannelCount) return;
    m_filters[index].pipe.setGeometry(length, radius);
    m_filters[index].pipe.reset();
}

void Synthesizer::setExhaustPipeSimulated(int index, bool simulated) {
    if (index < 0 || index >= m_inputChannelCount) return;
    m_filters[index].simulatedPipe = simulated;
}

void Synthesizer::initializeImpulseResponse(
    const int16_t *impulseResponse,
    unsigned int samples,
    float volume,
    int index)
{
    unsigned int clippedLength = 0;
    for (unsigned int i = 0; i < samples; ++i) {
        if (std::abs(impulseResponse[i]) > 100) {
            clippedLength = i + 1;
        }
    }

    const unsigned int sampleCount = std::min(10000U, clippedLength);
    std::vector<float> response(sampleCount);
    for (unsigned int i = 0; i < sampleCount; ++i) {
        response[i] = static_cast<float>(impulseResponse[i]) / INT16_MAX;
    }

    // Even out the broad tone of the recording: the pipes are simulated now
    response = impulse_response_tone::flatten(
        response,
        (m_audioSampleRate > 0) ? m_audioSampleRate : 44100.0);

    m_filters[index].convolution.initialize(static_cast<int>(response.size()));
    for (size_t i = 0; i < response.size(); ++i) {
        m_filters[index].convolution.getImpulseResponse()[i] = volume * response[i];
    }
}

void Synthesizer::startAudioRenderingThread() {
    m_run = true;
    m_thread = new std::thread(&Synthesizer::audioRenderingThread, this);
}

void Synthesizer::endAudioRenderingThread() {
    if (m_thread != nullptr) {
        m_run = false;
        endInputBlock();

        m_thread->join();
        delete m_thread;

        m_thread = nullptr;
    }
}

void Synthesizer::destroy() {
    m_audioBuffer.destroy();

    if (m_inputChannels != nullptr) {
        for (int i = 0; i < m_inputChannelCount + 1; ++i) {
            for (int s = 0; s < StreamCount; ++s) {
                m_inputChannels[i].data[s].destroy();
                delete[] m_inputChannels[i].transferBuffer[s];
                m_inputChannels[i].transferBuffer[s] = nullptr;
            }
        }
    }

    if (m_filters != nullptr) {
        for (int i = 0; i < m_inputChannelCount; ++i) {
            m_filters[i].convolution.destroy();
        }
    }

    delete[] m_inputChannels;
    delete[] m_filters;
    delete m_engineBayFilters;

    m_inputChannels = nullptr;
    m_filters = nullptr;
    m_engineBayFilters = nullptr;

    m_inputChannelCount = 0;
}

int Synthesizer::readAudioOutput(int samples, int16_t *buffer) {
    std::lock_guard<std::mutex> lock(m_lock0);

    const int newDataLength = m_audioBuffer.size();
    if (newDataLength >= samples) {
        m_audioBuffer.readAndRemove(samples, buffer);
    }
    else {
        m_audioBuffer.readAndRemove(newDataLength, buffer);
        memset(
            buffer + newDataLength,
            0,
            sizeof(int16_t) * ((size_t)samples - newDataLength));
    }

    const int samplesConsumed = std::min(samples, newDataLength);

    return samplesConsumed;
}

void Synthesizer::waitProcessed() {
    {
        std::unique_lock<std::mutex> lk(m_lock0);
        m_cv0.wait(lk, [this] { return m_processed; });
    }
}

void Synthesizer::updateInputAntialiasing() {
    if (m_inputSampleRate == m_antialiasingSampleRate) return;
    m_antialiasingSampleRate = m_inputSampleRate;

    // The original code low passed the physics signal at a fixed 1.9 kHz,
    // which made every engine sound muffled. The cutoff now follows the
    // simulation rate (just below its Nyquist limit, minus some margin for
    // the linear interpolation images), capped to keep numerical noise from
    // very high simulation rates out of the output.
    const float cutoff = clamp(0.36f * m_inputSampleRate, 150.0f, 5500.0f);
    for (int i = 0; i < m_inputChannelCount + 1; ++i) {
        for (int s = 0; s < StreamCount; ++s) {
            m_inputChannels[i].antialiasing[s].setCutoffFrequency(cutoff, m_audioSampleRate);
        }
    }
}

void Synthesizer::writeStream(InputChannel &channel, int stream, double value) {
    const bool antialiased = channel.antialiased[stream];
    if (antialiased) {
        // Average of the last two simulation steps: an exact zero at the
        // simulation's Nyquist frequency. The physics can oscillate there
        // numerically (e.g. while cranking), which would otherwise be heard
        // as a steady whistle at half the simulation frequency.
        const double raw = value;
        value = 0.5 * (raw + channel.lastRawSample[stream]);
        channel.lastRawSample[stream] = raw;
    }

    RingBuffer<float> &buffer = channel.data[stream];
    const double lastInputSample = channel.lastInputSample[stream];
    const size_t baseIndex = buffer.writeIndex();
    const double distance =
        inputDistance(m_inputWriteOffset, m_lastInputSampleOffset);
    double s =
        inputDistance((double)baseIndex, m_lastInputSampleOffset);

    for (; s <= distance; s += 1.0) {
        if (s >= m_inputBufferSize) s -= m_inputBufferSize;

        const double f = s / distance;
        const double sample = lastInputSample * (1 - f) + value * f;

        buffer.write(antialiased
            ? static_cast<float>(channel.antialiasing[stream].fast_f(sample))
            : static_cast<float>(sample));
    }

    channel.lastInputSample[stream] = value;
}

void Synthesizer::writeInput(const double *data) {
    ExhaustInput exhaust[64];
    const int n = std::min(m_inputChannelCount, 64);
    for (int i = 0; i < n; ++i) {
        exhaust[i].pressure = data[i];
    }

    writeInput(exhaust, EngineBayInput());
}

void Synthesizer::writeInput(const ExhaustInput *exhaust, const EngineBayInput &engineBay) {
    updateInputAntialiasing();

    m_inputWriteOffset += (double)m_audioSampleRate / m_inputSampleRate;
    if (m_inputWriteOffset >= (double)m_inputBufferSize) {
        m_inputWriteOffset -= (double)m_inputBufferSize;
    }

    for (int i = 0; i < m_inputChannelCount; ++i) {
        InputChannel &channel = m_inputChannels[i];
        writeStream(channel, Stream_Pressure, exhaust[i].pressure);
        writeStream(channel, Stream_Turbulence, exhaust[i].turbulence);
        writeStream(channel, Stream_TurbulenceFrequency, exhaust[i].turbulenceFrequency);
        writeStream(channel, Stream_PulseMagnitude, exhaust[i].pulseMagnitude);
        writeStream(channel, Stream_GasTemperature, exhaust[i].gasTemperature);
        writeStream(channel, Stream_OutletVelocity, exhaust[i].outletVelocity);
    }

    InputChannel &bay = m_inputChannels[m_inputChannelCount];
    writeStream(bay, Stream_Intake, engineBay.intake);
    writeStream(bay, Stream_Combustion, engineBay.combustion);
    writeStream(bay, Stream_Valvetrain, engineBay.valvetrain);
    writeStream(bay, Stream_IntakeTurbulence, engineBay.intakeTurbulence);
    writeStream(bay, Stream_Activity, engineBay.activity);
    writeStream(bay, Stream_StarterEngaged, engineBay.starterEngaged);
    writeStream(bay, Stream_StarterLoad, engineBay.starterLoad);
    writeStream(bay, Stream_StarterMotor, engineBay.starterMotorSpeed);
    writeStream(bay, Stream_StarterMesh, engineBay.starterMesh);

    m_lastInputSampleOffset = m_inputWriteOffset;
}

void Synthesizer::endInputBlock() {
    // Same lock as the audio thread waits on, or a wake-up could be lost
    std::unique_lock<std::mutex> lk(m_lock0);
    if (m_inputChannels == nullptr) return;

    for (int i = 0; i < m_inputChannelCount + 1; ++i) {
        for (int s = 0; s < m_inputChannels[i].streamCount; ++s) {
            m_inputChannels[i].data[s].removeBeginning(m_inputSamplesRead);
        }
    }

    if (m_inputChannelCount != 0) {
        m_latency = m_inputChannels[0].data[Stream_Pressure].size();
    }

    m_inputSamplesRead = 0;
    m_processed = false;

    lk.unlock();
    m_cv0.notify_one();
}

void Synthesizer::audioRenderingThread() {
    while (m_run) {
        renderAudio();
    }
}

#undef max
void Synthesizer::renderAudio() {
    std::unique_lock<std::mutex> lk0(m_lock0);

    m_cv0.wait(lk0, [this] {
        const bool inputAvailable =
            m_inputChannels[0].data[Stream_Pressure].size() > 0
            && m_audioBuffer.size() < 2000;
        return !m_run || (inputAvailable && !m_processed);
    });

    // The simulation thread fills the streams one after the other, without a
    // lock: only the samples that every stream already has are complete.
    int n = std::max(0, 2000 - (int)m_audioBuffer.size());
    for (int i = 0; i < m_inputChannelCount + 1; ++i) {
        for (int s = 0; s < m_inputChannels[i].streamCount; ++s) {
            n = std::min(n, (int)m_inputChannels[i].data[s].size());
        }
    }

    for (int i = 0; i < m_inputChannelCount + 1; ++i) {
        for (int s = 0; s < m_inputChannels[i].streamCount; ++s) {
            m_inputChannels[i].data[s].read(n, m_inputChannels[i].transferBuffer[s]);
        }
    }

    m_inputSamplesRead = n;
    m_processed = true;
    m_renderParameters = m_audioParameters;

    lk0.unlock();

    for (int i = 0; i < m_inputChannelCount; ++i) {
        m_filters[i].airNoiseLowPass.setCutoffFrequency(
            static_cast<float>(m_renderParameters.airNoiseFrequencyCutoff), m_audioSampleRate);
        m_filters[i].jitterFilter.setJitterScale(m_renderParameters.inputSampleNoise);
    }

    for (int i = 0; i < n; ++i) {
        m_audioBuffer.write(renderAudio(i));
    }

    m_cv0.notify_one();
}

double Synthesizer::getLatency() const {
    return (double)m_latency / m_audioSampleRate;
}

int Synthesizer::inputDelta(int s1, int s0) const {
    return (s1 < s0)
        ? m_inputBufferSize - s0 + s1
        : s1 - s0;
}

double Synthesizer::inputDistance(double s1, double s0) const {
    return (s1 < s0)
        ? (double)m_inputBufferSize - s0 + s1
        : s1 - s0;
}

void Synthesizer::setInputSampleRate(double sampleRate) {
    if (sampleRate != m_inputSampleRate) {
        std::lock_guard<std::mutex> lock(m_lock0);
        m_inputSampleRate = sampleRate;
    }
}

float Synthesizer::renderStarter(int inputSample, const AudioParameters &params) {
    EngineBayFilters &b = *m_engineBayFilters;
    const InputChannel &bay = m_inputChannels[m_inputChannelCount];
    const float fs = static_cast<float>(m_audioSampleRate);

    const float engaged = bay.transferBuffer[Stream_StarterEngaged][inputSample];
    const bool on = engaged > 0.5f;
    const bool wasOn = b.starterLast > 0.5f;
    b.starterLast = engaged;

    const float envelope = b.starterEnvelope.process(on ? 1.0f : 0.0f);

    // Solenoid: the plunger slams in when the key is turned (and pushes the
    // pinion into the ring gear), and springs back, more softly, on release.
    float thumpExcitation = 0.0f;
    if (on != wasOn) {
        const float strength = on ? 1.0f : 0.55f;
        thumpExcitation = 100.0f * strength;
        b.clickBurst = strength;
    }

    if (envelope < 1E-4f && b.clickBurst < 1E-4f && !on) {
        b.clickThump.process(0.0f);
        return b.clickThump.band() * StarterClickGain;
    }

    b.clickThump.process(thumpExcitation);
    const float burst = b.clickBurst * b.noise.gaussian();
    b.clickBurst *= b.clickBurstDecay;
    b.clickMetal[0].process(burst);
    b.clickMetal[1].process(burst);
    const float click =
        b.clickThump.band()
        + 1.5f * b.clickMetal[0].band()
        + 1.0f * b.clickMetal[1].band();

    const float load = audio_dsp::clamp01(bay.transferBuffer[Stream_StarterLoad][inputSample]);
    const float meshHz = std::max(0.0f, bay.transferBuffer[Stream_StarterMesh][inputSample]);
    const float motorHz = std::max(0.0f, bay.transferBuffer[Stream_StarterMotor][inputSample]);
    const float nyquist = 0.45f * fs;
    const float twoPi = 2.0f * static_cast<float>(constants::pi);

    // Gear mesh: pinion teeth against the flywheel's ring gear. The pitch
    // follows the crankshaft speed, so it dips on every compression stroke
    // ("rur-rur-rur"); uneven tooth contact makes it rattle. When the engine
    // fires and outruns the starter, the overrunning clutch lets the pinion
    // spin free: a lighter, rising whine until the key is released.
    b.meshPhase += meshHz / fs;
    b.meshPhase -= std::floor(b.meshPhase);
    const float pm = twoPi * static_cast<float>(b.meshPhase);
    //
    // The gears sit behind the starter housing and the crankcase, which let
    // little of a tooth whine above a few kHz through: an engine cranked
    // fast (a small engine at 1000 rpm and more: 2-3 kHz on the ring gear)
    // would otherwise whistle instead of whirring.
    float mesh = 0.0f;
    const float harmonics[] = { 1.0f, 0.45f, 0.25f, 0.12f };
    for (int k = 0; k < 4; ++k) {
        const float f = (k + 1) * meshHz;
        if (f >= nyquist) continue;
        const float x = f / StarterMeshCutoff;
        mesh += harmonics[k] / (1.0f + x * x) * std::sin((k + 1) * pm);
    }
    const float rattle = 1.0f + 2.0f * b.gearRattle.process(b.noise.gaussian());
    const float meshAudible = audio_dsp::clamp01(meshHz / 60.0f);

    // Gears loaded (cranking, mostly on each compression) whine; gears
    // that only turn along (the engine runs by itself and the clutch of the
    // starter slips) barely do.
    const float meshLevel = meshAudible * (0.12f + 0.88f * load);

    // Electric motor: magnetic hum (4 poles), commutator ripple and brush
    // noise. Louder when it works hard (current), quieter free running.
    b.motorPhase += motorHz / fs;
    b.motorPhase -= std::floor(b.motorPhase);
    const float pa = twoPi * static_cast<float>(b.motorPhase);
    // (through the same housing as the gears)
    auto housing = [](float f) {
        const float x = f / StarterMeshCutoff;
        return 1.0f / (1.0f + x * x);
    };
    const float hum = (4.0f * motorHz < nyquist) ? housing(4.0f * motorHz) * std::sin(4.0f * pa) : 0.0f;
    const float ripple = std::sin(24.0f * pa);
    const float commutator = (24.0f * motorHz < nyquist) ? housing(24.0f * motorHz) * ripple : 0.0f;
    b.brushNoise.process(b.noise.gaussian());
    const float brush = b.brushNoise.band() * (0.6f + 0.4f * ripple);
    const float motorAudible = audio_dsp::clamp01(motorHz / 5.0f);
    const float motorLevel = motorAudible * (0.4f + 0.6f * load);

    float y =
        envelope * (
            StarterMeshGain * meshLevel * mesh * rattle
            + StarterMotorGain * motorLevel * (0.5f * hum + 0.2f * commutator + 0.35f * brush));
    y = b.starterHousing.process(b.starterHighPass.process(y));

    return y + StarterClickGain * click;
}

void Synthesizer::renderEngineBay(
    int inputSample,
    const AudioParameters &params,
    float *intake,
    float *mechanical)
{
    EngineBayFilters &b = *m_engineBayFilters;
    const InputChannel &bay = m_inputChannels[m_inputChannelCount];

    *intake = 0.0f;
    *mechanical = 0.0f;

    if (params.intakeVolume > 0) {
        // Induction pulses radiated from the air inlet, shaped by the airbox
        const float x_in = bay.transferBuffer[Stream_Intake][inputSample];
        const float x = b.intakeHighPass.process(x_in - b.intakeDcFilter.fast_f(x_in));
        const float dx = b.intakeDerivative.f(x);

        float y = x + IntakeDerivativeMix * dx;
        y = b.intakeBody.process(y);
        y = b.intakeResonance.process(y);

        // Air rushing past the throttle plate / into the filter
        const float t =
            b.intakeTurbulenceEnvelope.process(
                std::max(0.0f, bay.transferBuffer[Stream_IntakeTurbulence][inputSample]));
        b.intakeNoiseFilter.process(b.noise.gaussian());
        y += IntakeHissGain * t * b.intakeNoiseFilter.band();

        *intake = y;
    }

    if (params.mechanicalVolume > 0) {
        // Combustion pressure rise transmitted through the block
        float c = bay.transferBuffer[Stream_Combustion][inputSample];
        c = b.combustionHighPass[0].process(c);
        c = b.combustionHighPass[1].process(c);
        const float block =
            b.blockResonance[0].process(c)
            + 0.8f * b.blockResonance[1].process(c)
            + 0.5f * b.blockResonance[2].process(c)
            + 0.25f * c;

        // Valves hitting their seats. Each impact excites the head with a
        // short burst of noise rather than a pure impulse, so every tick is
        // slightly different (a clatter instead of a ringing tone).
        const float v = std::abs(bay.transferBuffer[Stream_Valvetrain][inputSample]);
        b.valveEnvelope = std::max(v, b.valveEnvelope * b.valveDecay);
        const float excitation = 2.5f * b.valveEnvelope * b.noise.gaussian();
        const float ticks =
            b.valveResonance[0].process(excitation)
            + 0.6f * b.valveResonance[1].process(excitation);

        *mechanical = BlockGain * block + ValveTickGain * ticks;
    }
}

int16_t Synthesizer::renderAudio(int inputSample) {
    const AudioParameters &params = m_renderParameters;
    const float airNoise = params.airNoise;
    const float dF_F_mix = params.dF_F_mix;
    const float convAmount = params.convolution;
    const float fs = m_audioSampleRate;

    const bool updateFilters = (m_filterUpdateCounter++ & 7) == 0;

    float signal = 0;
    for (int i = 0; i < m_inputChannelCount; ++i) {
        ProcessingFilters &filters = m_filters[i];
        const InputChannel &channel = m_inputChannels[i];

        const float pressure = channel.transferBuffer[Stream_Pressure][inputSample];
        const float velocity = filters.outletVelocity.process(
            std::max(0.0f, channel.transferBuffer[Stream_OutletVelocity][inputSample]));

        // Sample jitter ("jitter" in the engine script) roughens the pulses
        // like turbulence would. The original applied it at full strength
        // all the time, which put a constant hiss over a quiet idle. Now it
        // follows the gas speed at the tailpipe: light at idle, full under
        // load.
        const float jitterAmount =
            JitterFloor + (1 - JitterFloor) * std::min(1.0f, velocity / JitterFullVelocity);
        const float jitteredSample = filters.jitterFilter.fast_f(pressure, jitterAmount);

        const float f_in = jitteredSample;
        const float f_dc = filters.inputDcFilter.fast_f(f_in);
        const float f = f_in - f_dc;
        const float f_p = filters.derivative.f(f_in);

        // Air noise ("noise" in the engine script). The original multiplied
        // the pressure term by zero-mean noise: at noise 1 that term was
        // pure hiss, as strong at idle as at full throttle, and it smeared
        // the tone. Now "noise" fades that term out and drives the flow
        // noise of the exhaust jet instead (below), which follows the gas
        // velocity at the tailpipe: clean at idle, rough under load.
        const float tonal = 1.0f - airNoise;
        float v_in =
            f_p * dF_F_mix
            + f * tonal * (1 - dF_F_mix);

        // Envelope of the radiated pulse: the flow noises below ride on it,
        // so they are timed with every exhaust event and sit at the same
        // relative level for every engine, whatever the pipe sizes,
        // audio_volume or simulation frequency.
        const float pulse = std::abs(f_p * dF_F_mix + f * (1 - dF_F_mix));
        filters.pulsePeak = (pulse > filters.pulsePeak)
            ? pulse
            : filters.pulsePeak + (pulse - filters.pulsePeak) * filters.pulsePeakRelease;

        // Exhaust jet noise. The gas leaving the tailpipe mixes turbulently
        // with the still air: a broadband roar centered on a Strouhal
        // frequency (f = 0.2 v / D), whose strength rises steeply with the
        // velocity (~v^2.5 in amplitude): a few m/s at idle, 100+ m/s at
        // full throttle and high rpm.
        if (airNoise > 0) {
            const float diameter = 2.0f * filters.pipe.getRadius();
            const float jetFrequency =
                clamp(JetStrouhal * velocity / diameter, JetMinFrequency, JetMaxFrequency);
            if (updateFilters) {
                filters.jetFilter.setParameters(jetFrequency, JetQ, fs);
            }

            filters.jetFilter.process(filters.noise.gaussian());
            const float normalization =
                std::sqrt(fs / (static_cast<float>(constants::pi) * JetQ * jetFrequency));
            const float level = std::min(
                JetMaxLevel, std::pow(velocity / JetReferenceVelocity, JetExponent));

            v_in += airNoise * JetGain * level * filters.pulsePeak
                * filters.airNoiseLowPass.fast_f(normalization * filters.jetFilter.band());
        }

        // Turbulent flow noise ("rasp"). The gas jet through each exhaust
        // valve is noisy; how noisy depends on its dynamic pressure, and its
        // pitch follows the gas velocity (Strouhal scaling). The physics
        // side sends the share of the pulse energy that comes from valves
        // in blowdown (depth, 0..1). The noise rides on the pulse envelope.
        if (params.exhaustRasp > 0) {
            const float turbulence = filters.turbulenceEnvelope.process(
                std::max(0.0f, channel.transferBuffer[Stream_Turbulence][inputSample]));
            const float magnitude = filters.pulseMagnitudeEnvelope.process(
                std::max(0.0f, channel.transferBuffer[Stream_PulseMagnitude][inputSample]));
            const float depth = audio_dsp::clamp01(turbulence / std::max(magnitude, 1e-30f));

            const float frequency = clamp(
                filters.turbulenceFrequency.process(
                    channel.transferBuffer[Stream_TurbulenceFrequency][inputSample]),
                RaspMinFrequency, RaspMaxFrequency);

            if (updateFilters) {
                filters.turbulenceFilter.setParameters(frequency, RaspQ, fs);
            }

            // Band limited noise normalized to unit RMS
            filters.turbulenceFilter.process(filters.noise.gaussian());
            const float normalization =
                std::sqrt(fs / (static_cast<float>(constants::pi) * RaspQ * frequency));

            v_in += params.exhaustRasp * RaspGain
                * depth * filters.pulsePeak
                * normalization * filters.turbulenceFilter.band();
        }

        // Exhaust pipe: the pulses bounce back and forth inside it, so it
        // rings at its own resonances. Their pitch follows the speed of
        // sound, i.e. the gas temperature: the note shifts up as the pipe
        // heats under load and slowly settles back when cruising/idling.
        // (Skipped when the physics simulates the pipe itself.)
        if (params.exhaustResonance > 0 && !filters.simulatedPipe) {
            if (updateFilters) {
                const float gasTemperature =
                    channel.transferBuffer[Stream_GasTemperature][inputSample];
                const float time = (gasTemperature > filters.pipeTemperature)
                    ? PipeHeatingTime
                    : PipeCoolingTime;
                filters.pipeTemperature +=
                    (1.0f - std::exp(-8.0f / (time * fs))) * (gasTemperature - filters.pipeTemperature);

                // The simulated gas does not lose heat to the pipe walls, so
                // it reaches unrealistic temperatures (2000+ K) under load.
                // Real exhaust gas sits around 400 K at idle and ~1000 K at
                // full load.
                const float excess = std::max(0.0f, filters.pipeTemperature - 300.0f);
                const float pipeGas = 300.0f + 750.0f * (1.0f - std::exp(-excess / 900.0f));
                filters.pipe.update(19.6f * std::sqrt(pipeGas));
            }

            const float feedback = std::min(0.95f, PipeFeedback * params.exhaustResonance);
            v_in = filters.pipe.process(v_in, feedback);
        }

        if (std::fpclassify(v_in) == FP_SUBNORMAL) {
            v_in = 0;
        }

        const float v =
            convAmount * filters.convolution.f(v_in)
            + (1 - convAmount) * v_in;

        signal += v;
    }

    float intake = 0.0f, mechanical = 0.0f;
    renderEngineBay(inputSample, params, &intake, &mechanical);

    if (m_rawOutput) {
        float raw = params.exhaustVolume * signal;
        if (params.intakeVolume > 0) raw += params.intakeVolume * IntakeMix * intake;
        if (params.mechanicalVolume > 0) raw += params.mechanicalVolume * MechanicalMix * mechanical;
        m_rawSamples.push_back(params.volume * m_rawAntialiasing.fast_f(raw));
    }

    // Level each layer against its own history, then mix
    m_exhaustBus.p_compression = params.levelerCompression;
    // Intake and mechanical layers are only calibrated (no compression):
    // they keep their physical dynamics, so they fade with the load instead
    // of being lifted to the exhaust's level when the exhaust goes quiet
    // (idle, overrun), where they would otherwise turn into a hiss.
    m_intakeBus.p_compression = 0.0f;
    m_mechanicalBus.p_compression = 0.0f;
    m_exhaustBus.p_target = m_intakeBus.p_target = m_mechanicalBus.p_target = params.levelerTarget;

    // The soft clip bounds the start-up transient, when a bus has no history
    // yet and its gain is still very high.
    const float busKnee = params.levelerTarget;
    const float busCeiling = 2.0f * params.levelerTarget;
    // The compressors only learn the engine's level while it is turning.
    // A stopped (or jammed) engine produces only numerical residue, which
    // must not be amplified to full scale.
    // Activity: 0 = stopped, 0.5 = starter cranking, 1 = running.
    const float activity = m_engineBayFilters->activity.process(
        m_inputChannels[m_inputChannelCount].transferBuffer[Stream_Activity][inputSample]);
    const bool active = activity > 0.25f;
    // Intake and mechanical layers have no compression, so calibrating them
    // on the starter would play the cranking at full level.
    using Learning = LevelingFilter::Learning;
    const Learning layerLearning = (activity > 0.75f)
        ? Learning::Track
        : (active ? Learning::Provisional : Learning::Hold);

    signal = params.exhaustVolume
        * audio_dsp::softClip(m_exhaustBus.process(signal, active), busKnee, busCeiling);
    if (params.intakeVolume > 0) {
        signal += params.intakeVolume * IntakeMix
            * audio_dsp::softClip(m_intakeBus.process(intake, layerLearning), busKnee, busCeiling);
    }

    if (params.mechanicalVolume > 0) {
        signal += params.mechanicalVolume * MechanicalMix
            * audio_dsp::softClip(m_mechanicalBus.process(mechanical, layerLearning), busKnee, busCeiling);
    }

    signal = m_antialiasing.fast_f(signal);

    // Final automatic gain: keeps different engines at a similar loudness
    // without flattening the difference between idle and full load.
    m_levelingFilter.p_target = params.levelerTarget;
    m_levelingFilter.p_maxLevel = params.levelerMaxGain;
    m_levelingFilter.p_minLevel = params.levelerMinGain;
    float v_leveled = m_levelingFilter.process(signal, active) * params.volume;

    // The starter has a fixed level: it must be heard (the solenoid click)
    // before the engine turns and the leveler has learnt anything.
    if (params.starterVolume > 0) {
        v_leveled += params.volume * params.starterVolume * StarterMix * params.levelerTarget
            * renderStarter(inputSample, params);
    }

    // Look-ahead peak limiter followed by a soft clipper instead of the
    // original hard clipping at the int16 limits.
    const float delayed = m_limiterDelay[m_limiterIndex];
    m_limiterDelay[m_limiterIndex] = v_leveled;
    m_limiterIndex = (m_limiterIndex + 1) % LimiterLookahead;

    const float a = std::abs(v_leveled);
    const float requiredGain = (a > LimiterThreshold) ? LimiterThreshold / a : 1.0f;
    if (requiredGain <= m_limiterHoldGain) {
        m_limiterHoldGain = requiredGain;
        m_limiterHold = LimiterLookahead;
    }
    else if (m_limiterHold > 0) {
        --m_limiterHold;
    }
    else {
        m_limiterHoldGain = requiredGain;
    }

    if (m_limiterHoldGain < m_limiterGain) {
        // Attack: reach the required gain within the look-ahead window
        m_limiterGain += (m_limiterHoldGain - m_limiterGain) * (5.0f / LimiterLookahead);
    }
    else {
        m_limiterGain += (m_limiterHoldGain - m_limiterGain) * m_limiterRelease;
    }

    const float limited = audio_dsp::softClip(
        delayed * m_limiterGain, SoftClipKnee, SoftClipCeiling);

    int r_int = std::lround(limited);
    if (r_int > INT16_MAX) {
        r_int = INT16_MAX;
    }
    else if (r_int < INT16_MIN) {
        r_int = INT16_MIN;
    }

    return static_cast<int16_t>(r_int);
}

double Synthesizer::getLevelerGain() {
    std::lock_guard<std::mutex> lock(m_lock0);
    return m_levelingFilter.getAttenuation();
}

Synthesizer::AudioParameters Synthesizer::getAudioParameters() {
    std::lock_guard<std::mutex> lock(m_lock0);
    return m_audioParameters;
}

void Synthesizer::setAudioParameters(const AudioParameters &params) {
    std::lock_guard<std::mutex> lock(m_lock0);
    m_audioParameters = params;
}
