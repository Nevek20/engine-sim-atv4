#ifndef ATG_ENGINE_SIM_AUDIO_DSP_H
#define ATG_ENGINE_SIM_AUDIO_DSP_H

// Small header-only DSP building blocks used by the synthesizer.
// Everything here is allocation free and safe to use from the audio thread.

#include "constants.h"

#include <cinttypes>
#include <cmath>
#include <vector>
#include <algorithm>

namespace audio_dsp {

    // Fast, deterministic white noise. Replaces rand(), which is slow,
    // low quality and not thread safe.
    class NoiseGenerator {
    public:
        explicit NoiseGenerator(uint32_t seed = 0x9E3779B9u) : m_state(seed ? seed : 1u) {}

        void seed(uint32_t s) { m_state = s ? s : 1u; }

        inline uint32_t nextU32() {
            uint32_t x = m_state;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            m_state = x;
            return x;
        }

        // Uniform in [-1, 1)
        inline float uniform() {
            return static_cast<float>(nextU32() >> 8) * (2.0f / 16777216.0f) - 1.0f;
        }

        // Approximately gaussian (sum of 4 uniforms), unit-ish variance
        inline float gaussian() {
            return 0.866f * (uniform() + uniform() + uniform() + uniform());
        }

    private:
        uint32_t m_state;
    };

    // One pole low pass smoother
    class OnePole {
    public:
        void setCutoff(float f_c, float sampleRate) {
            m_a = 1.0f - std::exp(-2.0f * static_cast<float>(constants::pi) * f_c / sampleRate);
        }

        void setTimeConstant(float seconds, float sampleRate) {
            m_a = (seconds <= 0) ? 1.0f : 1.0f - std::exp(-1.0f / (seconds * sampleRate));
        }

        inline float process(float x) {
            m_y += m_a * (x - m_y);
            return m_y;
        }

        inline float value() const { return m_y; }
        void reset(float v = 0.0f) { m_y = v; }

    private:
        float m_a = 1.0f;
        float m_y = 0.0f;
    };

    // Topology preserving transform state variable filter (Zavalishin).
    // Stable under fast cutoff modulation, which is needed for the
    // velocity-dependent turbulence noise.
    class StateVariableFilter {
    public:
        void setParameters(float f_c, float q, float sampleRate) {
            const float nyquistLimit = 0.49f * sampleRate;
            if (f_c > nyquistLimit) f_c = nyquistLimit;
            if (f_c < 10.0f) f_c = 10.0f;

            m_g = std::tan(static_cast<float>(constants::pi) * f_c / sampleRate);
            m_k = 1.0f / q;
            m_a1 = 1.0f / (1.0f + m_g * (m_g + m_k));
        }

        inline void process(float x) {
            const float v3 = x - m_ic2;
            const float v1 = m_a1 * (m_ic1 + m_g * v3);
            const float v2 = m_ic2 + m_g * v1;
            m_ic1 = 2.0f * v1 - m_ic1;
            m_ic2 = 2.0f * v2 - m_ic2;

            m_low = v2;
            m_band = v1;
            m_high = x - m_k * v1 - v2;
        }

        inline float low() const { return m_low; }
        inline float band() const { return m_band; }
        inline float high() const { return m_high; }

        void reset() { m_ic1 = m_ic2 = m_low = m_band = m_high = 0.0f; }

    private:
        float m_g = 0.0f;
        float m_k = 1.0f;
        float m_a1 = 1.0f;
        float m_ic1 = 0.0f;
        float m_ic2 = 0.0f;
        float m_low = 0.0f;
        float m_band = 0.0f;
        float m_high = 0.0f;
    };

    // Second order section (RBJ cookbook)
    class Biquad {
    public:
        void setLowPass(float f_c, float q, float sampleRate) {
            const float w0 = 2.0f * static_cast<float>(constants::pi) * clampFreq(f_c, sampleRate) / sampleRate;
            const float cw = std::cos(w0), alpha = std::sin(w0) / (2.0f * q);
            set((1 - cw) / 2, 1 - cw, (1 - cw) / 2, 1 + alpha, -2 * cw, 1 - alpha);
        }

        void setHighPass(float f_c, float q, float sampleRate) {
            const float w0 = 2.0f * static_cast<float>(constants::pi) * clampFreq(f_c, sampleRate) / sampleRate;
            const float cw = std::cos(w0), alpha = std::sin(w0) / (2.0f * q);
            set((1 + cw) / 2, -(1 + cw), (1 + cw) / 2, 1 + alpha, -2 * cw, 1 - alpha);
        }

        // Constant 0 dB peak gain band pass
        void setBandPass(float f_c, float q, float sampleRate) {
            const float w0 = 2.0f * static_cast<float>(constants::pi) * clampFreq(f_c, sampleRate) / sampleRate;
            const float cw = std::cos(w0), alpha = std::sin(w0) / (2.0f * q);
            set(alpha, 0, -alpha, 1 + alpha, -2 * cw, 1 - alpha);
        }

        void setPeak(float f_c, float q, float gainDb, float sampleRate) {
            const float A = std::pow(10.0f, gainDb / 40.0f);
            const float w0 = 2.0f * static_cast<float>(constants::pi) * clampFreq(f_c, sampleRate) / sampleRate;
            const float cw = std::cos(w0), alpha = std::sin(w0) / (2.0f * q);
            set(1 + alpha * A, -2 * cw, 1 - alpha * A, 1 + alpha / A, -2 * cw, 1 - alpha / A);
        }

        inline float process(float x) {
            const float y = m_b0 * x + m_z1;
            m_z1 = m_b1 * x - m_a1 * y + m_z2;
            m_z2 = m_b2 * x - m_a2 * y;
            return y;
        }

        void reset() { m_z1 = m_z2 = 0.0f; }

    private:
        static float clampFreq(float f, float sampleRate) {
            const float hi = 0.49f * sampleRate;
            return (f < 1.0f) ? 1.0f : (f > hi) ? hi : f;
        }

        void set(float b0, float b1, float b2, float a0, float a1, float a2) {
            m_b0 = b0 / a0; m_b1 = b1 / a0; m_b2 = b2 / a0;
            m_a1 = a1 / a0; m_a2 = a2 / a0;
        }

        float m_b0 = 1, m_b1 = 0, m_b2 = 0, m_a1 = 0, m_a2 = 0;
        float m_z1 = 0, m_z2 = 0;
    };

    // Smooth saturation: linear below the knee, asymptotically approaches
    // +-ceiling above it. Avoids the harsh hard clipping of the original
    // int16 conversion.
    inline float softClip(float x, float knee, float ceiling) {
        const float a = std::abs(x);
        if (a <= knee) return x;

        const float range = ceiling - knee;
        const float y = knee + range * std::tanh((a - knee) / range);
        return (x < 0) ? -y : y;
    }

    inline float clamp01(float x) {
        return (x < 0.0f) ? 0.0f : (x > 1.0f) ? 1.0f : x;
    }

    // Exhaust pipe as an acoustic tube (digital waveguide).
    //
    // The original simulation only delays the exhaust pulse by the pipe
    // length; nothing travels back. In a real pipe each pulse reflects at
    // the open end (inverted), travels back to the engine, reflects again
    // and so on: the pipe rings at its quarter-wave resonances
    // (c / 4L, 3c / 4L, ...), which depend on its length and on the speed
    // of sound, i.e. on the gas temperature. The open end reflects the low
    // frequencies well but lets the highs radiate out (ka ~ 1, k = 2 pi f / c,
    // a = pipe radius), so the echoes lose their treble on every round trip.
    //
    //   a[n] = x[n] - g * LP( a[n - D] ),  D = 2 L / c
    //
    // x: pressure wave entering the pipe, a: wave reaching the open end.
    // Buffers are allocated in initialize(), never on the audio thread.
    class ExhaustPipe {
    public:
        void initialize(float sampleRate, float maxDelaySeconds = 0.1f) {
            m_sampleRate = sampleRate;
            int size = 4;
            while (size < static_cast<int>(maxDelaySeconds * sampleRate) + 4) size <<= 1;
            m_buffer.assign(size, 0.0f);
            m_mask = size - 1;
            m_write = 0;
            m_lowPass = 0.0f;
            m_delay = -1.0f;
        }

        void setGeometry(float length, float radius) {
            m_length = (length > 0.05f) ? length : 0.05f;
            m_radius = (radius > 0.005f) ? radius : 0.005f;
        }

        // Call at a reduced rate (e.g. every 32 samples) with the current
        // speed of sound [m/s]. The delay glides to the new value.
        void update(float speedOfSound) {
            const float maxDelay = static_cast<float>(m_mask) - 4.0f;
            float delay = 2.0f * m_length * m_sampleRate / speedOfSound;
            delay = (delay < 3.0f) ? 3.0f : (delay > maxDelay) ? maxDelay : delay;
            m_targetDelay = delay;
            if (m_delay < 0.0f) m_delay = delay;

            // Open end: reflection falls off above ka ~ 1
            const float f_c = speedOfSound / (2.0f * static_cast<float>(constants::pi) * m_radius);
            const float nyquist = 0.45f * m_sampleRate;
            m_lowPassCoefficient =
                1.0f - std::exp(-2.0f * static_cast<float>(constants::pi) * ((f_c < nyquist) ? f_c : nyquist) / m_sampleRate);
        }

        inline float process(float x, float feedback) {
            if (m_buffer.empty() || m_delay < 0.0f) return x;

            // Slow glide: pitch changes with temperature without zipper noise
            m_delay += 0.0005f * (m_targetDelay - m_delay);

            const float echo = read(m_delay);
            m_lowPass += m_lowPassCoefficient * (echo - m_lowPass);

            float a = x - feedback * m_lowPass;
            if (std::fpclassify(a) == FP_SUBNORMAL) a = 0.0f;

            m_buffer[m_write] = a;
            m_write = (m_write + 1) & m_mask;
            return a;
        }

        void reset() {
            std::fill(m_buffer.begin(), m_buffer.end(), 0.0f);
            m_lowPass = 0.0f;
        }

        float getRadius() const { return m_radius; }
        float getDelaySeconds() const { return (m_delay > 0) ? m_delay / m_sampleRate : 0.0f; }

    private:
        // 4-point Hermite interpolation: keeps the echoes bright when the
        // delay is fractional and moving.
        inline float read(float delay) const {
            const float position = static_cast<float>(m_write) - delay;
            const float floorPosition = std::floor(position);
            const float t = position - floorPosition;
            const int i = static_cast<int>(floorPosition);

            const float y0 = m_buffer[(i - 1) & m_mask];
            const float y1 = m_buffer[i & m_mask];
            const float y2 = m_buffer[(i + 1) & m_mask];
            const float y3 = m_buffer[(i + 2) & m_mask];

            const float c1 = 0.5f * (y2 - y0);
            const float c2 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
            const float c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);
            return ((c3 * t + c2) * t + c1) * t + y1;
        }

        std::vector<float> m_buffer;
        int m_mask = 0;
        int m_write = 0;
        float m_sampleRate = 44100.0f;
        float m_length = 1.0f;
        float m_radius = 0.025f;
        float m_delay = -1.0f;
        float m_targetDelay = 0.0f;
        float m_lowPass = 0.0f;
        float m_lowPassCoefficient = 1.0f;
    };

    // Delay line with a fractional, time-varying delay (4-point Hermite).
    // Read before pushing the current sample: read(d) returns the sample
    // pushed d steps ago. The delay must be at least 3 samples.
    class DelayLine {
    public:
        void initialize(int maxDelaySamples) {
            int size = 8;
            while (size < maxDelaySamples + 8) size <<= 1;
            m_buffer.assign(size, 0.0f);
            m_mask = size - 1;
            m_write = 0;
        }

        float getMaxDelay() const { return static_cast<float>(m_mask) - 4.0f; }

        inline float read(float delay) const {
            if (m_buffer.empty()) return 0.0f;
            const float maxDelay = getMaxDelay();
            delay = (delay < 3.0f) ? 3.0f : (delay > maxDelay) ? maxDelay : delay;

            const float position = static_cast<float>(m_write) - delay;
            const float floorPosition = std::floor(position);
            const float t = position - floorPosition;
            const int i = static_cast<int>(floorPosition);

            const float y0 = m_buffer[(i - 1) & m_mask];
            const float y1 = m_buffer[i & m_mask];
            const float y2 = m_buffer[(i + 1) & m_mask];
            const float y3 = m_buffer[(i + 2) & m_mask];

            const float c1 = 0.5f * (y2 - y0);
            const float c2 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
            const float c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);
            return ((c3 * t + c2) * t + c1) * t + y1;
        }

        inline void push(float x) {
            if (m_buffer.empty()) return;
            if (std::fpclassify(x) == FP_SUBNORMAL) x = 0.0f;
            m_buffer[m_write & m_mask] = x;
            m_write = (m_write + 1) & m_mask;
        }

        void reset() {
            std::fill(m_buffer.begin(), m_buffer.end(), 0.0f);
        }

    private:
        std::vector<float> m_buffer;
        int m_mask = 0;
        int m_write = 0;
    };

} /* namespace audio_dsp */

#endif /* ATG_ENGINE_SIM_AUDIO_DSP_H */
