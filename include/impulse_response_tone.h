#ifndef ATG_ENGINE_SIM_IMPULSE_RESPONSE_TONE_H
#define ATG_ENGINE_SIM_IMPULSE_RESPONSE_TONE_H

// Evens out the broad tone of an exhaust impulse response.
//
// The impulse responses in the sound library are recordings of real
// exhausts: their low end is cut (-15 to -25 dB at 50 Hz) and they have a
// wide hump between 150 and 400 Hz. The simulation now produces the pipe
// resonances itself (header and tailpipe waveguides), so that hump was
// counted twice and the low end was lost: a boxy, "mid-heavy" idle instead
// of a deep thump.
//
// This evens out the broad tone (smoothed over 2/3 of an octave) between
// 40 Hz and 1.5 kHz and keeps the fine structure: echoes, texture and decay.
// Humps are cut and the lost low end comes back, but above 200 Hz dips are
// barely lifted, so a muffled exhaust stays muffled. Above 1.5 kHz the
// response keeps its own slope. The correction is minimum phase, so it adds
// no pre-echo or latency. Runs once, when an engine loads.

#include "constants.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <vector>

namespace impulse_response_tone {

    constexpr double LowFrequency = 40.0;       // [Hz]
    constexpr double HighFrequency = 1500.0;    // [Hz]
    constexpr double SmoothingOctaves = 0.67;
    constexpr double MaxCut = 12.0;             // [dB]
    constexpr double MaxLowBoost = 15.0;        // [dB] up to 100 Hz
    constexpr double MaxBoost = 3.0;            // [dB] from 200 Hz up
    constexpr int ExtraSamples = 1024;          // room for the correction's tail
    constexpr int FadeSamples = 256;

    inline void fft(std::vector<std::complex<double>> &a, bool inverse) {
        const size_t n = a.size();
        for (size_t i = 1, j = 0; i < n; ++i) {
            size_t bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap(a[i], a[j]);
        }

        for (size_t length = 2; length <= n; length <<= 1) {
            const double angle = (inverse ? 2.0 : -2.0) * constants::pi / static_cast<double>(length);
            for (size_t k = 0; k < length / 2; ++k) {
                const std::complex<double> w(std::cos(angle * k), std::sin(angle * k));
                for (size_t i = 0; i < n; i += length) {
                    const std::complex<double> u = a[i + k];
                    const std::complex<double> v = a[i + k + length / 2] * w;
                    a[i + k] = u + v;
                    a[i + k + length / 2] = u - v;
                }
            }
        }

        if (inverse) {
            for (std::complex<double> &x : a) x /= static_cast<double>(n);
        }
    }

    inline std::vector<float> flatten(const std::vector<float> &response, double sampleRate) {
        if (response.size() < 16 || sampleRate <= 0) return response;

        size_t n = 1;
        while (n < 2 * response.size() + 4096) n <<= 1;
        const size_t bins = n / 2 + 1;
        const double df = sampleRate / static_cast<double>(n);

        std::vector<std::complex<double>> spectrum(n);
        for (size_t i = 0; i < response.size(); ++i) spectrum[i] = response[i];
        fft(spectrum, false);

        // Power spectrum smoothed over SmoothingOctaves (prefix sums)
        std::vector<double> cumulative(bins + 1, 0.0);
        for (size_t k = 0; k < bins; ++k) {
            cumulative[k + 1] = cumulative[k] + std::norm(spectrum[k]);
        }

        const double halfWidth = std::pow(2.0, SmoothingOctaves / 2);
        auto smoothed = [&](double f) {
            size_t b = static_cast<size_t>(std::ceil(f * halfWidth / df));
            b = std::min(b, bins);
            size_t a = static_cast<size_t>(f / halfWidth / df);
            a = std::min(a, b - 1);
            return std::max((cumulative[b] - cumulative[a]) / (b - a), 1e-30);
        };

        double reference = 0.0;
        int count = 0;
        for (size_t k = 0; k < bins; ++k) {
            const double f = k * df;
            if (f >= LowFrequency && f <= HighFrequency) {
                reference += smoothed(f);
                ++count;
            }
        }
        if (count == 0) return response;
        reference /= count;

        auto maxBoost = [](double f) {
            if (f <= 100.0) return MaxLowBoost;
            if (f >= 200.0) return MaxBoost;
            const double t = std::log2(f / 100.0);
            return (1 - t) * MaxLowBoost + t * MaxBoost;
        };

        // Correction in dB. Below LowFrequency it fades to 0 dB an octave
        // lower; over the top octave it blends into the average correction of
        // that octave, which is then kept above HighFrequency.
        std::vector<double> gain(bins, 0.0);
        double edge = 0.0;
        int edgeCount = 0;
        for (size_t k = 0; k < bins; ++k) {
            const double f = k * df;
            if (f >= LowFrequency && f <= HighFrequency) {
                gain[k] = std::clamp(
                    10.0 * std::log10(reference / smoothed(f)), -MaxCut, maxBoost(f));
                if (f >= HighFrequency / 2) {
                    edge += gain[k];
                    ++edgeCount;
                }
            }
        }
        edge = (edgeCount > 0) ? edge / edgeCount : 0.0;

        const double low = std::clamp(
            10.0 * std::log10(reference / smoothed(LowFrequency)), -MaxCut, MaxLowBoost);
        for (size_t k = 0; k < bins; ++k) {
            const double f = k * df;
            if (f > HighFrequency) {
                gain[k] = edge;
            }
            else if (f >= HighFrequency / 2) {
                const double t = std::log2(f / (HighFrequency / 2));
                gain[k] = (1 - t) * gain[k] + t * edge;
            }
            else if (f < LowFrequency) {
                const double t = (f > LowFrequency / 2) ? std::log2(f / (LowFrequency / 2)) : 0.0;
                gain[k] = low * t;
            }
        }

        // Minimum phase version of the correction (folded real cepstrum)
        std::vector<std::complex<double>> cepstrum(n);
        const double toNeper = std::log(10.0) / 20.0;
        for (size_t k = 0; k < bins; ++k) {
            cepstrum[k] = gain[k] * toNeper;
            if (k > 0 && k < n - k) cepstrum[n - k] = cepstrum[k];
        }
        fft(cepstrum, true);
        for (size_t i = 1; i < n / 2; ++i) cepstrum[i] = 2.0 * cepstrum[i].real();
        cepstrum[0] = cepstrum[0].real();
        cepstrum[n / 2] = cepstrum[n / 2].real();
        for (size_t i = n / 2 + 1; i < n; ++i) cepstrum[i] = 0.0;
        fft(cepstrum, false);

        for (size_t k = 0; k < n; ++k) spectrum[k] *= std::exp(cepstrum[k]);
        fft(spectrum, true);

        // Same energy as the original
        const size_t length = std::min(n, response.size() + ExtraSamples);
        std::vector<float> result(length);
        double energyIn = 0.0, energyOut = 0.0;
        for (float x : response) energyIn += static_cast<double>(x) * x;
        for (size_t i = 0; i < length; ++i) {
            double x = spectrum[i].real();
            if (i + FadeSamples >= length) {
                x *= static_cast<double>(length - i) / FadeSamples;
            }
            result[i] = static_cast<float>(x);
            energyOut += x * x;
        }

        if (energyOut > 0) {
            const float scale = static_cast<float>(std::sqrt(energyIn / energyOut));
            for (float &x : result) x *= scale;
        }

        return result;
    }

} /* namespace impulse_response_tone */

#endif /* ATG_ENGINE_SIM_IMPULSE_RESPONSE_TONE_H */
