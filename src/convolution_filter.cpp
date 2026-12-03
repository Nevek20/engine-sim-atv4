#include "../include/convolution_filter.h"

#include <assert.h>
#include <string.h>

#include <cmath>

ConvolutionFilter::ConvolutionFilter() {
    m_impulseResponse = nullptr;
    m_sampleCount = 0;
    m_prepared = false;

    m_historyOffset = 0;
    m_partitions = 0;
    m_spectrumHead = 0;
    m_blockPosition = 0;

    memset(m_history, 0, sizeof(m_history));
    memset(m_inputBlock, 0, sizeof(m_inputBlock));
    memset(m_tailOutput, 0, sizeof(m_tailOutput));
}

ConvolutionFilter::~ConvolutionFilter() {
    assert(m_impulseResponse == nullptr);
}

void ConvolutionFilter::initialize(int samples) {
    m_sampleCount = samples;
    m_impulseResponse = new float[samples > 0 ? samples : 1];
    memset(m_impulseResponse, 0, sizeof(float) * (samples > 0 ? samples : 1));

    m_prepared = false;
}

void ConvolutionFilter::destroy() {
    delete[] m_impulseResponse;
    m_impulseResponse = nullptr;

    m_partitionRe.clear(); m_partitionIm.clear();
    m_spectrumRe.clear(); m_spectrumIm.clear();
    m_prepared = false;
}

void ConvolutionFilter::prepare() {
    m_historyOffset = 0;
    m_spectrumHead = 0;
    m_blockPosition = 0;
    memset(m_history, 0, sizeof(m_history));
    memset(m_inputBlock, 0, sizeof(m_inputBlock));
    memset(m_tailOutput, 0, sizeof(m_tailOutput));

    const int tail = m_sampleCount - BlockSize;
    m_partitions = (tail > 0) ? (tail + BlockSize - 1) / BlockSize : 0;

    m_partitionRe.assign((size_t)m_partitions * BinCount, 0.0f);
    m_partitionIm.assign((size_t)m_partitions * BinCount, 0.0f);
    m_spectrumRe.assign((size_t)m_partitions * BinCount, 0.0f);
    m_spectrumIm.assign((size_t)m_partitions * BinCount, 0.0f);

    float re[FftSize], im[FftSize];
    for (int p = 0; p < m_partitions; ++p) {
        for (int i = 0; i < FftSize; ++i) {
            const int tap = BlockSize + p * BlockSize + i;
            re[i] = (i < BlockSize && tap < m_sampleCount) ? m_impulseResponse[tap] : 0.0f;
            im[i] = 0.0f;
        }

        fft(re, im, false);

        for (int k = 0; k < BinCount; ++k) {
            m_partitionRe[(size_t)p * BinCount + k] = re[k];
            m_partitionIm[(size_t)p * BinCount + k] = im[k];
        }
    }

    m_prepared = true;
}

float ConvolutionFilter::f(float sample) {
    // No impulse response loaded: pass the signal through
    if (m_sampleCount <= 0 || m_impulseResponse == nullptr) {
        return sample;
    }

    if (!m_prepared) prepare();

    // Direct part: the history is written twice so the most recent BlockSize
    // samples are always contiguous.
    m_historyOffset = (m_historyOffset == 0) ? BlockSize - 1 : m_historyOffset - 1;
    m_history[m_historyOffset] = sample;
    m_history[m_historyOffset + BlockSize] = sample;

    const int headTaps = (m_sampleCount < BlockSize) ? m_sampleCount : BlockSize;
    const float *x = m_history + m_historyOffset;
    float result = 0.0f;
    for (int i = 0; i < headTaps; ++i) {
        result += m_impulseResponse[i] * x[i];
    }

    if (m_partitions > 0) {
        result += m_tailOutput[m_blockPosition];
        m_inputBlock[BlockSize + m_blockPosition] = sample;

        if (++m_blockPosition == BlockSize) {
            m_blockPosition = 0;
            processBlock();
        }
    }

    return result;
}

void ConvolutionFilter::processBlock() {
    float re[FftSize], im[FftSize];
    for (int i = 0; i < FftSize; ++i) {
        re[i] = m_inputBlock[i];
        im[i] = 0.0f;
    }

    fft(re, im, false);

    // Newest input spectrum goes in front of the frequency-domain delay line
    m_spectrumHead = (m_spectrumHead == 0) ? m_partitions - 1 : m_spectrumHead - 1;
    float *xr = &m_spectrumRe[(size_t)m_spectrumHead * BinCount];
    float *xi = &m_spectrumIm[(size_t)m_spectrumHead * BinCount];
    for (int k = 0; k < BinCount; ++k) {
        xr[k] = re[k];
        xi[k] = im[k];
    }

    float yr[BinCount] = { 0 }, yi[BinCount] = { 0 };
    for (int p = 0; p < m_partitions; ++p) {
        const int slot = (m_spectrumHead + p) % m_partitions;
        const float *hr = &m_partitionRe[(size_t)p * BinCount];
        const float *hi = &m_partitionIm[(size_t)p * BinCount];
        const float *sr = &m_spectrumRe[(size_t)slot * BinCount];
        const float *si = &m_spectrumIm[(size_t)slot * BinCount];
        for (int k = 0; k < BinCount; ++k) {
            yr[k] += hr[k] * sr[k] - hi[k] * si[k];
            yi[k] += hr[k] * si[k] + hi[k] * sr[k];
        }
    }

    // Real signal: rebuild the upper half from the conjugate-symmetric lower half
    for (int k = 0; k < BinCount; ++k) {
        re[k] = yr[k];
        im[k] = yi[k];
    }
    for (int k = BinCount; k < FftSize; ++k) {
        re[k] = yr[FftSize - k];
        im[k] = -yi[FftSize - k];
    }

    fft(re, im, true);

    // Overlap-save: the second half is the valid part. It is the tail's
    // contribution to the next block (the tail starts BlockSize taps late).
    for (int i = 0; i < BlockSize; ++i) {
        m_tailOutput[i] = re[BlockSize + i];
    }

    memmove(m_inputBlock, m_inputBlock + BlockSize, sizeof(float) * BlockSize);
}

void ConvolutionFilter::fft(float *re, float *im, bool inverse) {
    struct Tables {
        int bitReverse[FftSize];
        float cosTable[FftSize / 2];
        float sinTable[FftSize / 2];

        Tables() {
            int bits = 0;
            while ((1 << bits) < FftSize) ++bits;
            for (int i = 0; i < FftSize; ++i) {
                int r = 0;
                for (int b = 0; b < bits; ++b) {
                    if (i & (1 << b)) r |= 1 << (bits - 1 - b);
                }
                bitReverse[i] = r;
            }

            const double pi = 3.14159265358979323846;
            for (int i = 0; i < FftSize / 2; ++i) {
                cosTable[i] = (float)std::cos(2 * pi * i / FftSize);
                sinTable[i] = (float)std::sin(2 * pi * i / FftSize);
            }
        }
    };
    static const Tables tables;

    for (int i = 0; i < FftSize; ++i) {
        const int j = tables.bitReverse[i];
        if (j > i) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }

    const float sign = inverse ? 1.0f : -1.0f;
    for (int size = 2; size <= FftSize; size *= 2) {
        const int half = size / 2;
        const int step = FftSize / size;
        for (int start = 0; start < FftSize; start += size) {
            for (int k = 0; k < half; ++k) {
                const float wr = tables.cosTable[k * step];
                const float wi = sign * tables.sinTable[k * step];
                const int a = start + k, b = a + half;
                const float tr = wr * re[b] - wi * im[b];
                const float ti = wr * im[b] + wi * re[b];
                re[b] = re[a] - tr; im[b] = im[a] - ti;
                re[a] += tr; im[a] += ti;
            }
        }
    }

    if (inverse) {
        const float scale = 1.0f / FftSize;
        for (int i = 0; i < FftSize; ++i) {
            re[i] *= scale;
            im[i] *= scale;
        }
    }
}
