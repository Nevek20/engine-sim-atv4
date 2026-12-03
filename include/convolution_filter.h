#ifndef ATG_ENGINE_SIM_CONVOLUTION_FILTER_H
#define ATG_ENGINE_SIM_CONVOLUTION_FILTER_H

#include "filter.h"

#include <vector>

// Zero-latency convolution with a long impulse response.
//
// The first BlockSize taps are convolved directly, sample by sample. The rest
// of the impulse response is split into BlockSize-long partitions that are
// convolved in the frequency domain (uniformly partitioned overlap-save).
// Because the tail starts BlockSize samples late, its output for the next
// block only needs input that has already arrived, so there is no added
// latency. The result is the same as the direct convolution (to float
// rounding) at a fraction of the cost: ~10x cheaper for a 10000-tap response.
class ConvolutionFilter : public Filter {
    public:
        static constexpr int BlockSize = 128;
        static constexpr int FftSize = 2 * BlockSize;
        static constexpr int BinCount = BlockSize + 1;

    public:
        ConvolutionFilter();
        virtual ~ConvolutionFilter();

        void initialize(int samples);
        virtual float f(float sample) override;
        virtual void destroy();

        int getSampleCount() const { return m_sampleCount; }

        // Write the impulse response here after initialize(); it is
        // transformed on the first call to f().
        float *getImpulseResponse() { return m_impulseResponse; }

    protected:
        void prepare();
        void processBlock();

        static void fft(float *re, float *im, bool inverse);

        float *m_impulseResponse;
        int m_sampleCount;
        bool m_prepared;

        // Direct part (taps 0 .. BlockSize-1)
        float m_history[2 * BlockSize];
        int m_historyOffset;

        // Partitioned part (taps BlockSize .. end)
        int m_partitions;
        std::vector<float> m_partitionRe, m_partitionIm;  // H_p, BinCount each
        std::vector<float> m_spectrumRe, m_spectrumIm;    // FDL of input spectra
        int m_spectrumHead;

        float m_inputBlock[FftSize];   // previous block | current block
        float m_tailOutput[BlockSize]; // tail contribution for the current block
        int m_blockPosition;
};

#endif /* ATG_ENGINE_SIM_CONVOLUTION_FILTER_H */
