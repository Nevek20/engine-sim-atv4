#ifndef ATG_ENGINE_SIM_LEVELING_FILTER_H
#define ATG_ENGINE_SIM_LEVELING_FILTER_H

#include "filter.h"

#include "function.h"

// Automatic gain control.
//
// The original implementation tracked the signal peak with a ~23 ms decay,
// which re-normalized the output inside every engine cycle: idle and full
// throttle ended up equally loud and the gain "pumped" between combustion
// pulses. This version is a gentle compressor:
//  - a long term peak (~20 s memory) calibrates the absolute level, so that
//    the loudest recent sound lands on p_target;
//  - quieter passages are only partially lifted: with p_compression = 0.75 a
//    signal 40 dB below the loudest one comes out 10 dB below it.
// p_compression = 1 reproduces the old "everything equally loud" behavior,
// p_compression = 0 keeps the raw dynamics of the simulation.
class LevelingFilter : public Filter {
    public:
        LevelingFilter();
        virtual ~LevelingFilter();

        void setSampleRate(float sampleRate);

        enum class Learning {
            Hold,        // keep the current calibration (engine stopped)
            Track,       // calibrate on this signal (engine running)
            Provisional  // starter turning the engine: until the engine has
                         // run once, assume it will be ProvisionalHeadroom
                         // louder than this, so cranking is not played at
                         // full level; afterwards, keep the calibration
        };

        static constexpr float ProvisionalHeadroom = 10.0f; // +20 dB

        virtual float f(float sample) { return process(sample, Learning::Track); }

        // track = false: keep the current level calibration (used while the
        // engine is stopped, so silence/numerical residue is not amplified)
        float process(float sample, bool track) {
            return process(sample, track ? Learning::Track : Learning::Hold);
        }

        float process(float sample, Learning learning);

        float getAttenuation() const { return m_attenuation; }

        // maxLiftRange [dB]: signals further than this below the long term
        //   peak are not lifted any further (they fade out naturally).
        // floorRange [dB]: the long term peak never decays more than this
        //   below the loudest level heard recently, so a long idle does not
        //   slowly become as loud as full throttle. 0 disables either limit.
        void setLimits(float maxLiftRange, float floorRange);

        // Peak detector timing. After a peak, the level is held for
        // holdSeconds (longer than one firing interval, so the gain does
        // not ripple inside an engine cycle) and then released with the
        // given time constant.
        void setPeakTiming(float holdSeconds, float releaseSeconds);

    protected:
        float m_peak;
        float m_longTermPeak;
        float m_attenuation;

        float m_attack;
        float m_release;
        float m_longTermRelease;
        float m_gainSmoothing;
        float m_gainAttack;
        float m_sampleRate;
        float m_maxRiseFactor;
        float m_maxRatio;
        float m_floorRatio;
        float m_maxLongTermPeak;
        float m_maxLongTermRelease;
        float m_holdSeconds;
        float m_releaseSeconds;
        int m_holdSamples;
        int m_holdCounter;

    public:
        float p_maxLevel;
        float p_minLevel;
        float p_target;
        float p_compression;

        // Fastest allowed gain increase [dB/s]. Mostly relevant right after
        // start-up, when there is no history yet: the sound fades in
        // instead of bursting out at full gain. 0 = unlimited.
        void setMaxGainRise(float dbPerSecond);
};

#endif /* ATG_ENGINE_SIM_LEVELING_FILTER_H */
