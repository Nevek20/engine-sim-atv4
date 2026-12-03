#include "../include/leveling_filter.h"

#include <cmath>

LevelingFilter::LevelingFilter() {
    m_peak = 0.0f;
    m_longTermPeak = 0.0f;
    m_attenuation = 1.0f;
    p_target = 30000.0f;
    p_minLevel = 0.0f;
    p_maxLevel = 1.0f;
    p_compression = 0.75f;

    m_maxRiseFactor = 0.0f;
    m_maxRatio = 0.0f;
    m_floorRatio = 0.0f;
    m_maxLongTermPeak = 0.0f;
    m_holdSeconds = 0.0f;
    m_releaseSeconds = 0.35f;
    m_holdSamples = 0;
    m_holdCounter = 0;
    setSampleRate(44100.0f);
}

LevelingFilter::~LevelingFilter() {
    /* void */
}

void LevelingFilter::setMaxGainRise(float dbPerSecond) {
    m_maxRiseFactor = (dbPerSecond > 0)
        ? std::pow(10.0f, dbPerSecond / (20.0f * m_sampleRate))
        : 0.0f;
}

void LevelingFilter::setLimits(float maxLiftRange, float floorRange) {
    m_maxRatio = (maxLiftRange > 0) ? std::pow(10.0f, maxLiftRange / 20.0f) : 0.0f;
    m_floorRatio = (floorRange > 0) ? std::pow(10.0f, -floorRange / 20.0f) : 0.0f;
}

void LevelingFilter::setPeakTiming(float holdSeconds, float releaseSeconds) {
    m_holdSeconds = holdSeconds;
    m_releaseSeconds = releaseSeconds;
    setSampleRate(m_sampleRate);
}

void LevelingFilter::setSampleRate(float sampleRate) {
    m_sampleRate = sampleRate;

    auto coefficient = [sampleRate](float seconds) {
        return 1.0f - std::exp(-1.0f / (seconds * sampleRate));
    };

    m_attack = coefficient(0.005f);
    m_release = coefficient(m_releaseSeconds);
    m_holdSamples = static_cast<int>(m_holdSeconds * sampleRate);
    m_longTermRelease = coefficient(20.0f);
    m_gainSmoothing = coefficient(0.03f);
    m_gainAttack = coefficient(0.001f);
    m_maxLongTermRelease = coefficient(300.0f);
}

float LevelingFilter::process(float sample, Learning learning) {
    const float a = std::abs(sample);

    if (a > m_peak) {
        m_peak += m_attack * (a - m_peak);
        m_holdCounter = m_holdSamples;
    }
    else if (m_holdCounter > 0) {
        --m_holdCounter;
    }
    else {
        m_peak += m_release * (a - m_peak);
    }
    if (learning == Learning::Provisional && m_maxLongTermPeak <= 0.0f) {
        // Never calibrated on a running engine: rough estimate only. It does
        // not touch m_maxLongTermPeak, so it is replaced as soon as the
        // engine runs and gets louder than the estimate.
        const float estimate = ProvisionalHeadroom * a;
        if (estimate > m_longTermPeak) {
            m_longTermPeak += m_attack * (estimate - m_longTermPeak);
        }
    }
    else if (learning == Learning::Track) {
        m_longTermPeak += ((a > m_longTermPeak) ? m_attack : m_longTermRelease) * (a - m_longTermPeak);

        m_maxLongTermPeak = (m_longTermPeak > m_maxLongTermPeak)
            ? m_longTermPeak
            : m_maxLongTermPeak + m_maxLongTermRelease * (m_longTermPeak - m_maxLongTermPeak);
        if (m_floorRatio > 0.0f && m_longTermPeak < m_floorRatio * m_maxLongTermPeak) {
            m_longTermPeak = m_floorRatio * m_maxLongTermPeak;
        }
    }

    if (m_peak <= 0.0f || m_longTermPeak <= 0.0f) return 0.0f;

    const float compression =
        (p_compression < 0.0f) ? 0.0f : (p_compression > 1.0f) ? 1.0f : p_compression;
    float ratio = m_longTermPeak / m_peak;
    if (m_maxRatio > 0.0f && ratio > m_maxRatio) ratio = m_maxRatio;

    float attenuation =
        (p_target / m_longTermPeak) * std::pow(ratio, compression);
    if (attenuation < p_minLevel) attenuation = p_minLevel;
    else if (attenuation > p_maxLevel) attenuation = p_maxLevel;

    const float previous = m_attenuation;
    m_attenuation += ((attenuation < m_attenuation) ? m_gainAttack : m_gainSmoothing)
        * (attenuation - m_attenuation);

    if (m_maxRiseFactor > 0.0f && m_attenuation > previous * m_maxRiseFactor) {
        m_attenuation = previous * m_maxRiseFactor;
    }

    return sample * m_attenuation;
}
