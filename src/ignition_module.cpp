#include "../include/ignition_module.h"

#include "../include/utilities.h"
#include "../include/constants.h"
#include "../include/units.h"

#include <cmath>

IgnitionModule::IgnitionModule() {
    m_plugs = nullptr;
    m_crankshaft = nullptr;
    m_timingCurve = nullptr;
    m_cylinderCount = 0;
    m_lastCrankshaftAngle = 0.0;
    m_enabled = false;
    m_revLimitTimer = 0.0;
    m_revLimit = 0;
    m_limiterDuration = 0;
    m_softCutRange = 0;
    m_randomState = 0x9E3779B9u;
}

IgnitionModule::~IgnitionModule() {
    assert(m_plugs == nullptr);
}

void IgnitionModule::destroy() {
    delete[] m_plugs;

    m_plugs = nullptr;
    m_cylinderCount = 0;
}

void IgnitionModule::initialize(const Parameters &params) {
    m_cylinderCount = params.cylinderCount;
    m_plugs = new SparkPlug[m_cylinderCount];
    m_crankshaft = params.crankshaft;
    m_timingCurve = params.timingCurve;
    m_revLimit = params.revLimit;
    m_limiterDuration = params.limiterDuration;
    m_softCutRange = clamp(params.softCutRange, 0.0, 0.5);
}

void IgnitionModule::setFiringOrder(int cylinderIndex, double angle) {
    assert(cylinderIndex < m_cylinderCount);

    m_plugs[cylinderIndex].angle = angle;
    m_plugs[cylinderIndex].enabled = true;
}

void IgnitionModule::reset() {
    m_lastCrankshaftAngle = m_crankshaft->getCycleAngle();
    resetIgnitionEvents();
}

void IgnitionModule::update(double dt) {
    const double cycleAngle = m_crankshaft->getCycleAngle();
    const double speed = std::fabs(m_crankshaft->m_body.v_theta);

    // Share of the sparks the limiter skips. Above the limit the hard cut
    // timer drops every spark. Just below it, a soft cut skips some of them
    // at random, up to 90% at the limit: the engine stutters against
    // the limiter ("brap-brap") instead of the ignition simply going dead.
    constexpr double SoftCutMax = 0.9;
    double cutShare = 0.0;
    if (m_revLimitTimer > 0) {
        cutShare = 1.0;
    }
    else if (m_softCutRange > 0) {
        const double softStart = m_revLimit * (1.0 - m_softCutRange);
        if (speed > softStart) {
            cutShare = SoftCutMax * clamp((speed - softStart) / (m_revLimit - softStart));
        }
    }

    if (m_enabled) {
        const double fourPi = 4 * constants::pi;
        const double advance = getTimingAdvance();

        for (int i = 0; i < m_cylinderCount; ++i) {
            double adjustedAngle = positiveMod(m_plugs[i].angle - advance, fourPi);
            const double r0 = m_lastCrankshaftAngle;
            double r1 = cycleAngle;

            bool due = false;
            if (m_crankshaft->m_body.v_theta < 0) {
                if (r1 < r0) {
                    r1 += fourPi;
                    adjustedAngle += fourPi;
                }

                due = adjustedAngle >= r0 && adjustedAngle < r1;
            }
            else {
                if (r1 > r0) {
                    r1 -= fourPi;
                    adjustedAngle -= fourPi;
                }

                due = adjustedAngle >= r1 && adjustedAngle < r0;
            }

            if (!due) continue;

            bool cut = cutShare >= 1.0;
            if (!cut && cutShare > 0) {
                // xorshift32
                m_randomState ^= m_randomState << 13;
                m_randomState ^= m_randomState >> 17;
                m_randomState ^= m_randomState << 5;
                cut = (m_randomState >> 8) * (1.0 / 16777216.0) < cutShare;
            }

            if (cut) m_plugs[i].cutEvent = m_plugs[i].enabled;
            else m_plugs[i].ignitionEvent = m_plugs[i].enabled;
        }
    }

    m_revLimitTimer -= dt;
    if (speed > m_revLimit) {
        m_revLimitTimer = m_limiterDuration;
    }

    if (m_revLimitTimer < 0) {
        m_revLimitTimer = 0;
    }

    m_lastCrankshaftAngle = cycleAngle;
}

bool IgnitionModule::getIgnitionEvent(int index) const {
    return m_plugs[index].ignitionEvent;
}

bool IgnitionModule::getCutEvent(int index) const {
    return m_plugs[index].cutEvent;
}

void IgnitionModule::resetIgnitionEvents() {
    for (int i = 0; i < m_cylinderCount; ++i) {
        m_plugs[i].ignitionEvent = false;
        m_plugs[i].cutEvent = false;
    }
}

double IgnitionModule::getTimingAdvance() {
    return m_timingCurve->sampleTriangle(-m_crankshaft->m_body.v_theta);
}

IgnitionModule::SparkPlug *IgnitionModule::getPlug(int i) {
    return &m_plugs[((i % m_cylinderCount) + m_cylinderCount) % m_cylinderCount];
}
