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
    m_historyHead = 0;
    m_historyTail = 0;
    m_historyCount = 0;
    m_angleTravelled = 0;
    m_time = 0;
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

    m_historyAngle.assign(SpeedHistorySize, 0.0);
    m_historyTime.assign(SpeedHistorySize, 0.0);
    m_historyHead = m_historyTail = m_historyCount = 0;
}

double IgnitionModule::updateAverageSpeed(double instantSpeed, double dt) {
    m_time += dt;
    m_angleTravelled += instantSpeed * dt;

    if (m_historyAngle.empty()) return instantSpeed;

    // Ring buffer of (angle travelled, time); the tail is kept one
    // revolution behind the head (or as far as the buffer reaches).
    m_historyHead = (m_historyHead + 1) % SpeedHistorySize;
    m_historyAngle[m_historyHead] = m_angleTravelled;
    m_historyTime[m_historyHead] = m_time;
    if (m_historyCount < SpeedHistorySize) ++m_historyCount;
    else m_historyTail = (m_historyTail + 1) % SpeedHistorySize;
    if (m_historyCount == 1) m_historyTail = m_historyHead;

    constexpr double Revolution = 2 * constants::pi;
    while (m_historyTail != m_historyHead) {
        const int next = (m_historyTail + 1) % SpeedHistorySize;
        if (m_angleTravelled - m_historyAngle[next] < Revolution) break;
        m_historyTail = next;
        --m_historyCount;
    }

    const double span = m_time - m_historyTime[m_historyTail];
    return (span > 0)
        ? (m_angleTravelled - m_historyAngle[m_historyTail]) / span
        : instantSpeed;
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

    // The crankshaft speeds up and slows down within every revolution (the
    // firing pulses), by up to ~10% on engines with few cylinders. Like an
    // ECU, the limiter looks at the average speed over the last revolution,
    // so these ripples do not trip the hard cut before the soft cut has
    // done its job.
    const double instantSpeed = std::fabs(m_crankshaft->m_body.v_theta);
    const double speed = updateAverageSpeed(instantSpeed, dt);

    // Share of the sparks the limiter skips. Above the limit the hard cut
    // timer drops every spark. Just below it, a soft cut skips some of them
    // at random, more and more of them up to all of them at the limit: the
    // engine hovers there, stuttering ("brap-brap"), instead of the
    // ignition switching off and on.
    double cutShare = 0.0;
    if (m_revLimitTimer > 0) {
        cutShare = 1.0;
    }
    else if (m_softCutRange > 0) {
        const double softStart = m_revLimit * (1.0 - m_softCutRange);
        if (speed > softStart) {
            cutShare = clamp((speed - softStart) / (m_revLimit - softStart));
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

    // The hard cut is the backup for an overshoot: with a soft cut it trips
    // a little above the limit, where the soft cut is already dropping
    // every spark.
    const double hardLimit = m_revLimit * (1.0 + 0.4 * m_softCutRange);
    m_revLimitTimer -= dt;
    if (speed > hardLimit) {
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
