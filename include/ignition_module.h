#ifndef ATG_ENGINE_SIM_IGNITION_MODULE_H
#define ATG_ENGINE_SIM_IGNITION_MODULE_H

#include "part.h"

#include "crankshaft.h"
#include "function.h"
#include "units.h"

#include <cstdint>
#include <vector>

class IgnitionModule : public Part {
    public:
        struct Parameters {
            int cylinderCount;
            Crankshaft *crankshaft;
            Function *timingCurve;
            double revLimit = units::rpm(6000.0);
            double limiterDuration = 0.5 * units::sec;

            // 0: street car limiter (fuel cut on every cylinder, quick
            // bounce, no pops). Above 0: race limiter (ignition cut); within
            // this fraction below the rev limit a growing share of the sparks
            // is skipped at random, and the unburnt charge may pop.
            double softCutRange = 0.0;
        };

        struct SparkPlug {
            double angle = 0;
            bool ignitionEvent = false;
            bool cutEvent = false;
            bool enabled = false;
        };

    public:
        IgnitionModule();
        virtual ~IgnitionModule();

        virtual void destroy();

        void initialize(const Parameters &params);
        void setFiringOrder(int cylinderIndex, double angle);
        void reset();
        void update(double dt);

        bool getIgnitionEvent(int index) const;

        // True when this plug's spark was due but the race-style rev limiter
        // skipped it: the cylinder pushes its unburnt charge into the exhaust.
        bool getCutEvent(int index) const;
        void resetIgnitionEvents();

        double getTimingAdvance();

        bool m_enabled;

    protected:
        SparkPlug *getPlug(int i);

        Function *m_timingCurve;
        SparkPlug *m_plugs;
        Crankshaft *m_crankshaft;
        int m_cylinderCount;

        double m_lastCrankshaftAngle;
        double m_revLimit;
        double m_revLimitTimer;
        double m_limiterDuration;
        double m_softCutRange;
        bool m_fuelCut;
        uint32_t m_randomState;

        // Average crankshaft speed over the last revolution
        static constexpr int SpeedHistorySize = 8192;
        double updateAverageSpeed(double instantSpeed, double dt);
        std::vector<double> m_historyAngle;
        std::vector<double> m_historyTime;
        int m_historyHead;
        int m_historyTail;
        int m_historyCount;
        double m_angleTravelled;
        double m_time;
};

#endif /* ATG_ENGINE_SIM_IGNITION_MODULE_H */
