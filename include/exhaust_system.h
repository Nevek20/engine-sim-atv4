#ifndef ATG_ENGINE_SIM_EXHAUST_SYSTEM_H
#define ATG_ENGINE_SIM_EXHAUST_SYSTEM_H

#include "part.h"

#include "gas_system.h"
#include "gas_pipe.h"
#include "pipe_network.h"
#include "impulse_response.h"

class ExhaustSystem : public Part {
    friend class Engine;

    public:
        struct Parameters {
            double length;
            double collectorCrossSectionArea;
            double outletFlowRate;
            double primaryTubeLength;
            double primaryFlowRate;
            double velocityDecay;
            double audioVolume;
            ImpulseResponse *impulseResponse;

            // Exhaust pipe model only: sound a packed silencer absorbs along
            // the tailpipe [dB]. 0: plain pipe.
            double silencer = 0.0;
        };

    public:
        ExhaustSystem();
        virtual ~ExhaustSystem();

        void initialize(const Parameters &params);
        virtual void destroy();

        void process(double dt);

        // Real tailpipe (1D pipe with travelling waves) instead of a box
        // emptying through a fixed restriction. The box becomes the small
        // volume where the header primaries merge (junctionVolume).
        void enablePipeModel(double junctionVolume, pipe_network::Clock *clock);
        inline bool isPipeModel() const { return m_pipeModel; }
        inline GasPipe &getTailpipe() { return m_tailpipe; }

        // Volume of gas that left the tailpipe since the last call [m^3]
        double takeOutletVolume();

        inline int getIndex() const { return m_index; }
        inline double getLength() const { return m_length; }
        inline double getFlow() const { return m_flow; }
        inline double getAudioVolume() const { return m_audioVolume; }
        inline double getPrimaryFlowRate() const { return m_primaryFlowRate; }
        inline double getCollectorCrossSectionArea() const { return m_collectorCrossSectionArea; }
        inline double getPrimaryTubeLength() const { return m_primaryTubeLength; }
        inline double getVelocityDecay() const { return m_velocityDecay; }
        inline ImpulseResponse *getImpulseResponse() const { return m_impulseResponse; }

        inline GasSystem *getSystem() { return &m_system; }

    protected:
        GasSystem m_atmosphere;
        GasSystem m_system;

        ImpulseResponse *m_impulseResponse;

        double m_length;
        double m_primaryTubeLength;
        double m_collectorCrossSectionArea;
        double m_primaryFlowRate;
        double m_outletFlowRate;
        double m_audioVolume;
        double m_velocityDecay;
        double m_silencer;
        int m_index;

        double m_flow;

        GasPipe m_tailpipe;
        bool m_pipeModel;
        double m_outletVolume;
        pipe_network::Clock *m_pipeClock;
};

#endif /* ATG_ENGINE_SIM_EXHAUST_SYSTEM_H */
