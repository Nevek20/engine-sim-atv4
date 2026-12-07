#ifndef ATG_ENGINE_SIM_PISTON_ENGINE_SIMULATOR_H
#define ATG_ENGINE_SIM_PISTON_ENGINE_SIMULATOR_H

#include "simulator.h"

#include "engine.h"
#include "transmission.h"
#include "combustion_chamber.h"
#include "vehicle.h"
#include "synthesizer.h"
#include "dynamometer.h"
#include "starter_motor.h"
#include "derivative_filter.h"
#include "vehicle_drag_constraint.h"
#include "delay_filter.h"
#include "audio_dsp.h"

#include "scs.h"

#include <chrono>

class PistonEngineSimulator : public Simulator {
    public:
        PistonEngineSimulator();
        virtual ~PistonEngineSimulator() override;

        void loadSimulation(Engine *engine, Vehicle *vehicle, Transmission *transmission);

        virtual double getTotalExhaustFlow() const;
        void endFrame();
        virtual void destroy() override;

        void setFluidSimulationSteps(int steps) { m_fluidSimulationSteps = steps; }
        int getFluidSimulationSteps() const { return m_fluidSimulationSteps; }
        int getFluidSimulationFrequency() const { return m_fluidSimulationSteps * getSimulationFrequency(); }

        // Real exhaust pipes (1D, travelling waves) instead of boxes. Set it
        // before loading the engine.
        void setExhaustPipeModel(bool enabled) { m_exhaustPipeModel = enabled; }
        bool getExhaustPipeModel() const { return m_exhaustPipeModel; }

        virtual double getAverageOutputSignal() const override;

        DerivativeFilter m_derivativeFilter;

    protected:
        virtual void simulateStep_() override;

    protected:
        void placeAndInitialize();
        void placeCylinder(int i);
        
    protected:
        virtual void writeToSynthesizer() override;

    protected:
        void initializeAcoustics(double simulationFrequency);
        void enableExhaustPipeModel();
        double updateAfterfire(int cylinder, bool exhaustValveOpened, double popScale);

        // Header primary of one cylinder: pressure waves travel from the
        // exhaust valve to the collector and back (digital waveguide).
        struct HeaderPipe {
            audio_dsp::DelayLine forward;              // valve -> collector
            audio_dsp::DelayLine backward;             // collector -> valve
            audio_dsp::DelayLine pulse;                // |pulse|, for the rasp depth
            audio_dsp::DelayLine turbulence;
            audio_dsp::DelayLine turbulenceFrequency;
            double length = 0.0;                       // valve to collector [m]
            double area = 0.0;                         // [m^2]
            float arrival = 0.0f;                      // forward wave at the collector
            float reflectionLowPass = 0.0f;
            float valveReflection = 0.9f;
        };

        // Collector junction and the pipe from there to the tailpipe
        struct ExhaustAcoustics {
            audio_dsp::DelayLine pressure;
            audio_dsp::DelayLine pulse;
            audio_dsp::DelayLine turbulence;
            audio_dsp::DelayLine turbulenceFrequency;
            double length = 0.0;                       // collector to tailpipe [m]
            double areaSum = 0.0;                      // all branches at the collector
            double directGain = 1.0;                   // direct path normalized to unity
            double temperature = 300.0;                // smoothed gas temperature [K]
            float headerDelayPerMeter = 0.0f;          // [samples / m]
            float pipeDelayPerMeter = 0.0f;
            float junctionPressure = 0.0f;
            double pipeScale = 0.0;                    // pipe model: sound level of the tailpipe
            int pipeCylinders = 0;
        };

        struct AfterfireState {
            int remainingSteps = 0;
            int lengthSteps = 0;
            double amplitude = 0.0;
            double crackle = 1.0;
            bool unburntCharge = false;  // spark skipped by the rev limiter
        };

    protected:
        HeaderPipe *m_headers;
        ExhaustAcoustics *m_exhaustAcoustics;
        double m_acousticsFrequency;
        float m_headerResonance;
        int m_acousticsCounter;

        Synthesizer::ExhaustInput *m_exhaustInputStaging;
        double *m_lastExhaustValveLift;
        double *m_lastIntakeValveLift;
        AfterfireState *m_afterfire;
        double m_exhaustHeat;
        double m_starterArmature;   // starter motor armature speed [rev/s]
        double m_starterLoad;       // starter motor current, 0..1
        audio_dsp::NoiseGenerator m_afterfireNoise;

        atg_scs::FixedPositionConstraint *m_crankConstraints;
        atg_scs::ClutchConstraint *m_crankshaftLinks;
        atg_scs::RotationFrictionConstraint *m_crankshaftFrictionConstraints;
        atg_scs::LineConstraint *m_cylinderWallConstraints;
        atg_scs::LinkConstraint *m_linkConstraints;
        atg_scs::RigidBody m_vehicleMass;
        VehicleDragConstraint m_vehicleDrag;

        std::chrono::steady_clock::time_point m_simulationStart;
        std::chrono::steady_clock::time_point m_simulationEnd;

        Engine *m_engine;
        Transmission *m_transmission;
        Vehicle *m_vehicle;


        int m_fluidSimulationSteps;
        bool m_exhaustPipeModel = false;
        pipe_network::Clock m_pipeClock;
};

#endif /* ATG_ENGINE_SIM_PISTON_ENGINE_SIMULATOR_H */
