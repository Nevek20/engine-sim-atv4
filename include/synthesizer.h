#ifndef ATG_ENGINE_SIM_ENGINE_SYNTHESIZER_H
#define ATG_ENGINE_SIM_ENGINE_SYNTHESIZER_H

#include "convolution_filter.h"
#include "leveling_filter.h"
#include "derivative_filter.h"
#include "low_pass_filter.h"
#include "jitter_filter.h"
#include "ring_buffer.h"
#include "butterworth_low_pass_filter.h"
#include "audio_dsp.h"

#include <cinttypes>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <condition_variable>

class Synthesizer {
    public:
        struct AudioParameters {
            float volume = 1.0f;
            float convolution = 1.0f;
            float dF_F_mix = 0.01f;
            float inputSampleNoise = 0.5f;
            float inputSampleNoiseFrequencyCutoff = 10000.0f;
            float airNoise = 1.0f;
            float airNoiseFrequencyCutoff = 2000.0f;
            float levelerTarget = 30000.0f;
            float levelerMaxGain = 1.9f;
            float levelerMinGain = 0.00001f;

            // Turbulent flow noise generated at the exhaust valves
            // ("rasp"/crackle). Scales with gas velocity, so it is strong
            // under load and almost absent at idle. 0 disables it.
            float exhaustRasp = 1.0f;

            // Sound waves bouncing back and forth inside the exhaust pipe
            // (tube resonance; length and diameter come from the engine
            // script, the pitch follows the gas temperature). 0 disables it.
            float exhaustResonance = 1.0f;

            // Induction sound (intake pulses + air rushing through the
            // throttle). 0 (default) disables it.
            float intakeVolume = 0.0f;

            // Engine block sound: combustion knock radiated through the
            // block plus valve train ticking. 0 (default) disables it.
            float mechanicalVolume = 0.0f;

            // Level of the exhaust pressure signal (the original sound)
            float exhaustVolume = 1.0f;

            // Automatic gain compression. 1 = every situation equally loud
            // (old behavior), 0 = raw simulation dynamics. The raw physics
            // has ~50 dB between idle and full load and drops ~20 dB whenever
            // nothing burns (lift-off, rev limiter); the default keeps the
            // engine audible there while full throttle stays louder.
            float levelerCompression = 0.9f;

            // Starter motor: gear whine, electric motor and solenoid click.
            // Off by default (0); 1 turns it on.
            float starterVolume = 0.0f;
        };

        struct Parameters {
            int inputChannelCount = 1;
            int inputBufferSize = 1024;
            int audioBufferSize = 44100;
            float inputSampleRate = 10000;
            float audioSampleRate = 44100;
            AudioParameters initialAudioParameters;
        };

        // Per simulation step data for one exhaust system
        struct ExhaustInput {
            double pressure = 0.0;              // Pressure pulse signal (same as the original input)
            double turbulence = 0.0;            // Dynamic pressure of the flow through the exhaust valves
            double turbulenceFrequency = 0.0;   // Peak frequency of the turbulent noise [Hz]
            double pulseMagnitude = 0.0;        // Sum of the magnitudes of the cylinder pulses
            double gasTemperature = 300.0;      // Exhaust gas temperature [K]
            double outletVelocity = 0.0;        // Gas velocity at the tailpipe outlet [m/s]
        };

        // Per simulation step data for sources that are not exhaust systems
        struct EngineBayInput {
            double intake = 0.0;                // Intake plenum pressure fluctuation
            double combustion = 0.0;            // Sum of cylinder pressures (block radiated noise)
            double valvetrain = 0.0;            // Valve seating impulses
            double intakeTurbulence = 0.0;      // Flow noise through the throttle/air inlet
            double activity = 1.0;              // 0 = stopped, 0.5 = starter cranking, 1 = running

            // Starter motor
            double starterEngaged = 0.0;        // 1 while the solenoid holds the pinion in
            double starterLoad = 0.0;           // 0 (free running) .. 1 (stalled): motor current
            double starterMotorSpeed = 0.0;     // armature speed [rev/s]
            double starterMesh = 0.0;           // gear tooth meshing frequency [Hz]
        };

        static constexpr int ExhaustStreamCount = 6;
        static constexpr int EngineBayStreamCount = 9;
        static constexpr int StreamCount = 9;

        enum ExhaustStream {
            Stream_Pressure = 0,
            Stream_Turbulence = 1,
            Stream_TurbulenceFrequency = 2,
            Stream_PulseMagnitude = 3,
            Stream_GasTemperature = 4,
            Stream_OutletVelocity = 5
        };

        enum EngineBayStream {
            Stream_Intake = 0,
            Stream_Combustion = 1,
            Stream_Valvetrain = 2,
            Stream_IntakeTurbulence = 3,
            Stream_Activity = 4,
            Stream_StarterEngaged = 5,
            Stream_StarterLoad = 6,
            Stream_StarterMotor = 7,
            Stream_StarterMesh = 8
        };

        struct InputChannel {
            int streamCount = StreamCount;
            RingBuffer<float> data[StreamCount];
            float *transferBuffer[StreamCount] = {};
            double lastInputSample[StreamCount] = {};
            double lastRawSample[StreamCount] = {};
            bool antialiased[StreamCount] = {};
            ButterworthLowPassFilter<double> antialiasing[StreamCount];
        };

        struct ProcessingFilters {
            ConvolutionFilter convolution;
            DerivativeFilter derivative;
            JitterFilter jitterFilter;
            ButterworthLowPassFilter<float> airNoiseLowPass;
            LowPassFilter inputDcFilter;

            audio_dsp::OnePole turbulenceEnvelope;
            audio_dsp::OnePole pulseMagnitudeEnvelope;
            audio_dsp::OnePole turbulenceFrequency;
            float pulsePeak = 0.0f;
            float pulsePeakRelease = 0.0f;
            audio_dsp::StateVariableFilter turbulenceFilter;
            audio_dsp::OnePole outletVelocity;
            audio_dsp::StateVariableFilter jetFilter;
            audio_dsp::NoiseGenerator noise;

            audio_dsp::ExhaustPipe pipe;
            float pipeTemperature = 300.0f;
            bool simulatedPipe = false;     // the physics already has the pipe's waves
        };

        struct EngineBayFilters {
            LowPassFilter intakeDcFilter;
            audio_dsp::Biquad intakeHighPass;
            DerivativeFilter intakeDerivative;
            audio_dsp::Biquad intakeBody;
            audio_dsp::Biquad intakeResonance;
            audio_dsp::OnePole intakeTurbulenceEnvelope;
            audio_dsp::StateVariableFilter intakeNoiseFilter;

            audio_dsp::Biquad combustionHighPass[2];
            audio_dsp::Biquad blockResonance[3];
            audio_dsp::Biquad valveResonance[2];
            audio_dsp::OnePole activity;
            float valveEnvelope = 0.0f;
            float valveDecay = 0.0f;

            // Starter motor
            float starterLast = 0.0f;
            audio_dsp::OnePole starterEnvelope;
            double meshPhase = 0.0;
            double motorPhase = 0.0;
            audio_dsp::OnePole gearRattle;
            audio_dsp::StateVariableFilter brushNoise;
            audio_dsp::StateVariableFilter clickThump;
            audio_dsp::StateVariableFilter clickMetal[2];
            float clickBurst = 0.0f;
            float clickBurstDecay = 0.0f;
            audio_dsp::Biquad starterHighPass;
            audio_dsp::Biquad starterHousing;

            audio_dsp::NoiseGenerator noise;
        };

    public:
        Synthesizer();
        ~Synthesizer();

        void initialize(const Parameters &p);
        void initializeImpulseResponse(
            const int16_t *impulseResponse,
            unsigned int samples,
            float volume,
            int index);
        // Geometry of the exhaust pipe of one exhaust system [m]
        void setExhaustPipe(int index, float length, float radius);
        void setExhaustPipeSimulated(int index, bool simulated);

        void startAudioRenderingThread();
        void endAudioRenderingThread();
        void destroy();

        int readAudioOutput(int samples, int16_t *buffer);

        // Legacy input: pressure only, one value per exhaust system
        void writeInput(const double *data);

        // Full input: one ExhaustInput per exhaust system plus the engine bay
        void writeInput(const ExhaustInput *exhaust, const EngineBayInput &engineBay);

        void endInputBlock();

        void waitProcessed();

        void audioRenderingThread();
        void renderAudio();

        double getLatency() const;

        int inputDelta(int s1, int s0) const;
        double inputDistance(double s1, double s0) const;

        void setInputSampleRate(double sampleRate);
        double getInputSampleRate() const { return m_inputSampleRate; }

        int16_t renderAudio(int inputOffset);

        // Loop recording: also keeps the mix as it is before the automatic
        // gain stages (layer compressors, leveler, limiter), at a fixed
        // scale, so the loudness of separate recordings (idle, on and off
        // throttle at each rpm) can be compared. Intake and mechanical
        // layers, if turned on, enter uncalibrated.
        void setRawOutput(bool enabled) { m_rawOutput = enabled; }
        std::vector<float> m_rawSamples;

        double getLevelerGain();
        AudioParameters getAudioParameters();
        void setAudioParameters(const AudioParameters &params);

    //protected:
        void writeStream(InputChannel &channel, int stream, double value);
        void updateInputAntialiasing();
        void renderEngineBay(int inputSample, const AudioParameters &params, float *intake, float *mechanical);
        float renderStarter(int inputSample, const AudioParameters &params);

        ButterworthLowPassFilter<float> m_antialiasing;
        ButterworthLowPassFilter<float> m_rawAntialiasing;
        bool m_rawOutput = false;
        LevelingFilter m_levelingFilter;

        // Per layer compressors ("buses"). Each layer is leveled against its
        // own history before mixing, so the mix stays balanced from idle to
        // redline and does not depend on the absolute scale an engine script
        // produces.
        LevelingFilter m_exhaustBus;
        LevelingFilter m_intakeBus;
        LevelingFilter m_mechanicalBus;
        InputChannel *m_inputChannels;
        AudioParameters m_audioParameters;
        AudioParameters m_renderParameters;
        int m_inputChannelCount;
        int m_inputBufferSize;
        int m_inputSamplesRead;
        int m_latency;
        double m_inputWriteOffset;
        double m_lastInputSampleOffset;

        RingBuffer<int16_t> m_audioBuffer;
        int m_audioBufferSize;

        float m_inputSampleRate;
        float m_audioSampleRate;
        float m_antialiasingSampleRate;

        static constexpr int LimiterLookahead = 64;
        float m_limiterDelay[LimiterLookahead];
        int m_limiterIndex;
        int m_limiterHold;
        float m_limiterHoldGain;
        float m_limiterGain;
        float m_limiterRelease;
        int m_filterUpdateCounter;

        std::thread *m_thread;
        std::atomic<bool> m_run;
        bool m_processed;

        std::mutex m_inputLock;
        std::mutex m_lock0;
        std::condition_variable m_cv0;

        ProcessingFilters *m_filters;
        EngineBayFilters *m_engineBayFilters;
};

#endif /* ATG_ENGINE_SIM_ENGINE_SYNTHESIZER_H */
