#ifndef ATG_ENGINE_SIM_GAS_PIPE_H
#define ATG_ENGINE_SIM_GAS_PIPE_H

#include <vector>

// One-dimensional compressible gas flow in a straight pipe of constant
// cross section (exhaust header, tailpipe).
//
// The rest of the simulation models every passage as a box: gas goes in and
// out, but pressure waves don't travel along it. Here the pipe is split into
// short cells and the Euler equations are solved along it (finite volumes,
// MUSCL-Hancock, HLLC Riemann solver), so the exhaust pulse runs down the
// pipe, bounces off the open end as a suction wave and comes back to the
// valve: the waves that tune an engine and that make its sound.
//
// Losses: wall friction (Darcy), heat lost to the pipe wall (the wall has a
// temperature of its own that heats up and cools down slowly).
//
// Each end opens into a reservoir (a box of the 0D model or the atmosphere).
// Gas flowing out of the pipe leaves at the reservoir's pressure; gas flowing
// in comes from the reservoir's stagnation state, accelerating without loss.
class GasPipe {
    public:
        static constexpr int Species = 2;   // fuel, oxygen (the rest is inert)

        struct Primitive {
            double rho = 0.0;
            double u = 0.0;
            double p = 0.0;
            double y[Species] = { 0.0, 0.0 };
        };

        struct Conserved {
            double rho = 0.0;
            double mom = 0.0;
            double E = 0.0;
            double ry[Species] = { 0.0, 0.0 };
        };

        // What an end opens into: stagnation pressure and temperature, and
        // the composition of the gas that would flow in. A closed end
        // (wall) reflects everything. A radiating end opens into free air:
        // part of every wave leaves as sound instead of bouncing back,
        // more so the higher its pitch.
        struct Reservoir {
            double p = 101325.0;
            double T = 298.15;
            double y[Species] = { 0.0, 0.0 };
            bool closed = false;
            bool radiating = false;
        };

        // Gas that went through an end during a step, positive into the
        // pipe: mass [kg], total energy [J] (enthalpy + kinetic), species
        // mass [kg].
        struct EndFlux {
            double mass = 0.0;
            double energy = 0.0;
            double species[Species] = { 0.0, 0.0 };
        };

        struct Parameters {
            double length = 1.0;                 // [m]
            double area = 1E-3;                  // [m^2]
            double cellLength = 0.03;            // [m] target
            int minCells = 6;
            int maxCells = 96;
            double gamma = 1.4;
            double gasConstant = 287.0;          // [J/(kg K)]
            double frictionFactor = 0.025;       // Darcy
            double wallTemperature = 450.0;      // [K] at start
            double wallHeatCapacity = 5850.0;    // [J/(m^2 K)] 1.5 mm of steel
            double outsideHeatTransfer = 35.0;   // [W/(m^2 K)] convection + radiation
            double ambientTemperature = 298.15;  // [K]
            double heatTransferScale = 1.0;

            // Losses of sound waves in the thin layer of gas at the wall
            // (viscous and thermal, Kirchhoff), evaluated at this frequency
            // and applied to the pulsating part of the flow only
            double acousticDamping = 1.0;
            double acousticReferenceFrequency = 250.0;   // [Hz]
            double meanFlowTime = 0.02;                  // [s]

            // Sound absorbed by a packed silencer around the pipe: how much
            // a wave that runs through the whole length loses [dB]. Like the
            // losses above, it brakes the pulsating part of the flow only,
            // not the steady flow. 0: plain pipe.
            double absorption = 0.0;
        };

    public:
        GasPipe();
        ~GasPipe();

        void initialize(const Parameters &params, double pressure, double temperature);

        // Largest stable time step at the given Courant number
        double maxTimestep(double courant) const;

        void step(
            double dt,
            const Reservoir &left,
            const Reservoir &right,
            EndFlux *leftFlux,
            EndFlux *rightFlux);

        // Adds energy to the gas in a cell (combustion in the pipe)
        void addEnergy(int cell, double energy);

        int getCellCount() const { return m_cells; }
        double getLength() const { return m_length; }
        double getArea() const { return m_area; }
        double getCellLength() const { return m_dx; }
        Primitive getCell(int i) const;
        void setCell(int i, const Primitive &W);
        double getTemperature(int i) const;
        double getWallTemperature() const { return m_wallTemperature; }
        void setWallTemperature(double T) { m_wallTemperature = T; }

        // Mass flow through each end during the last step, positive out of
        // the pipe [kg/s]
        double getLeftOutflow() const { return m_leftOutflow; }
        double getRightOutflow() const { return m_rightOutflow; }

        double totalMass() const;
        double totalEnergy() const;

    protected:
        void substep(
            double dt,
            const Reservoir &left,
            const Reservoir &right,
            EndFlux *leftFlux,
            EndFlux *rightFlux,
            double *wallHeat);
        void applySources(double dt, double *wallHeat);
        bool valid(const Primitive &W) const;

        Primitive toPrimitive(const Conserved &U) const;
        Conserved toConserved(const Primitive &W) const;
        Conserved physicalFlux(const Primitive &W) const;
        Conserved hllc(const Primitive &L, const Primitive &R) const;
        Primitive ghost(const Primitive &cell, const Reservoir &reservoir, double normal) const;
        Primitive radiatingGhost(const Primitive &cell, const Reservoir &reservoir, double normal, double dt, int end);
        double soundSpeed(const Primitive &W) const;

        std::vector<Conserved> m_U;
        std::vector<Primitive> m_W;
        std::vector<Primitive> m_faceL, m_faceR;   // evolved face states of each cell
        std::vector<Conserved> m_flux;              // m_cells + 1 interfaces
        std::vector<double> m_meanVelocity;         // slow average of each cell

        int m_cells;
        double m_length;
        double m_area;
        double m_diameter;
        double m_dx;
        double m_gamma;
        double m_R;
        double m_cp;
        double m_friction;
        double m_wallTemperature;
        double m_wallHeatCapacity;
        double m_outsideHeatTransfer;
        double m_ambientTemperature;
        double m_heatTransferScale;
        double m_acousticDamping;
        double m_acousticOmega;
        double m_meanFlowTime;
        double m_absorption;            // damping rate per speed of sound [1/m]

        double m_leftOutflow;
        double m_rightOutflow;

        double m_radiationVelocity[2];  // air moving with the end correction's mass, per end
        mutable double m_maxSpeed;      // fastest wave, cached
        mutable bool m_maxSpeedValid;
};

#endif /* ATG_ENGINE_SIM_GAS_PIPE_H */
