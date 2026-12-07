#ifndef ATG_ENGINE_SIM_PIPE_NETWORK_H
#define ATG_ENGINE_SIM_PIPE_NETWORK_H

#include "gas_pipe.h"
#include "gas_system.h"

// Glue between the 1D pipes (GasPipe) and the boxes of the 0D model
// (GasSystem): exhaust port, collector, atmosphere.
namespace pipe_network {

    // When the pipes run. The engine's fluid steps are shorter than a pipe
    // needs, so the time is saved up and the pipes run every few fluid
    // steps, all of them in the same fluid step and for the same time:
    // pipes that meet in a box (primary and tailpipe at the collector) must
    // see each other's flow at the same moments, or the box rings at the
    // beat of their two rhythms (a whistle that follows the gas
    // temperature).
    struct Clock {
        double pending = 0.0;   // time saved up [s]
        double limit = 0.0;     // shortest stable step of all pipes, last run [s]
        double runTime = 0.0;   // time to simulate in this fluid step (0: wait)

        // Called once at the start of every fluid step
        void tick(double dt);

        // Called by every pipe that ran, with its next stable step
        void report(double maxTimestep);
    };

    // Pipe settings matching the gas of the 0D model (air, 5 degrees of
    // freedom, 28.97 g/mol)
    GasPipe::Parameters defaultParameters();

    GasPipe::Reservoir reservoir(const GasSystem &box);
    GasPipe::Reservoir atmosphere();

    // Moves what went through a pipe end into (or out of) the box.
    // flux: positive into the pipe.
    void apply(GasSystem *box, const GasPipe::EndFlux &flux);

    // Runs the pipe for dt between two boxes (right == nullptr: open to the
    // atmosphere), in stable steps, updating the boxes after each step.
    // Returns the mass that left through the right end [kg].
    double run(GasPipe *pipe, GasSystem *left, GasSystem *right, double dt);

    // Same, called every fluid step: runs the pipe when the clock says so.
    double advance(GasPipe *pipe, GasSystem *left, GasSystem *right, Clock *clock);

} /* namespace pipe_network */

#endif /* ATG_ENGINE_SIM_PIPE_NETWORK_H */
