#ifndef ATG_ENGINE_SIM_PIPE_NETWORK_H
#define ATG_ENGINE_SIM_PIPE_NETWORK_H

#include "gas_pipe.h"
#include "gas_system.h"

// Glue between the 1D pipes (GasPipe) and the boxes of the 0D model
// (GasSystem): exhaust port, collector, atmosphere.
namespace pipe_network {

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

    // Same, for a caller that comes back every dt (the fluid steps of the
    // engine, shorter than the pipe needs): the time is saved up and the pipe
    // runs only when it can't wait any longer, in one stable step.
    double advance(GasPipe *pipe, GasSystem *left, GasSystem *right, double dt);

} /* namespace pipe_network */

#endif /* ATG_ENGINE_SIM_PIPE_NETWORK_H */
