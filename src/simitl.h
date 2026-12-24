#include "network/packets.h"

// Public C interface for SimITL.
// All vectors, matrices, and quaternions use the SimITL left-handed Y-Up frame
// (world: +X East, +Y Up, +Z North; body: +X Right, +Y Up, +Z Forward).
// Refer to network/packets.h for full field and sign definitions.
extern "C" {
  extern void simitl_init(const StateInit& state);
  extern void simitl_reinit_physics(const StateInit& state);
  extern void simitl_update(const StateInput& state);
  extern StateOutput simitl_get_state();
  extern void simitl_command(const CommandType cmd);
  extern void simitl_stop();
}