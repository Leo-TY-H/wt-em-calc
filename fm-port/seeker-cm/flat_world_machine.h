#pragma once
#include "radar_observation_machine.h"
namespace wt_sensor { namespace flat_lift {
using namespace radar_lift;
unsigned append_constants(Region*,unsigned);
bool ray_heightfield(Machine&);bool ray_cell(Machine&);bool height_normal(Machine&);
bool cell_heights(Machine&);bool height_blend(Machine&);bool cell_samples(Machine&);bool sample_height(Machine&);
} }
