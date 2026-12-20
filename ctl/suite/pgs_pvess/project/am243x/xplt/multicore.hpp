#pragma once
#include "pil/pil_wire.hpp"

namespace pvess::pil
{
bool multi_init(const Settings& settings);
bool multi_step(const Sample& b, const Sample& p, Result& result);
} // namespace pvess::pil
