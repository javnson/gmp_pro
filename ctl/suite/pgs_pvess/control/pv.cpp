#include "detail.hpp"

namespace pvess {
void PV::init(const Params& p) { detail::init<false>(state_, p); }
Output PV::step(const Input& x) { return detail::step<false>(state_, x); }
} // namespace pvess
