#include "detail.hpp"

namespace pvess {
void ESS::init(const Params& p) { detail::init<true>(state_, p); }
Output ESS::step(const Input& x) { return detail::step<true>(state_, x); }
} // namespace pvess
