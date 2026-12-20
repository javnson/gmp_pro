#include "detail.hpp"

namespace pvess
{
bool PV::init(const Params& p) noexcept
{
    return detail::init<false>(state_, p);
}
Output PV::step(const Input& x) noexcept
{
    return detail::step<false>(state_, x);
}
} // namespace pvess
