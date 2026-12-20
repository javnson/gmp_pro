#include "detail.hpp"

namespace pvess
{
bool ESS::init(const Params& p) noexcept
{
    return detail::init<true>(state_, p);
}
Output ESS::step(const Input& x) noexcept
{
    return detail::step<true>(state_, x);
}
} // namespace pvess
