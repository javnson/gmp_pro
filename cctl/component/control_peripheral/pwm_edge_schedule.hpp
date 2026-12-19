#ifndef CCTL_PWM_EDGE_SCHEDULE_HPP
#define CCTL_PWM_EDGE_SCHEDULE_HPP

#include <algorithm>
#include <array>
#include <cstddef>
#include <stdexcept>

namespace cctl
{
/**
 * Event-aligned integration grid on one normalized carrier [0,1].
 *
 * Add effective switching instants, then supply a callback for each MNA
 * interval. Only intervals touching a switching edge are subdivided. An
 * interval bounded by two edges is subdivided once. The original time base,
 * control interrupt, and shadow register latching remain caller-owned.
 *
 * The fixed buffer holds at most MaxEdges input instants before merging.
 * The uniform mesh and refinement points are streamed, never buffered.
 */
template <std::size_t MaxEdges> class pwm_edge_schedule
{
    static_assert(MaxEdges > 0, "PWM schedule needs edge storage");
    std::array<double, MaxEdges> events_{};
    std::size_t used_ = 0;

  public:
    // Fraction of the carrier. Coalesce numerical duplicates at grid lines.
    static constexpr double tolerance = 1.e-13;

    void clear() noexcept { used_ = 0; }

    void add_edge(double phase)
    {
        if (!(phase >= -tolerance && phase <= 1. + tolerance))
            throw std::invalid_argument("PWM phase outside [0,1]");
        if (used_ == MaxEdges)
            throw std::length_error("PWM schedule edge capacity exceeded");
        events_[used_++] = phase;
    }

    /** Non-wrapping, center or offset pulse. Constant rails have no edges. */
    void add_pulse(double rise, double fall)
    {
        if (!(rise >= -tolerance && rise <= fall && fall <= 1. + tolerance))
            throw std::invalid_argument("invalid PWM pulse");
        if (fall - rise <= tolerance || (rise <= tolerance && fall >= 1. - tolerance))
            return;
        if (MaxEdges - used_ < 2)
            throw std::length_error("PWM schedule pulse capacity exceeded");
        add_edge(rise);
        add_edge(fall);
    }

    template <class Step>
    std::size_t for_each_interval(unsigned base_steps, unsigned edge_steps, Step&& step)
    {
        if (!base_steps || !edge_steps)
            throw std::invalid_argument("PWM step counts must be positive");
        std::sort(events_.begin(), events_.begin() + used_);

        std::size_t index = 0, count = 0;
        double left = 0.;
        while (index < used_ && events_[index] <= tolerance)
            ++index;
        bool left_edge = index != 0;
        unsigned cell = 0;
        while (cell < base_steps)
        {
            const double grid = double(cell + 1U) / base_steps;
            const bool right_edge = index < used_ && events_[index] <= grid + tolerance;
            double right = grid;
            if (right_edge && events_[index] < grid - tolerance)
                right = events_[index];
            else
                ++cell;
            // Multiple simultaneous legs share the same instant.
            while (index < used_ && events_[index] <= right + tolerance)
                ++index;

            const unsigned parts = left_edge || right_edge ? edge_steps : 1U;
            double begin = left;
            for (unsigned part = 0; part < parts; ++part)
            {
                // Keep the final endpoint exact. Very short intervals can
                // exhaust the precision of double before all parts fit.
                const double end = part + 1U == parts ? right :
                    left + (right - left) * (double(part + 1U) / parts);
                if (end > begin)
                {
                    step(begin, end);
                    ++count;
                    begin = end;
                }
            }
            left = right;
            left_edge = right_edge;
        }
        return count;
    }
};
} // namespace cctl

#endif // CCTL_PWM_EDGE_SCHEDULE_HPP
