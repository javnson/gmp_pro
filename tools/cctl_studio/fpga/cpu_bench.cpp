/**
 * @file cpu_bench.cpp
 * @brief Single-thread double reference for the same sequence of discrete updates.
 * File I/O, packing and validation are outside the timed region. The timed loop
 * includes the matrix selector, every feedback update and the full trace write.
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace
{
using values = std::vector<double>;
volatile double checksum = 0;

template <class T> std::vector<T> read(std::ifstream& input, std::size_t size)
{
    std::vector<T> result(size);
    if (!input.read(reinterpret_cast<char*>(result.data()), size * sizeof(T)))
        throw std::runtime_error("truncated reference");
    return result;
}

struct Replay
{
    std::size_t n, m, steps;
    values a, u, initial, trace;
    std::vector<std::uint32_t> bank;

    /** @brief Evaluate the active dimensions only, without FPGA padding. */
    void run()
    {
        const double* prev = initial.data();
        double* next = trace.data();
        const double* input = u.data();
        for (std::size_t k = 0; k < steps; ++k)
        {
            const auto* row = a.data() + bank[k] * n * (n+m);
            for (std::size_t i = 0; i < n; ++i)
            {
                double v = 0.;
                for (std::size_t j = 0; j < n; ++j)
                    v += row[j] * prev[j];
                for (std::size_t j = 0; j < m; ++j)
                    v += row[n+j] * input[j];
                next[i] = v;
                row += n+m;
            }
            prev = next;
            next += n;
            input += m;
        }
        checksum = prev[0];
    }
};
} // namespace

int main(int argc, char** argv)
{
    if (argc != 2) return 2;
    std::ifstream input(argv[1], std::ios::binary);
    auto dims = read<std::uint32_t>(input, 4);
    const std::size_t n=dims[0], m=dims[1], count=dims[2], k=dims[3];
    if (!input || !n || !m || !count || !k || n>256 || m>256 || count>1024 || k>1000000)
        return 3;
    Replay r{n, m, k, read<double>(input,count*n*(n+m)), read<double>(input,k*m),
             read<double>(input,n), values(n*k), read<std::uint32_t>(input,k)};
    const auto expected = read<double>(input,n*k);
    if (*std::max_element(r.bank.begin(), r.bank.end()) >= count) return 4;
    r.run();
    double max_error=0;
    for (std::size_t i=0; i<n*k; ++i)
    {
        const double error=std::abs(r.trace[i]-expected[i]);
        if (!std::isfinite(error) || error>1e-8*std::max(1.,std::abs(expected[i]))) return 5;
        max_error=std::max(error,max_error);
    }
    const auto repetitions = std::max<std::size_t>(3, 262144/k);
    std::vector<double> ns;
    for (int round=0; round<11; ++round)
    {
        const auto start = std::chrono::steady_clock::now();
        for (std::size_t j=0; j<repetitions; ++j) r.run();
        ns.push_back(std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now()-start).count()
                     / (repetitions*k));
    }
    std::sort(ns.begin(),ns.end());
    std::cout << "{\"steps\":" << k << ",\"median_ns\":" << ns[5] << ",\"min_ns\":" << ns[0]
              << ",\"max_ns\":" << ns[10] << ",\"double_max_error\":" << max_error << "}\n";
}
