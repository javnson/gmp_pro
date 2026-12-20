#pragma once
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#endif
#include "adc.hpp"
#include "pil/pil_device.hpp"
#include <chrono>
#include <random>
#include <stdexcept>
#include <string>

namespace pvess::pil
{
class Udp
{
#ifdef _WIN32
    SOCKET fd = INVALID_SOCKET;
    bool started = false;
#else
    int fd = -1;
#endif
  public:
    Udp() = default;
    Udp(const Udp&) = delete;
    ~Udp()
    {
#ifdef _WIN32
        if (fd != INVALID_SOCKET)
            closesocket(fd);
        if (started)
            WSACleanup();
#else
        if (fd != -1)
            close(fd);
#endif
    }
    void open(const std::string& ip)
    {
#ifdef _WIN32
        WSADATA ws{};
        if (WSAStartup(MAKEWORD(2, 2), &ws))
            throw std::runtime_error("WSAStartup");
        started = true;
        DWORD timeout = 1000;
#else
        timeval timeout{1, 0};
#endif
        sockaddr_in host{}, target{};
        host.sin_family = target.sin_family = AF_INET;
        target.sin_port = htons(PVESS_PIL_PORT);
        inet_pton(AF_INET, "169.254.243.34", &target.sin_addr);
        if (inet_pton(AF_INET, ip.c_str(), &host.sin_addr) != 1 || (ntohl(host.sin_addr.s_addr) >> 16) != 0xa9fe ||
            host.sin_addr.s_addr == target.sin_addr.s_addr)
            throw std::invalid_argument("bind= requires the direct adapter's link-local address");
        fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof timeout) ||
            ::bind(fd, reinterpret_cast<sockaddr*>(&host), sizeof host) ||
            connect(fd, reinterpret_cast<sockaddr*>(&target), sizeof target))
            throw std::runtime_error("UDP bind/connect failed");
    }
    void send_frame(const Frame& f)
    {
        if (send(fd, reinterpret_cast<const char*>(f.data), int(f.size), 0) != int(f.size))
            throw std::runtime_error("UDP send failed");
    }
    void receive(Frame& f)
    {
        const int n = int(recv(fd, reinterpret_cast<char*>(f.data), sizeof f.data, 0));
        if (n <= 0)
            throw std::runtime_error("UDP timeout/error; experiment aborted without retry");
        f.size = size_t(n);
    }
};

class Link
{
    Device local;
    Udp udp;
    bool remote = false, live = false;
    uint32_t session = 0, index = 0;
    Frame tx, rx;
    Settings cfg;
    Header make(uint32_t cmd)
    {
        return {magic, session, index, cmd, 0};
    }
    Reader transact(Header h, uint32_t expected = ok)
    {
        const auto begin = std::chrono::steady_clock::now();
        if (remote)
        {
            udp.send_frame(tx);
            udp.receive(rx);
        }
        else
            rx.size = local.process(tx.data, tx.size, rx.data, capacity);
        elapsed = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count();
        Reader rd{rx.data, rx.size};
        Header ack{};
        header(rd, ack);
        if (!rd.valid || ack.signature != magic || ack.cmd != h.cmd || ack.session != session || ack.index != h.index ||
            ack.status != expected)
            throw std::runtime_error("PIL header/status error at k=" + std::to_string(index) +
                                     ", cmd=" + std::to_string(h.cmd) + ", reply cmd=" + std::to_string(ack.cmd) +
                                     ", expected=" + std::to_string(expected) +
                                     ", status=" + std::to_string(ack.status) +
                                     ", ack index=" + std::to_string(ack.index) + ", id=" + std::to_string(session) +
                                     ", ack id=" + std::to_string(ack.session) + ", bytes=" + std::to_string(rx.size));
        return rd;
    }

  public:
    double elapsed = 0;
    uint32_t clip = 0;
    AdcCodes codes{};
    void start(const Settings& config, const std::string& host)
    {
        cfg = config;
        remote = !host.empty();
        if (remote)
            udp.open(host);
        session = std::random_device{}() | 1u;
        if (!good(cfg))
            throw std::invalid_argument("Invalid ADC/PWM settings, only fixed DC sources supported");
        Header h = make(init);
        Writer wr(tx);
        header(wr, h);
        settings(wr, cfg);
        if (!wr.valid)
            throw std::runtime_error("oversized INIT");
        live = true;
        Reader rd = transact(h);
        uint32_t width = 0;
        rd(width);
        if (!rd.done() || width != (PVESS_CENTERED_F32 ? 32 : 64))
            throw std::runtime_error("Controller precision mismatch");
    }
    Result run(Adc x, bool audit = false)
    {
        Header h = make(step);
        Writer wr(tx);
        header(wr, h);
        clip = 0;
        if (cfg.bits == 16)
        {
            clip = adc_clip_mask(x);
            codes = adc_encode(x);
            for (auto v : codes)
                wr(v);
        }
        else if (cfg.bits == 32)
            for (auto v : x)
                wr(float(v));
        else
            for (auto v : x)
                wr(v);
        Reader rd = transact(h);
        Result r{};
        response(rd, r, cfg.period);
        if (!rd.done())
            throw std::runtime_error("invalid reply length or fields");
        for (auto v : r.duty)
            if (!(v >= 0. && v <= 1.))
                throw std::runtime_error("PWM range");
        if (audit)
        {
            const double original = elapsed;
            const Frame copy = rx;
            transact(h);
            if (rx.size != copy.size || std::memcmp(copy.data, rx.data, rx.size))
                throw std::runtime_error("duplicate was not idempotent");
            // Check that an out-of-order frame is rejected without a new step.
            h.index += 2;
            std::memcpy(tx.data + 8, &h.index, 4);
            if (!transact(h, bad_order).done())
                throw std::runtime_error("gap not rejected");
            elapsed = original;
        }
        ++index;
        return r;
    }
    void finish()
    {
        auto h = make(end);
        Writer wr(tx);
        header(wr, h);
        if (!transact(h).done())
            throw std::runtime_error("END failed");
        live = false;
    }
    ~Link()
    {
        if (live && remote)
        {
            try
            {
                auto h = make(abort_run);
                Writer wr(tx);
                header(wr, h);
                udp.send_frame(tx);
            }
            catch (...)
            {
            }
        }
    }
};
} // namespace pvess::pil
