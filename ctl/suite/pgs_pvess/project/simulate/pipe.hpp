#pragma once
#include "ctl_main.hpp"
#include <filesystem>
#include <stdexcept>
#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
namespace pvess
{
class Handle
{
  public:
    HANDLE h = nullptr;
    Handle() = default;
    Handle(const Handle&) = delete;
    void close()
    {
        if (h)
            CloseHandle(h);
        h = nullptr;
    }
    ~Handle()
    {
        close();
    }
};
struct Pipe
{
    Handle tx, rx, job;
    template <class T> void send(const T& frame)
    {
        DWORD len = 0;
        if (!WriteFile(tx.h, &frame, sizeof frame, &len, nullptr) || len != sizeof frame)
            throw std::runtime_error("controller pipe write failed");
    }
    void init(const std::filesystem::path& file, const Setup& config)
    {
        SECURITY_ATTRIBUTES sa{sizeof sa, nullptr, TRUE};
        Handle input, output;
        if (!CreatePipe(&input.h, &tx.h, &sa, 0) || !CreatePipe(&rx.h, &output.h, &sa, 0) ||
            !SetHandleInformation(tx.h, HANDLE_FLAG_INHERIT, 0) || !SetHandleInformation(rx.h, HANDLE_FLAG_INHERIT, 0))
            throw std::runtime_error("pipe setup failed");
        STARTUPINFOW si{};
        si.cb = sizeof si;
        si.dwFlags = STARTF_USESTDHANDLES;
        si.hStdInput = input.h;
        si.hStdOutput = output.h;
        si.hStdError = GetStdHandle(STD_ERROR_HANDLE);
        PROCESS_INFORMATION pi{};
        if (!CreateProcessW(file.c_str(),
                nullptr,
                nullptr,
                nullptr,
                TRUE,
                CREATE_NO_WINDOW,
                nullptr,
                nullptr,
                &si,
                &pi))
            throw std::runtime_error("controller launch failed: " + file.filename().string());
        job.h = pi.hProcess;
        CloseHandle(pi.hThread);
        send(config);
    }
    Reply read()
    {
        Reply r{};
        DWORD got = 0;
        while (got < sizeof r)
        {
            DWORD n = 0;
            if (!ReadFile(rx.h, reinterpret_cast<char*>(&r) + got, sizeof r - got, &n, nullptr) || !n)
                throw std::runtime_error("controller EOF");
            got += n;
        }
        return r;
    }
    void finish()
    {
        tx.close();
        DWORD code = 1;
        if (WaitForSingleObject(job.h, 5000) != WAIT_OBJECT_0 || !GetExitCodeProcess(job.h, &code) || code)
            throw std::runtime_error("controller exit error");
    }
};
} // namespace pvess
#endif
