#pragma once
#include "io.hpp"
#include "pil_wire.hpp"

namespace pvess::pil
{
class Device
{
    Settings cfg{};
    Node<ESS> battery{};
    Node<PV> solar{};
    Frame request{}, reply{};
    uint32_t session = 0, next = 0;
    bool active = false;
    Status execute(Header h, Reader& rd, Writer& wr);

  public:
    size_t process(const uint8_t* data, size_t n, uint8_t* out, size_t limit);
};
} // namespace pvess::pil
