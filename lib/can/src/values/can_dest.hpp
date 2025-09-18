#pragma once

#include "can_id.hpp"

namespace can
{
    /// @brief モジュールとCAN IDを対応させるenumです。
    enum class CanDest : can::CanId
    {
        central = 0x000,
        dcmd = 0x100,
        pwsp = 0x500,
        svmd = 0x300,
        slvd = 0x400,
    };
    
    constexpr bool operator==(const can::CanId id, const can::CanDest dest)
    {
        return id == static_cast<can::CanId>(dest);
    }

    constexpr bool operator==(const can::CanDest dest, const can::CanId id)
    {
        return id == static_cast<can::CanId>(dest);
    }
} // namespace can
