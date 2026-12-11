#pragma once

#include <Arduino.h>
#include <Wire.h>

class SFM4100
{
public:
    struct Measurement
    {
        int32_t raw;
        float flowSlm;
    };

    enum class Status
    {
        Ok,
        CommandError,
        ReadError,
        CrcError
    };

    explicit SFM4100(TwoWire &wire, uint8_t address = 0x01);

    Status read(Measurement &measurement);

    uint8_t lastI2CError() const;
    size_t lastBytesReceived() const;

private:
    TwoWire &wire_;
    uint8_t address_;

    uint8_t lastI2CError_ = 0;
    size_t lastBytesReceived_ = 0;
};