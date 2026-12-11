#pragma once

#include <Arduino.h>
#include <Wire.h>

class HYTR511
{
public:
    struct Measurement
    {
        int32_t temperatureRaw;
        int32_t humidityRaw;
        float temperatureC;
        float humidityPercent;
    };

    enum class Status
    {
        Ok,
        CommandError,
        ReadError,
        RangeError
    };

    explicit HYTR511(TwoWire &wire, uint8_t address = 0x28);

    // Updates measurement only when the read and range checks succeed.
    Status read(Measurement &measurement);

    uint8_t lastI2CError() const;
    size_t lastBytesReceived() const;

private:
    static int32_t decodeSignedLE32(const uint8_t *bytes);

    TwoWire &wire_;
    uint8_t address_;

    uint8_t lastI2CError_ = 0;
    size_t lastBytesReceived_ = 0;
};