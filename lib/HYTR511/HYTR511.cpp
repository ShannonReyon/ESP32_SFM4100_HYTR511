#include "HYTR511.h"

namespace
{
constexpr uint8_t READ_COMMAND = 0x40;
constexpr size_t RESPONSE_BYTES = 8;

// Provisional acceptance limits from the supplied R411 datasheet.
// These are not independently verified R511 specifications.
constexpr float MIN_TEMPERATURE_C = -80.0f;
constexpr float MAX_TEMPERATURE_C = 50.0f;
constexpr float MIN_HUMIDITY_PERCENT = 0.0f;
constexpr float MAX_HUMIDITY_PERCENT = 100.0f;
}

HYTR511::HYTR511(TwoWire &wire, uint8_t address)
    : wire_(wire), address_(address)
{
}

int32_t HYTR511::decodeSignedLE32(const uint8_t *bytes)
{
    const uint32_t bits =
        static_cast<uint32_t>(bytes[0]) |
        (static_cast<uint32_t>(bytes[1]) << 8) |
        (static_cast<uint32_t>(bytes[2]) << 16) |
        (static_cast<uint32_t>(bytes[3]) << 24);

    const int64_t value =
        (bits & 0x80000000UL)
            ? static_cast<int64_t>(bits) - 4294967296LL
            : static_cast<int64_t>(bits);

    return static_cast<int32_t>(value);
}

HYTR511::Status HYTR511::read(Measurement &measurement)
{
    lastI2CError_ = 0;
    lastBytesReceived_ = 0;

    // Select the measurement data.
    wire_.beginTransmission(address_);
    wire_.write(READ_COMMAND);

    // Keep the transaction open for a repeated START.
    lastI2CError_ = wire_.endTransmission(false);

    if (lastI2CError_ != 0)
    {
        return Status::CommandError;
    }

    // Receive eight bytes, then send STOP.
    lastBytesReceived_ =
        wire_.requestFrom(address_, RESPONSE_BYTES, true);

    if (lastBytesReceived_ != RESPONSE_BYTES ||
        wire_.available() != static_cast<int>(RESPONSE_BYTES))
    {
        while (wire_.available())
        {
            wire_.read();
        }

        return Status::ReadError;
    }

    uint8_t data[RESPONSE_BYTES];

    for (size_t i = 0; i < RESPONSE_BYTES; ++i)
    {
        data[i] = static_cast<uint8_t>(wire_.read());
    }

    // Prepare a candidate result without changing the caller's output.
    Measurement candidate{};

    candidate.humidityRaw = decodeSignedLE32(&data[0]);
    candidate.temperatureRaw = decodeSignedLE32(&data[4]);

    candidate.humidityPercent =
        static_cast<float>(candidate.humidityRaw) / 256.0f;

    candidate.temperatureC =
        static_cast<float>(candidate.temperatureRaw) / 256.0f;

    if (candidate.temperatureC < MIN_TEMPERATURE_C ||
        candidate.temperatureC > MAX_TEMPERATURE_C ||
        candidate.humidityPercent < MIN_HUMIDITY_PERCENT ||
        candidate.humidityPercent > MAX_HUMIDITY_PERCENT)
    {
        return Status::RangeError;
    }

    // Publish only after all checks pass.
    measurement = candidate;

    return Status::Ok;
}

uint8_t HYTR511::lastI2CError() const
{
    return lastI2CError_;
}

size_t HYTR511::lastBytesReceived() const
{
    return lastBytesReceived_;
}