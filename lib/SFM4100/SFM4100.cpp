#include "SFM4100.h"

namespace
{
constexpr uint8_t MEASURE_COMMAND = 0xF1;
constexpr size_t RESPONSE_BYTES = 3;

// SFM4100 CRC-8: initial value 0x00, polynomial 0x31.
// Process the measurement bytes in their received order.
uint8_t calculateCrc(const uint8_t *data, size_t length)
{
    uint8_t crc = 0x00;

    for (size_t byteIndex = 0; byteIndex < length; ++byteIndex)
    {
        crc ^= data[byteIndex];

        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            if ((crc & 0x80U) != 0)
            {
                crc = static_cast<uint8_t>((crc << 1) ^ 0x31U);
            }
            else
            {
                crc = static_cast<uint8_t>(crc << 1);
            }
        }
    }

    return crc;
}
}

SFM4100::SFM4100(TwoWire &wire, uint8_t address)
    : wire_(wire), address_(address)
{
}

SFM4100::Status SFM4100::read(Measurement &measurement)
{
    lastI2CError_ = 0;
    lastBytesReceived_ = 0;

    // Select the measurement command.
    wire_.beginTransmission(address_);
    wire_.write(MEASURE_COMMAND);
    lastI2CError_ = wire_.endTransmission();

    if (lastI2CError_ != 0)
    {
        return Status::CommandError;
    }

    // Read the two measurement bytes and their CRC byte.
    lastBytesReceived_ =
        wire_.requestFrom(address_, RESPONSE_BYTES);

    if (lastBytesReceived_ != RESPONSE_BYTES ||
        wire_.available() != static_cast<int>(RESPONSE_BYTES))
    {
        while (wire_.available())
        {
            wire_.read();
        }

        return Status::ReadError;
    }

    uint8_t data[2];
    data[0] = static_cast<uint8_t>(wire_.read()); // MSB
    data[1] = static_cast<uint8_t>(wire_.read()); // LSB

    const uint8_t receivedCrc =
        static_cast<uint8_t>(wire_.read());

    const uint8_t calculatedCrc = calculateCrc(data, 2);

    if (calculatedCrc != receivedCrc)
    {
        return Status::CrcError;
    }

    
    const uint16_t bits =
        (static_cast<uint16_t>(data[0]) << 8) | data[1];

    const int32_t raw =
        (bits & 0x8000U) ? static_cast<int32_t>(bits) - 65536
                         : static_cast<int32_t>(bits);

    measurement.raw = raw;
    measurement.flowSlm = static_cast<float>(raw) / 1000.0f;

    return Status::Ok;
}

uint8_t SFM4100::lastI2CError() const
{
    return lastI2CError_;
}

size_t SFM4100::lastBytesReceived() const
{
    return lastBytesReceived_;
}