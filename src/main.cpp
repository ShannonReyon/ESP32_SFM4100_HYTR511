#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>

#include "SFM4100.h"
#include "HYTR511.h"

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr uint32_t I2C_FREQ = 10000;
constexpr uint32_t SAMPLE_DELAY_MS = 1000;

// Both drivers use the same I2C controller.
SFM4100 flowSensor(Wire, 0x01);
HYTR511 hytSensor(Wire, 0x28);

void setup()
{
    Serial.begin(115200);
    delay(1000);

    // Initialize the shared bus only once.
    if (!Wire.begin(SDA_PIN, SCL_PIN, I2C_FREQ))
    {
        Serial.println("Failed to initialize I2C.");

        while (true)
        {
            delay(1000);
        }
    }

    // Temporary internal pull-ups.
    gpio_pullup_en(static_cast<gpio_num_t>(SDA_PIN));
    gpio_pullup_en(static_cast<gpio_num_t>(SCL_PIN));

    Wire.setTimeOut(50);

    Serial.println();
    Serial.println("==============================");
    Serial.println("SFM4100 + HYT.R511 Combined Test");
    Serial.println("SDA: 21, SCL: 22, Clock: 10 kHz");
    Serial.println("==============================");
}

void loop()
{
    SFM4100::Measurement flow{};
    HYTR511::Measurement hyt{};

    // Sequential acquisition: one complete transaction sequence
    // finishes before the next sensor is accessed.
    const SFM4100::Status flowStatus = flowSensor.read(flow);
    const HYTR511::Status hytStatus = hytSensor.read(hyt);

    // Report flow or its error.
    switch (flowStatus)
    {
    case SFM4100::Status::Ok:
        Serial.printf("Flow: %.3f slm [CRC OK]", flow.flowSlm);
        break;

    case SFM4100::Status::CommandError:
        Serial.printf(
            "Flow: ERROR [command, I2C=%u]",
            static_cast<unsigned>(flowSensor.lastI2CError()));
        break;

    case SFM4100::Status::ReadError:
        Serial.printf(
            "Flow: ERROR [read, bytes=%u/3]",
            static_cast<unsigned>(flowSensor.lastBytesReceived()));
        break;

    case SFM4100::Status::CrcError:
        Serial.print("Flow: ERROR [CRC mismatch]");
        break;
    }

    Serial.print(" | ");

    // Report temperature/humidity or their error.
    switch (hytStatus)
    {
    case HYTR511::Status::Ok:
        Serial.printf(
            "Temperature: %.2f C | Humidity: %.2f %%RH",
            hyt.temperatureC,
            hyt.humidityPercent);
        break;

    case HYTR511::Status::CommandError:
        Serial.printf(
            "HYT: ERROR [command, I2C=%u]",
            static_cast<unsigned>(hytSensor.lastI2CError()));
        break;

    case HYTR511::Status::ReadError:
        Serial.printf(
            "HYT: ERROR [read, bytes=%u/8]",
            static_cast<unsigned>(hytSensor.lastBytesReceived()));
        break;

    case HYTR511::Status::RangeError:
        Serial.print("HYT: ERROR [outside configured T/RH limits]");
        break;
    }

    Serial.println();
    delay(SAMPLE_DELAY_MS);
}