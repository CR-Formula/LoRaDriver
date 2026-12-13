# RFM95W / SX1276 LoRa driver

C11 driver for half-duplex, point-to-point LoRa. The included STM32F0 port
uses LL for SPI and GPIO, SysTick for delays, and `HAL_GetTick()` for timeouts.

## CubeMX setup

1. Clone this repo into `Drivers/lora-rfm95w-driver/` in your CubeMX project.
2. Configure SPI as a full-duplex master, Mode 0, 8-bit, MSB first, software
   NSS, with NSS pulse and hardware CRC disabled. At 48 MHz, prescaler 8 gives 6 MHz.
3. Configure NSS and RESET as outputs initially high and DIO0 as a rising-edge
   EXTI input. The NUCLEO-F091RC example uses PB10/PC2/PC3 for SPI2 SCK/MISO/MOSI.
4. Add these lines after the generated `C_INCLUDES` list and before the compiler
   flags in your project Makefile. Reapply them if CubeMX regenerates the file.

```make
LORA_DIR := Drivers/lora-rfm95w-driver
C_SOURCES += $(LORA_DIR)/src/sx1276.c $(LORA_DIR)/ports/stm32/port.c
C_INCLUDES += -I$(LORA_DIR)/include -I$(LORA_DIR)/ports/stm32
```

## Initialize and listen

Add these definitions to your application. Match the radio settings on both
ends and choose a frequency supported by your module and region.

```c
#include "main.h"
#include "port.h"
#include "sx1276.h"

static sx1276Port port = {
    .spi = SPI2,
    .nssPort = GPIOB,   .nssPin = LL_GPIO_PIN_12,
    .resetPort = GPIOB, .resetPin = LL_GPIO_PIN_1,
    .dio0Port = GPIOB,  .dio0Pin = LL_GPIO_PIN_2
};
static sx1276Device radio = { .port = &port };
static const sx1276Config config = {
    .frequencyHz = 915000000,
    .bandwidth = sx1276Bw500k,
    .spreadingFactor = 7,
    .codingRateDenominator = 5,
    .preambleSymbols = 8,
    .powerDbm = 13,
    .syncWord = 0x12,
    .crc = true
};

void radioInit(void) {
    portPrepare(&port);
    if (sx1276Init(&radio) != sx1276Ok ||
        sx1276Configure(&radio, &config) != sx1276Ok ||
        sx1276StartRx(&radio) != sx1276Ok) {
        Error_Handler();
    }
}
```

Call `radioInit()` after CubeMX initializes GPIO and SPI. Call `radioPoll()`
regularly from the main loop. DIO0 can wake the MCU. Keep SPI calls outside the ISR.

```c
void radioPoll(void) {
    if (radio.state == sx1276Tx) {
        if (sx1276Process(&radio) == sx1276Ok) {
            sx1276StartRx(&radio);
        }
    } else if (radio.state == sx1276Rx) {
        uint8_t packet[255];
        size_t length;
        if (sx1276ReadPacket(&radio, packet, sizeof packet, &length) == sx1276Ok) {
            /* Decode packet[0..length-1] here. */
        }
    }
    if (radio.state == sx1276Error) {
        Error_Handler();
    }
}
```

## Send a packet

Call `radioSend()` once from the foreground while listening. The example sends
three bytes with a 100 ms timeout. Adjust the timeout for your packet airtime.

```c
sx1276Result radioSend(void) {
    const uint8_t data[] = { 'C', 'R', 'F' };
    sx1276Result result = sx1276SetIdle(&radio, sx1276Standby);
    if (result != sx1276Ok) {
        return result;
    }
    return sx1276StartTx(&radio, data, sizeof data, 100);
}
```

Check the return value. On success the FIFO holds the payload and you can reuse
the buffer. Keep calling `radioPoll()` to finish TX and resume listening.
CRC errors discard one packet and leave RX active. After a timeout or SPI
failure, reinitialize and configure the radio before retrying.

Readme written with AI assistance, code written by hand. Referenced: semtech sx1276 implementation (https://github.com/Lora-net/LoRaMac-node)
