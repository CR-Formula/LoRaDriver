#ifndef SX1276_PORT_H
#define SX1276_PORT_H

#include "sx1276.h"
#include "stm32f0xx.h"

struct sx1276Port {
	SPI_TypeDef *spi;
	GPIO_TypeDef *nssPort;
	GPIO_TypeDef *resetPort;
	GPIO_TypeDef *dio0Port;
	uint32_t nssPin;
	uint32_t resetPin;
	uint32_t dio0Pin;
};

void portPrepare(sx1276Port *port);
void portSetReset(sx1276Port *port, bool asserted);
sx1276Result portDelayUs(sx1276Port *port, uint32_t durationUs);
uint32_t portNowMs(const sx1276Port *port);
bool portReadDio0(const sx1276Port *port);
sx1276Result portTransfer(
	sx1276Port *port, uint8_t command, const uint8_t *tx, uint8_t *rx, size_t length);

#endif
