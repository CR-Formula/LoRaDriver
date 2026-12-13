#include "port.h"
#include "stm32f0xx_hal.h"
#include "stm32f0xx_ll_gpio.h"
#include "stm32f0xx_ll_spi.h"

#ifdef SX1276_DMA_THRESHOLD
#include "stm32f0xx_ll_bus.h"
#include "stm32f0xx_ll_dma.h"

_Static_assert(SX1276_DMA_THRESHOLD >= 1 && SX1276_DMA_THRESHOLD <= 255,
	"FIFO DMA threshold must be 1 through 255 bytes");
#endif

enum { spiPollLimit = 4096 };

#ifdef SX1276_DMA_THRESHOLD
static void prepareDma(void) {
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1);
	LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_4);
	LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_5);
	LL_DMA_SetPeriphRequest(DMA1, LL_DMA_CHANNEL_4, LL_DMA_REQUEST_0);
	LL_DMA_SetPeriphRequest(DMA1, LL_DMA_CHANNEL_5, LL_DMA_REQUEST_0);
}
#endif

void portPrepare(sx1276Port *port) {
	LL_GPIO_SetOutputPin(port->nssPort, port->nssPin);
	portSetReset(port, false);
	LL_SPI_SetRxFIFOThreshold(port->spi, LL_SPI_RX_FIFO_TH_QUARTER);
	LL_SPI_Enable(port->spi);
#ifdef SX1276_DMA_THRESHOLD
	if (port->spi == SPI2) {
		prepareDma();
	}
#endif
}

void portSetReset(sx1276Port *port, bool asserted) {
	if (asserted) {
		LL_GPIO_ResetOutputPin(port->resetPort, port->resetPin);
	}
	LL_GPIO_SetPinMode(port->resetPort, port->resetPin,
		asserted ? LL_GPIO_MODE_OUTPUT : LL_GPIO_MODE_INPUT);
}

sx1276Result portDelayUs(sx1276Port *port, uint32_t durationUs) {
	(void)port;
	uint32_t remaining = (SystemCoreClock / 1000000u) * durationUs;
	uint32_t period = SysTick->LOAD + 1u;
	uint32_t previous = SysTick->VAL;
	uint32_t budget = remaining + 1u;
	while (remaining && budget--) {
		uint32_t current = SysTick->VAL;
		uint32_t elapsed = previous - current;
		if (current > previous) {
			elapsed += period;
		}
		if (elapsed >= remaining) {
			return sx1276Ok;
		}
		remaining -= elapsed;
		previous = current;
	}
	return remaining ? sx1276Timeout : sx1276Ok;
}

uint32_t portNowMs(const sx1276Port *port) {
	(void)port;
	return HAL_GetTick();
}

bool portReadDio0(const sx1276Port *port) {
	return LL_GPIO_IsInputPinSet(port->dio0Port, port->dio0Pin) != 0;
}

static sx1276Result waitForSpi(SPI_TypeDef *spi, uint32_t mask, uint32_t expected) {
	for (unsigned i = 0; i < spiPollLimit; ++i) {
		uint32_t status = spi->SR;
		if (status & (SPI_SR_OVR | SPI_SR_MODF)) {
			return sx1276SpiError;
		}
		if ((status & mask) == expected) {
			return sx1276Ok;
		}
	}
	return sx1276Timeout;
}

static sx1276Result exchange(SPI_TypeDef *spi, uint8_t out, uint8_t *in) {
	sx1276Result result = waitForSpi(spi, SPI_SR_TXE, SPI_SR_TXE);
	if (result != sx1276Ok) {
		return result;
	}
	LL_SPI_TransmitData8(spi, out);
	result = waitForSpi(spi, SPI_SR_RXNE, SPI_SR_RXNE);
	if (result == sx1276Ok) {
		*in = LL_SPI_ReceiveData8(spi);
	}
	return result;
}

#ifdef SX1276_DMA_THRESHOLD
static sx1276Result exchangeDma(SPI_TypeDef *spi, const uint8_t *tx, uint8_t *rx, size_t length) {
	const uint8_t zero = 0;
	uint8_t discard;
	DMA1->IFCR = DMA_IFCR_CGIF4 | DMA_IFCR_CGIF5;
	DMA1_Channel4->CPAR = (uint32_t)(uintptr_t)&spi->DR;
	DMA1_Channel5->CPAR = (uint32_t)(uintptr_t)&spi->DR;
	DMA1_Channel4->CMAR = (uint32_t)(uintptr_t)(rx ? rx : &discard);
	DMA1_Channel5->CMAR = (uint32_t)(uintptr_t)(tx ? tx : &zero);
	DMA1_Channel4->CNDTR = (uint32_t)length;
	DMA1_Channel5->CNDTR = (uint32_t)length;
	DMA1_Channel4->CCR = DMA_CCR_PL_1 | (rx ? DMA_CCR_MINC : 0);
	DMA1_Channel5->CCR = DMA_CCR_DIR | (tx ? DMA_CCR_MINC : 0);

	__DMB();
	LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_4);
	LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_5);
	LL_SPI_EnableDMAReq_RX(spi);
	LL_SPI_EnableDMAReq_TX(spi);

	const uint32_t done = DMA_ISR_TCIF4 | DMA_ISR_TCIF5;
	sx1276Result result = sx1276Timeout;
	for (unsigned i = 0; i < 32768; ++i) {
		uint32_t status = DMA1->ISR;
		if ((status & (DMA_ISR_TEIF4 | DMA_ISR_TEIF5)) ||
			(spi->SR & (SPI_SR_OVR | SPI_SR_MODF))) {
			result = sx1276SpiError;
			break;
		}
		if ((status & done) == done) {
			result = sx1276Ok;
			break;
		}
	}

	LL_SPI_DisableDMAReq_TX(spi);
	LL_SPI_DisableDMAReq_RX(spi);
	LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_5);
	LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_4);
	DMA1->IFCR = DMA_IFCR_CGIF4 | DMA_IFCR_CGIF5;
	__DMB();
	return result;
}
#endif

static sx1276Result transferPayload(
	SPI_TypeDef *spi, uint8_t command, const uint8_t *tx, uint8_t *rx, size_t length) {
#ifdef SX1276_DMA_THRESHOLD
	if (spi == SPI2 && !(command & 0x7f) && length >= SX1276_DMA_THRESHOLD && length <= 255) {
		return exchangeDma(spi, tx, rx, length);
	}
#else
	(void)command;
#endif
	uint8_t discard;
	for (size_t i = 0; i < length; ++i) {
		sx1276Result result = exchange(spi, tx ? tx[i] : 0, rx ? &rx[i] : &discard);
		if (result != sx1276Ok) {
			return result;
		}
	}
	return sx1276Ok;
}

sx1276Result portTransfer(
	sx1276Port *port, uint8_t command, const uint8_t *tx, uint8_t *rx, size_t length) {
	SPI_TypeDef *spi = port->spi;
	uint8_t discard;
	LL_GPIO_ResetOutputPin(port->nssPort, port->nssPin);
	sx1276Result result = exchange(spi, command, &discard);
	if (result == sx1276Ok) {
		result = transferPayload(spi, command, tx, rx, length);
	}
	if (result == sx1276Ok) {
		result = waitForSpi(spi, SPI_SR_BSY, 0);
	}
	if (result != sx1276Ok) {
		LL_SPI_Disable(spi);
	}
	LL_GPIO_SetOutputPin(port->nssPort, port->nssPin);
	if (result != sx1276Ok) {
		for (unsigned i = 0; i < 4 && LL_SPI_IsActiveFlag_RXNE(spi); ++i) {
			(void)LL_SPI_ReceiveData8(spi);
		}
		LL_SPI_ClearFlag_OVR(spi);
		if (LL_SPI_IsActiveFlag_MODF(spi)) {
			LL_SPI_ClearFlag_MODF(spi);
			LL_SPI_SetMode(spi, LL_SPI_MODE_MASTER);
		}
		LL_SPI_Enable(spi);
	}
	return result;
}
