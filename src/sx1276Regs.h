#ifndef SX1276_REGS_H
#define SX1276_REGS_H

#include "sx1276.h"
#include <stddef.h>
#include <stdint.h>

enum {
	regFifo = 0x00,
	regOpMode = 0x01,
	regFrfMsb = 0x06,
	regFrfMid = 0x07,
	regFrfLsb = 0x08,
	regPaConfig = 0x09,
	regLna = 0x0c,
	regFifoAddrPtr = 0x0d,
	regFifoTxBaseAddr = 0x0e,
	regFifoRxCurrentAddr = 0x10,
	regIrqFlags = 0x12,
	regRxNbBytes = 0x13,
	regHopChannel = 0x1c,
	regModemConfig1 = 0x1d,
	regPreambleMsb = 0x20,
	regPayloadLength = 0x22,
	regModemConfig3 = 0x26,
	regIfFreq1 = 0x2f,
	regDetectOptimize = 0x31,
	regHighBwOptimize1 = 0x36,
	regDetectionThreshold = 0x37,
	regSyncWord = 0x39,
	regHighBwOptimize2 = 0x3a,
	regFskImageCal = 0x3b,
	regDioMapping1 = 0x40,
	regVersion = 0x42,
	sx1276Version = 0x12,
	opModeSleep = 0x00,
	opModeStandby = 0x01,
	opModeTx = 0x03,
	opModeRxContinuous = 0x05,
	irqRxTimeout = 0x80,
	irqRxDone = 0x40,
	irqPayloadCrcError = 0x20,
	irqValidHeader = 0x10,
	irqTxDone = 0x08,
	dio0RxDone = 0x00,
	rxPayloadHasCrc = 0x40,
	dio0TxDone = 0x40,
	opModeLowFrequency = 0x08,
	opModeLoRa = 0x80,
	imageCalAuto = 0x80,
	imageCalStart = 0x40,
	imageCalRunning = 0x20,
	spiAddressMask = 0x7f,
	spiWriteBit = 0x80
};

sx1276Result sx1276ReadRegisters(
	sx1276Device *device, uint8_t address, uint8_t *data, size_t length);
sx1276Result sx1276WriteRegisters(
	sx1276Device *device, uint8_t address, const uint8_t *data, size_t length);

#endif
