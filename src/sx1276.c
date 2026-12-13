#include "sx1276Regs.h"
#include "port.h"
#include <stdbool.h>

enum { resetPulseUs = 100, resetRecoveryUs = 5000 };

static bool validRange(const sx1276Device *device, uint8_t address, size_t length) {
	return address != regFifo && device && device->port && address <= spiAddressMask &&
		length > 0 && length <= (size_t)(spiAddressMask + 1 - address);
}

sx1276Result sx1276ReadRegisters(
	sx1276Device *device, uint8_t address, uint8_t *data, size_t length) {
	if (!data || !validRange(device, address, length)) {
		return sx1276InvalidArgument;
	}

	return portTransfer(device->port, address, NULL, data, length);
}

sx1276Result sx1276WriteRegisters(
	sx1276Device *device, uint8_t address, const uint8_t *data, size_t length) {
	if (!data || !validRange(device, address, length)) {
		return sx1276InvalidArgument;
	}

	return portTransfer(device->port, address | spiWriteBit, data, NULL, length);
}

static sx1276Result enterLoRaStandby(sx1276Device *device) {
	uint8_t version;
	sx1276Result result = sx1276ReadRegisters(device, regVersion, &version, 1);
	if (result != sx1276Ok) {
		return result;
	}
	if (version != sx1276Version) {
		return sx1276UnexpectedVersion;
	}

	const uint8_t modes[] = { opModeLowFrequency | opModeSleep,
		opModeLoRa | opModeLowFrequency | opModeSleep,
		opModeLoRa | opModeLowFrequency | opModeStandby };
	for (size_t i = 0; i < sizeof modes; ++i) {
		result = sx1276WriteRegisters(device, regOpMode, &modes[i], 1);
		if (result != sx1276Ok) {
			return result;
		}
	}
	return sx1276Ok;
}

sx1276Result sx1276Init(sx1276Device *device) {
	if (!device || !device->port) {
		return sx1276InvalidArgument;
	}
	if (device->state == sx1276Tx || device->state == sx1276Rx) {
		return sx1276InvalidState;
	}

	device->configured = false;
	device->txMapped = false;
	portSetReset(device->port, true);
	sx1276Result result = portDelayUs(device->port, resetPulseUs);
	portSetReset(device->port, false);
	if (result == sx1276Ok) {
		result = portDelayUs(device->port, resetRecoveryUs);
	}
	if (result == sx1276Ok) {
		result = enterLoRaStandby(device);
	}
	device->state = result == sx1276Ok ? sx1276Standby : sx1276Error;
	return result;
}

static const uint32_t bandwidthHz[] = { 7810, 10420, 15620, 20830, 31250, 41670, 62500, 125000,
	250000, 500000 };

static bool validConfig(const sx1276Config *config) {
	bool lowBand = config->frequencyHz >= 410000000 && config->frequencyHz <= 525000000;
	bool highBand = config->frequencyHz >= 862000000 && config->frequencyHz <= 1020000000;
	return (lowBand || highBand) && (unsigned)config->bandwidth <= sx1276Bw500k &&
		config->spreadingFactor >= 6 && config->spreadingFactor <= 12 &&
		config->codingRateDenominator >= 5 && config->codingRateDenominator <= 8 &&
		config->powerDbm >= 2 && config->powerDbm <= 17 && config->preambleSymbols >= 6 &&
		(!config->implicitHeader || config->fixedLength) &&
		(config->spreadingFactor != 6 || config->implicitHeader);
}

static void encodeFrequency(uint32_t frequencyHz, uint8_t bytes[3]) {
	/* 2^19 / 32 MHz reduces to 256 / 15625. Split before scaling to fit in 32 bits. */
	uint32_t whole = frequencyHz / 15625u;
	uint32_t remainder = frequencyHz % 15625u;
	uint32_t frf = whole * 256u + (remainder * 256u + 7812u) / 15625u;
	bytes[0] = (uint8_t)(frf >> 16);
	bytes[1] = (uint8_t)(frf >> 8);
	bytes[2] = (uint8_t)frf;
}

static sx1276Result writeRegister(sx1276Device *device, uint8_t address, uint8_t value) {
	return sx1276WriteRegisters(device, address, &value, 1);
}

static sx1276Result calibrateReceiver(sx1276Device *device, uint8_t band) {
	sx1276Result result = writeRegister(device, regOpMode, band | opModeLoRa | opModeSleep);
	if (result == sx1276Ok) {
		result = writeRegister(device, regOpMode, band | opModeSleep);
	}
	if (result == sx1276Ok) {
		result = writeRegister(device, regPaConfig, 0);
	}
	if (result == sx1276Ok) {
		result = sx1276WriteRegisters(device, regFrfMsb, device->txFrequency, 3);
	}
	if (result == sx1276Ok) {
		result = writeRegister(device, regOpMode, band | opModeStandby);
	}
	uint8_t imageCal;
	if (result == sx1276Ok) {
		result = sx1276ReadRegisters(device, regFskImageCal, &imageCal, 1);
	}
	if (result == sx1276Ok) {
		imageCal =
			(uint8_t)((imageCal & ~(imageCalAuto | imageCalRunning)) | imageCalStart);
		result = writeRegister(device, regFskImageCal, imageCal);
	}
	if (result != sx1276Ok) {
		return result;
	}

	for (unsigned elapsedMs = 0; elapsedMs <= 25; ++elapsedMs) {
		result = sx1276ReadRegisters(device, regFskImageCal, &imageCal, 1);
		if (result != sx1276Ok) {
			return result;
		}
		if (!(imageCal & imageCalRunning)) {
			return writeRegister(device, regOpMode, band | opModeSleep);
		}
		if (elapsedMs < 25) {
			result = portDelayUs(device->port, 1000);
			if (result != sx1276Ok) {
				return result;
			}
		}
	}
	return sx1276Timeout;
}

static sx1276Result configureModem(sx1276Device *device, const sx1276Config *config) {
	unsigned bw = (unsigned)config->bandwidth;
	bool sf6 = config->spreadingFactor == 6;
	bool wide = bw == sx1276Bw500k;
	bool lowBand = config->frequencyHz < 862000000;
	uint8_t band = lowBand ? opModeLowFrequency : 0;
	uint8_t mode = opModeLoRa | band;
	uint8_t modem[] = { (uint8_t)((bw << 4) | ((config->codingRateDenominator - 4u) << 1) |
				    (config->implicitHeader ? 1u : 0u)),
		(uint8_t)((config->spreadingFactor << 4) | (config->crc ? 4 : 0)), 0x64,
		(uint8_t)(config->preambleSymbols >> 8), (uint8_t)config->preambleSymbols,
		config->fixedLength ? config->fixedLength : 1 };
	bool slowSymbols = (1000u << config->spreadingFactor) > 16u * bandwidthHz[bw];
	uint32_t offset = bw <= sx1276Bw41k7 ? bandwidthHz[bw] : 0;

	device->rxOffsetConfigured = offset != 0;
	encodeFrequency(config->frequencyHz, device->txFrequency);
	encodeFrequency(config->frequencyHz + offset, device->rxFrequency);

	sx1276Result result = calibrateReceiver(device, band);
	if (result == sx1276Ok) {
		result = writeRegister(device, regOpMode, mode | opModeSleep);
	}
	uint8_t detectOptimize;
	if (result == sx1276Ok) {
		result = sx1276ReadRegisters(device, regDetectOptimize, &detectOptimize, 1);
	}
	if (result != sx1276Ok) {
		return result;
	}
	detectOptimize = (uint8_t)((detectOptimize & 0x78) | (wide ? 0x80 : 0) | (sf6 ? 5 : 3));

	const uint8_t fifoBases[] = { 0, 0 };
	result = sx1276WriteRegisters(device, regFifoTxBaseAddr, fifoBases, sizeof fifoBases);
	if (result == sx1276Ok) {
		result = sx1276WriteRegisters(device, regModemConfig1, modem, sizeof modem);
	}
	if (result != sx1276Ok) {
		return result;
	}

	const struct {
		uint8_t address;
		uint8_t value;
	} settings[] = {
		{ regPaConfig, (uint8_t)(0x80 | (config->powerDbm - 2)) },
		{ regLna, 0x23 },
		{ regModemConfig3, slowSymbols ? 0x0c : 0x04 },
		{ regDetectOptimize, detectOptimize },
		{ regHighBwOptimize1, wide ? 2 : 3 },
		{ regDetectionThreshold, sf6 ? 0x0c : 0x0a },
		{ regSyncWord, config->syncWord },
	};
	for (size_t i = 0; i < sizeof settings / sizeof *settings; ++i) {
		result = writeRegister(device, settings[i].address, settings[i].value);
		if (result != sx1276Ok) {
			return result;
		}
	}

	if (wide) {
		result = writeRegister(device, regHighBwOptimize2, lowBand ? 0x7f : 0x64);
	} else {
		uint8_t ifSettings[] = { 0x40, 0 };
		if (offset) {
			ifSettings[0] = bw == sx1276Bw7k8 ? 0x48 : 0x44;
		}
		result = sx1276WriteRegisters(device, regIfFreq1, ifSettings, sizeof ifSettings);
	}
	if (result != sx1276Ok) {
		return result;
	}
	device->standbyMode = mode | opModeStandby;
	return writeRegister(device, regOpMode, device->standbyMode);
}

sx1276Result sx1276Configure(sx1276Device *device, const sx1276Config *config) {
	if (!device || !device->port || !config || !validConfig(config)) {
		return sx1276InvalidArgument;
	}
	if (device->state != sx1276Standby) {
		return sx1276InvalidState;
	}

	sx1276Result result = configureModem(device, config);
	device->configured = result == sx1276Ok;
	if (device->configured) {
		device->fixedLength = config->fixedLength;
		device->rxOffsetActive = false;
		device->implicitHeader = config->implicitHeader;
		device->requireExplicitCrc = config->crc && !config->implicitHeader;
	} else {
		device->state = sx1276Error;
	}
	return result;
}

static sx1276Result failOperation(sx1276Device *device, sx1276Result result) {
	device->state = sx1276Error;
	device->configured = false;
	return result;
}

static sx1276Result selectFrequency(sx1276Device *device, bool receiving) {
	bool useOffset = device->rxOffsetConfigured && receiving;
	if (device->rxOffsetActive == useOffset) {
		return sx1276Ok;
	}
	sx1276Result result = sx1276WriteRegisters(
		device, regFrfMsb, useOffset ? device->rxFrequency : device->txFrequency, 3);
	if (result == sx1276Ok) {
		device->rxOffsetActive = useOffset;
	}
	return result;
}

static sx1276Result mapDio0(sx1276Device *device, bool transmitting) {
	if (transmitting == device->txMapped) {
		return sx1276Ok;
	}
	sx1276Result result =
		writeRegister(device, regDioMapping1, transmitting ? dio0TxDone : dio0RxDone);
	if (result == sx1276Ok) {
		device->txMapped = transmitting;
	}
	return result;
}

sx1276Result sx1276StartTx(
	sx1276Device *device, const uint8_t *data, size_t length, uint32_t timeoutMs) {
	if (!device || !device->port || !data || !length || length > UINT8_MAX || !timeoutMs ||
		timeoutMs > INT32_MAX) {
		return sx1276InvalidArgument;
	}
	if (device->state != sx1276Standby || !device->configured) {
		return sx1276InvalidState;
	}
	if (device->fixedLength && length != device->fixedLength) {
		return sx1276InvalidArgument;
	}

	sx1276Result result = selectFrequency(device, false);
	if (result == sx1276Ok) {
		result = mapDio0(device, true);
	}
	if (result == sx1276Ok && !device->fixedLength) {
		result = writeRegister(device, regPayloadLength, (uint8_t)length);
	}
	if (result == sx1276Ok) {
		result = writeRegister(device, regFifoAddrPtr, 0);
	}
	if (result == sx1276Ok) {
		result = portTransfer(device->port, spiWriteBit | regFifo, data, NULL, length);
	}
	if (result == sx1276Ok) {
		result = writeRegister(
			device, regOpMode, (uint8_t)((device->standbyMode & 0xf8) | opModeTx));
	}
	if (result != sx1276Ok) {
		return failOperation(device, result);
	}
	device->txStartedMs = portNowMs(device->port);
	device->txTimeoutMs = timeoutMs;
	device->state = sx1276Tx;
	return sx1276Ok;
}

sx1276Result sx1276Process(sx1276Device *device) {
	if (!device || !device->port) {
		return sx1276InvalidArgument;
	}
	if (device->state != sx1276Tx) {
		return sx1276InvalidState;
	}
	bool expired = portNowMs(device->port) - device->txStartedMs >= device->txTimeoutMs;
	if (expired || portReadDio0(device->port)) {
		uint8_t flags;
		sx1276Result result = sx1276ReadRegisters(device, regIrqFlags, &flags, 1);
		if (result != sx1276Ok) {
			return failOperation(device, result);
		}
		if (flags & irqTxDone) {
			result = writeRegister(device, regIrqFlags, irqTxDone);
			if (result != sx1276Ok) {
				return failOperation(device, result);
			}
			device->state = sx1276Standby;
			return sx1276Ok;
		}
	}

	if (!expired) {
		return sx1276Pending;
	}
	sx1276Result result = writeRegister(device, regOpMode, device->standbyMode);
	return failOperation(device, result == sx1276Ok ? sx1276Timeout : result);
}

sx1276Result sx1276SetIdle(sx1276Device *device, sx1276State state) {
	if (!device || !device->port || (state != sx1276Sleep && state != sx1276Standby)) {
		return sx1276InvalidArgument;
	}
	if (!device->configured || device->state == sx1276Tx) {
		return sx1276InvalidState;
	}
	if (device->state == state) {
		return sx1276Ok;
	}
	uint8_t mode = state == sx1276Sleep ? device->standbyMode & 0xf8 : device->standbyMode;
	sx1276Result result = writeRegister(device, regOpMode, mode);
	if (result != sx1276Ok) {
		return failOperation(device, result);
	}
	device->state = state;
	return sx1276Ok;
}

static const uint8_t rxIrqs = irqRxTimeout | irqRxDone | irqPayloadCrcError | irqValidHeader;

sx1276Result sx1276StartRx(sx1276Device *device) {
	if (!device || !device->port) {
		return sx1276InvalidArgument;
	}
	if (device->state != sx1276Standby || !device->configured) {
		return sx1276InvalidState;
	}
	sx1276Result result = selectFrequency(device, true);
	if (result == sx1276Ok) {
		result = writeRegister(device, regIrqFlags, rxIrqs);
	}
	if (result == sx1276Ok) {
		result = mapDio0(device, false);
	}
	if (result == sx1276Ok) {
		uint8_t mode = (uint8_t)((device->standbyMode & 0xf8) | opModeRxContinuous);
		result = writeRegister(device, regOpMode, mode);
	}
	if (result != sx1276Ok) {
		return failOperation(device, result);
	}
	device->state = sx1276Rx;
	return sx1276Ok;
}

sx1276Result sx1276ReadPacket(
	sx1276Device *device, uint8_t *data, size_t capacity, size_t *length) {
	if (!device || !device->port || !data || !length) {
		return sx1276InvalidArgument;
	}
	*length = 0;
	if (device->state != sx1276Rx) {
		return sx1276InvalidState;
	}
	if (!portReadDio0(device->port)) {
		return sx1276Pending;
	}

	enum { fifoStart, irqMask, irqFlags, rxCount, statusSize };
	uint8_t status[statusSize];
	sx1276Result result =
		sx1276ReadRegisters(device, regFifoRxCurrentAddr, status, sizeof status);
	if (result != sx1276Ok) {
		return failOperation(device, result);
	}
	if (!(status[irqFlags] & irqRxDone)) {
		return sx1276Pending;
	}
	result = writeRegister(device, regIrqFlags, status[irqFlags] & rxIrqs);
	if (result != sx1276Ok) {
		return failOperation(device, result);
	}
	if (status[irqFlags] & irqPayloadCrcError) {
		return sx1276CrcError;
	}
	if (device->requireExplicitCrc) {
		uint8_t header;
		result = sx1276ReadRegisters(device, regHopChannel, &header, 1);
		if (result != sx1276Ok) {
			return failOperation(device, result);
		}
		if (!(header & rxPayloadHasCrc)) {
			return sx1276CrcError;
		}
	}

	uint8_t count = device->implicitHeader ? device->fixedLength : status[rxCount];
	if (!count || (device->fixedLength && device->fixedLength != count)) {
		return sx1276UnexpectedLength;
	}
	if (count > capacity) {
		*length = count;
		return sx1276BufferTooSmall;
	}
	result = writeRegister(device, regFifoAddrPtr, status[fifoStart]);
	if (result == sx1276Ok) {
		result = portTransfer(device->port, regFifo, NULL, data, count);
	}
	if (result != sx1276Ok) {
		return failOperation(device, result);
	}
	*length = count;
	return sx1276Ok;
}
