#ifndef SX1276_H
#define SX1276_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct sx1276Port sx1276Port;

typedef enum {
	sx1276Ok,
	sx1276InvalidArgument,
	sx1276SpiError,
	sx1276Timeout,
	sx1276InvalidState,
	sx1276UnexpectedVersion,
	sx1276Pending,
	sx1276CrcError,
	sx1276BufferTooSmall,
	sx1276UnexpectedLength
} sx1276Result;

typedef enum {
	sx1276Uninitialized,
	sx1276Sleep,
	sx1276Standby,
	sx1276Tx,
	sx1276Rx,
	sx1276Error
} sx1276State;

typedef enum {
	sx1276Bw7k8,
	sx1276Bw10k4,
	sx1276Bw15k6,
	sx1276Bw20k8,
	sx1276Bw31k2,
	sx1276Bw41k7,
	sx1276Bw62k5,
	sx1276Bw125k,
	sx1276Bw250k,
	sx1276Bw500k
} sx1276Bandwidth;

typedef struct {
	uint32_t frequencyHz;
	sx1276Bandwidth bandwidth;
	uint16_t preambleSymbols;
	uint8_t spreadingFactor;
	uint8_t codingRateDenominator;
	uint8_t powerDbm;
	uint8_t syncWord;
	uint8_t fixedLength;
	bool implicitHeader;
	bool crc;
} sx1276Config;

typedef struct {
	sx1276Port *port;
	sx1276State state;
	uint8_t standbyMode;
	uint8_t fixedLength;
	uint8_t txFrequency[3];
	uint8_t rxFrequency[3];
	bool configured;
	bool txMapped;
	bool rxOffsetConfigured;
	bool rxOffsetActive;
	bool implicitHeader;
	bool requireExplicitCrc;
	uint32_t txStartedMs;
	uint32_t txTimeoutMs;
} sx1276Device;

sx1276Result sx1276Init(sx1276Device *device);
sx1276Result sx1276Configure(sx1276Device *device, const sx1276Config *config);

sx1276Result sx1276StartTx(
	sx1276Device *device, const uint8_t *data, size_t length, uint32_t timeoutMs);
sx1276Result sx1276Process(sx1276Device *device);
sx1276Result sx1276StartRx(sx1276Device *device);
sx1276Result sx1276ReadPacket(sx1276Device *device, uint8_t *data, size_t capacity, size_t *length);
sx1276Result sx1276SetIdle(sx1276Device *device, sx1276State state);

#endif
