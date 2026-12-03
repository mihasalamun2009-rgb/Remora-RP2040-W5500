#ifndef MODBUSVFD_H
#define MODBUSVFD_H

#include <cstdint>

#include "hardware/uart.h"

#include "../extern.h"
#include "../module.h"


void createModbusVFD(void);

// Spindle VFD over RS485 Modbus RTU (function 06 write / 03 read)
//
// rxData->setPoint[SP]          commanded rpm, signed (+ forward, - reverse, 0 stop)
// txData->processVariable[PV]   actual rpm (signed with the commanded direction)
// txData->processVariable[PV+1] comms status, 1 = ok, 0 = timeout / CRC errors
//
// update() runs every servo thread cycle and never blocks: each call advances
// a small state machine by at most one step.

class ModbusVFD : public Module
{
	private:

		enum State {
			ST_IDLE,		// waiting for the inter-frame gap, then start the next request
			ST_TX,			// frame is in the UART FIFO, wait for the last stop bit
			ST_RX			// DE low, collecting the reply
		};

		enum Request {
			REQ_WRITE_FREQ,
			REQ_WRITE_CMD,
			REQ_READ_FREQ
		};

		static const uint16_t REG_FREQ_SET 	= 0x1000;	// frequency setpoint, 10000 = Max Freq
		static const uint16_t REG_COMMAND	= 0x2000;	// 1 forward, 2 reverse, 6 stop
		static const uint16_t REG_FREQ_OUT	= 0x7000;	// running frequency, 0.01 Hz

		static const uint16_t CMD_FORWARD	= 1;
		static const uint16_t CMD_REVERSE	= 2;
		static const uint16_t CMD_STOP		= 6;

		static const uint32_t REPLY_TIMEOUT_US = 50000;
		static const int      MAX_ERRORS       = 3;	// consecutive failures before status goes to 0

		uart_inst_t* uart;
		uint dePin;
		uint8_t address;
		float maxFreq;
		int sp, pv;

		State state;
		Request request;
		bool pollPending;		// do a read after every write so the rpm feedback keeps updating

		uint8_t txFrame[8];
		uint8_t rxFrame[8];
		int rxCount;
		int rxExpected;

		uint32_t timestamp;		// start of the current timeout / gap
		uint32_t gapUs;			// Modbus 3.5 character silent interval

		int32_t writtenFreq;	// last value acknowledged by the VFD, -1 = unknown
		int32_t writtenCmd;
		uint16_t pendingValue;	// value in the frame currently on the wire

		int errorCount;
		bool commsOk;
		float actualRpm;

		void startRequest(uint16_t, uint16_t, uint16_t);
		void finishRequest(bool);
		static uint16_t crc16(const uint8_t*, int);

	public:

		ModbusVFD(uart_inst_t*, uint, uint, uint, uint32_t, uint8_t, float, int, int);

		virtual void update(void);
		virtual void slowUpdate(void);
};

#endif
