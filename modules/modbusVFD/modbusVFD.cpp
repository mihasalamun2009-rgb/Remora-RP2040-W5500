#include "modbusVFD.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>

#include "hardware/gpio.h"
#include "hardware/timer.h"

/***********************************************************************
                MODULE CONFIGURATION AND CREATION FROM JSON
************************************************************************/

// Accepts "GP8", "GP08" or "GP27". Returns -1 if missing or malformed.
static int parseGpio(const char* name)
{
    if (name == nullptr || strncmp(name, "GP", 2) != 0) return -1;

    char* end;
    long n = strtol(name + 2, &end, 10);
    if (end == name + 2 || *end != '\0' || n < 0 || n > 29) return -1;

    return (int)n;
}

void createModbusVFD()
{
    const char* comment = module["Comment"] | "";
    printf("\n%s\n", comment);

    int txPin = parseGpio(module["TX Pin"] | "GP8");
    int rxPin = parseGpio(module["RX Pin"] | "GP9");
    int dePin = parseGpio(module["DE Pin"] | "GP27");
    uint32_t baud = module["Baud"] | 19200;
    int address = module["Address"] | 1;
    float maxFreq = module["Max Freq"] | 400.0f;
    int sp = module["SP"] | 0;
    int pv = module["PV"] | 0;

    if (txPin < 0 || rxPin < 0 || dePin < 0)
    {
        printf("Error - Modbus VFD: invalid TX, RX or DE pin name\n");
        return;
    }

    // RP2040 UART pin mux: TX on GPIO 4n, RX on 4n+1;
    // UART0 on GP0/1, 12/13, 16/17, 28/29 and UART1 on GP4/5, 8/9, 20/21, 24/25
    int txUart = ((txPin + 4) / 8) % 2;
    int rxUart = ((rxPin + 4) / 8) % 2;
    if (txPin % 4 != 0 || rxPin % 4 != 1 || txUart != rxUart)
    {
        printf("Error - Modbus VFD: GP%d/GP%d are not a TX/RX pair of the same UART\n", txPin, rxPin);
        return;
    }
    if (txUart == PICO_DEFAULT_UART)
    {
        printf("Error - Modbus VFD: UART%d is the debug stdio port\n", txUart);
        return;
    }
    if (dePin == txPin || dePin == rxPin)
    {
        printf("Error - Modbus VFD: DE pin overlaps TX/RX\n");
        return;
    }
    if (sp < 0 || sp >= VARIABLES || pv < 0 || pv + 1 >= VARIABLES)
    {
        printf("Error - Modbus VFD: SP must be 0..%d and PV 0..%d (PV+1 holds comms status)\n", VARIABLES - 1, VARIABLES - 2);
        return;
    }
    if (address < 1 || address > 247 || baud == 0 || maxFreq <= 0.0f)
    {
        printf("Error - Modbus VFD: invalid Address, Baud or Max Freq\n");
        return;
    }

    printf("Make Modbus VFD on UART%d, TX GP%d, RX GP%d, DE GP%d, %lu baud, address %d, max %.1f Hz, SP[%d], PV[%d]\n",
           txUart, txPin, rxPin, dePin, (unsigned long)baud, address, maxFreq, sp, pv);

    Module* vfd = new ModbusVFD(txUart ? uart1 : uart0, txPin, rxPin, dePin, baud, address, maxFreq, sp, pv);
    servoThread->registerModule(vfd);
}


/***********************************************************************
                METHOD DEFINITIONS
************************************************************************/

ModbusVFD::ModbusVFD(uart_inst_t* uart, uint txPin, uint rxPin, uint dePin, uint32_t baud, uint8_t address, float maxFreq, int sp, int pv) :
    uart(uart),
    dePin(dePin),
    address(address),
    maxFreq(maxFreq),
    sp(sp),
    pv(pv)
{
    // DE/RE low (receive) before the UART pins are connected
    gpio_init(this->dePin);
    gpio_put(this->dePin, 0);
    gpio_set_dir(this->dePin, GPIO_OUT);

    uint actualBaud = uart_init(this->uart, baud);
    uart_set_format(this->uart, 8, 1, UART_PARITY_NONE);
    uart_set_hw_flow(this->uart, false, false);
    uart_set_fifo_enabled(this->uart, true);
    gpio_set_function(txPin, GPIO_FUNC_UART);
    gpio_set_function(rxPin, GPIO_FUNC_UART);
    gpio_pull_up(rxPin);	// RO floats while the transceiver is transmitting

    printf("  actual baud = %u\n", actualBaud);

    // 3.5 characters of 11 bits; Modbus fixes it at 1750 us above 19200 baud
    this->gapUs = (baud > 19200) ? 1750 : (38500000UL + baud - 1) / baud;

    this->state = ST_IDLE;
    this->request = REQ_READ_FREQ;
    this->pollPending = false;
    this->rxCount = 0;
    this->rxExpected = 0;
    this->timestamp = time_us_32();
    this->writtenFreq = -1;
    this->writtenCmd = -1;
    this->pendingValue = 0;
    this->errorCount = MAX_ERRORS;	// report "no comms" until the first good reply
    this->commsOk = false;
    this->actualRpm = 0.0f;
}


uint16_t ModbusVFD::crc16(const uint8_t* data, int len)
{
    uint16_t crc = 0xFFFF;

    for (int i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
        {
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
        }
    }

    return crc;
}


void ModbusVFD::startRequest(uint16_t function, uint16_t reg, uint16_t value)
{
    // discard anything left in the RX FIFO (line noise, late replies)
    while (uart_is_readable(this->uart)) (void)uart_get_hw(this->uart)->dr;

    this->txFrame[0] = this->address;
    this->txFrame[1] = function;
    this->txFrame[2] = reg >> 8;
    this->txFrame[3] = reg & 0xFF;
    this->txFrame[4] = value >> 8;		// fn 06: value, fn 03: register count
    this->txFrame[5] = value & 0xFF;
    uint16_t crc = crc16(this->txFrame, 6);
    this->txFrame[6] = crc & 0xFF;
    this->txFrame[7] = crc >> 8;

    // fn 06 echoes the request (8 bytes), fn 03 for one register returns 7 bytes
    this->rxExpected = (function == 0x06) ? 8 : 7;
    this->rxCount = 0;

    // 8 bytes always fit in the 32 byte TX FIFO, so this does not block
    gpio_put(this->dePin, 1);
    for (int i = 0; i < 8; i++)
    {
        uart_get_hw(this->uart)->dr = this->txFrame[i];
    }

    this->state = ST_TX;
}


void ModbusVFD::finishRequest(bool ok)
{
    if (ok)
    {
        this->errorCount = 0;
        this->commsOk = true;
    }
    else if (this->errorCount < MAX_ERRORS && ++this->errorCount >= MAX_ERRORS)
    {
        this->commsOk = false;
        // the VFD may have been power cycled: resend setpoint and command once it answers again
        this->writtenFreq = -1;
        this->writtenCmd = -1;
    }

    this->timestamp = time_us_32();
    this->state = ST_IDLE;
}


void ModbusVFD::update()
{
    rxData_t* rxData = getCurrentRxBuffer(&rxPingPongBuffer);
    txData_t* txData = getCurrentTxBuffer(&txPingPongBuffer);

    // write feedback every cycle so both ping-pong buffers carry it
    txData->processVariable[this->pv] = this->actualRpm;
    txData->processVariable[this->pv + 1] = this->commsOk ? 1.0f : 0.0f;

    uint32_t now = time_us_32();

    switch (this->state)
    {
        case ST_IDLE:
        {
            if (now - this->timestamp < this->gapUs) break;

            float rpm = rxData->setPoint[this->sp];
            if (std::isnan(rpm)) rpm = 0.0f;

            int32_t cmd = (rpm > 0.0f) ? CMD_FORWARD : (rpm < 0.0f) ? CMD_REVERSE : CMD_STOP;

            float scaled = fabsf(rpm) / 60.0f / this->maxFreq * 10000.0f;
            if (scaled > 10000.0f) scaled = 10000.0f;
            int32_t freq = (int32_t)lroundf(scaled);

            if (this->pollPending)
            {
                this->request = REQ_READ_FREQ;
                startRequest(0x03, REG_FREQ_OUT, 1);
            }
            else if (cmd != CMD_STOP && freq != this->writtenFreq)
            {
                // set the speed before (re)starting the motor
                this->request = REQ_WRITE_FREQ;
                this->pendingValue = freq;
                startRequest(0x06, REG_FREQ_SET, freq);
            }
            else if (cmd != this->writtenCmd)
            {
                this->request = REQ_WRITE_CMD;
                this->pendingValue = cmd;
                startRequest(0x06, REG_COMMAND, cmd);
            }
            else
            {
                this->request = REQ_READ_FREQ;
                startRequest(0x03, REG_FREQ_OUT, 1);
            }
            break;
        }

        case ST_TX:
            // BUSY stays set until the stop bit of the last byte has left the shift register
            if (uart_get_hw(this->uart)->fr & UART_UARTFR_BUSY_BITS) break;

            gpio_put(this->dePin, 0);
            this->timestamp = now;
            this->state = ST_RX;
            break;

        case ST_RX:
        {
            while (uart_is_readable(this->uart) && this->rxCount < (int)sizeof(this->rxFrame))
            {
                this->rxFrame[this->rxCount++] = uart_get_hw(this->uart)->dr & 0xFF;
            }

            // exception reply: address, function | 0x80, code, crc lo, crc hi
            int expected = this->rxExpected;
            if (this->rxCount >= 2 && (this->rxFrame[1] & 0x80)) expected = 5;

            if (this->rxCount < expected)
            {
                if (now - this->timestamp > REPLY_TIMEOUT_US)
                {
                    this->pollPending = false;
                    finishRequest(false);
                }
                break;
            }

            uint16_t crc = crc16(this->rxFrame, expected - 2);
            bool ok = this->rxFrame[expected - 2] == (crc & 0xFF) &&
                      this->rxFrame[expected - 1] == (crc >> 8) &&
                      this->rxFrame[0] == this->address &&
                      this->rxFrame[1] == this->txFrame[1];

            if (ok && this->request == REQ_READ_FREQ)
            {
                ok = this->rxFrame[2] == 2;		// byte count for one register
                if (ok)
                {
                    // register is in 0.01 Hz; take the magnitude in case the VFD reports reverse as negative
                    int16_t raw = (int16_t)((this->rxFrame[3] << 8) | this->rxFrame[4]);
                    float rpm = abs(raw) * 0.01f * 60.0f;
                    this->actualRpm = (this->writtenCmd == CMD_REVERSE) ? -rpm : rpm;
                }
                this->pollPending = false;
            }
            else if (ok)
            {
                ok = memcmp(this->rxFrame, this->txFrame, 8) == 0;	// fn 06 echoes the request
                if (ok)
                {
                    if (this->request == REQ_WRITE_FREQ) this->writtenFreq = this->pendingValue;
                    else this->writtenCmd = this->pendingValue;
                }
                this->pollPending = true;
            }

            finishRequest(ok);
            break;
        }
    }
}


void ModbusVFD::slowUpdate()
{
    return;
}
