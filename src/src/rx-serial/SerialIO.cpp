#include "SerialIO.h"
#include "esp_rom_sys.h"

void SerialIO::setFailsafe(bool failsafe)
{
    this->failsafe = failsafe;
}

extern uint32_t dbgPollCount, dbgRxBytes, dbgAvail, dbgLastRxSize;

void SerialIO::processSerialInput()
{
    auto maxBytes = getMaxSerialReadSize();
    uint8_t buffer[maxBytes];
    dbgPollCount++;
    dbgAvail = (uint32_t)_inputPort->available();
    auto size = min(_inputPort->available(), maxBytes);
    _inputPort->readBytes(buffer, size);
    if (size) { dbgRxBytes += size; dbgLastRxSize = size; }
    processBytes(buffer, size);
}

void SerialIO::sendQueuedData(uint32_t maxBytesToSend)
{
    uint32_t bytesWritten = 0;

    while (_fifo.size() > _fifo.peek() && (bytesWritten + _fifo.peek()) < maxBytesToSend)
    {
        _fifo.lock();
        uint8_t OutPktLen = _fifo.pop();
        uint8_t OutData[OutPktLen];
        _fifo.popBytes(OutData, OutPktLen);
        _fifo.unlock();
        noInterrupts();
        this->_outputPort->write(OutData, OutPktLen); // write the packet out
        interrupts();
        bytesWritten += OutPktLen;
    }
}
