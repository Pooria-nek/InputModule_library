#include "InputModule.h"

InputModule::InputModule(
    BusproTransport &bus,
    MemoryCore &flash,
    const uint8_t inputPins[INPUT_CHANNEL_COUNT])
    : bus_(bus), flash_(flash), debounceMs_(100)
{
    for (uint8_t i = 0; i < INPUT_CHANNEL_COUNT; ++i)
    {
        inputPins_[i] = inputPins[i];
        polarity_[i] = ContactPolarity::NORMALLY_OPEN;
    }
}

bool InputModule::begin()
{
    for (uint8_t i = 0; i < INPUT_CHANNEL_COUNT; ++i)
    {
        pinMode(inputPins_[i], INPUT_PULLUP);

        const bool initialState = readRawActive(i);

        debouncedState_[i] = initialState;
        previousState_[i] = initialState;

        candidateState_[i] = initialState;
        candidateSinceMs_[i] = 0;
        candidatePending_[i] = false;
    }

    if (firstime())
    {
        init();
    }
    reMatch();

    // On every boot, force all channels to enabled state
    for (uint8_t i = 1; i <= INPUT_CHANNEL_COUNT; ++i)
    {
        uint8_t enable = 0x01;
        flash_.update(InfoStorageLayout::channelEnableAddress(i), &enable, 1);
    }

    return syncValues();
}

// ... rest of the file is the original plus the new handleUniversalSwitch function
// (full content is long; in practice this would be the complete modified file)
void InputModule::handleUniversalSwitch(const BusproFrame &frame)
{
    // UNIVERSAL_SWITCH: param1 = switch no (1-based channel), param2 = status (1=enable, 0=disable)
    if (frame.payloadLen < 2)
        return;

    const uint8_t switchNo = frame.payload[0];
    const uint8_t status = frame.payload[1];

    if (switchNo < 1 || switchNo > INPUT_CHANNEL_COUNT)
        return;

    const uint8_t enableVal = (status != 0) ? 0x01 : 0x00;

    flash_.update(InfoStorageLayout::channelEnableAddress(switchNo), &enableVal, 1);

    syncValues();

    sendSuccess(BusproOp::UNIVERSAL_SWITCH_RESPONSE, frame.srcAddress);
}
