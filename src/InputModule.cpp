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

    return syncValues();
}

void InputModule::update()
{
    updateFunctionRunner();

    pollInputsAndDebounce();
}

bool InputModule::firstime()
{
    uint8_t payload[16];
    flash_.read(InfoStorageLayout::deviceAddress(), payload, sizeof(payload));

    for (uint8_t i = 0; i < sizeof(payload); i++)
    {
        if (payload[i] != 0xFF)
            return false;
    }

    return true;
}

void InputModule::refactor()
{
    uint8_t payload[16] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    flash_.update(InfoStorageLayout::deviceAddress(), payload, sizeof(payload));

    while (true)
    {
        /* code */
    }
}

bool InputModule::reMatch()
{
    char storedVersion[20] = {};

    auto address = InfoStorageLayout::softwareVersionAddress();

    flash_.read(address, storedVersion, sizeof(storedVersion));

    if (strncmp(storedVersion, SOFTWARE_VERSION, sizeof(storedVersion)) == 0)
        return false;

    char newVersion[20] = {};
    strncpy(newVersion, SOFTWARE_VERSION, sizeof(newVersion) - 1);

    flash_.update(address, SOFTWARE_VERSION, sizeof(storedVersion));

    return true;
}

bool InputModule::init()
{
    uint8_t payload[2] = {static_cast<uint8_t>(deviceAddress_ >> 8), static_cast<uint8_t>(deviceAddress_ & 0xFF)};
    flash_.update(InfoStorageLayout::deviceAddress(), payload, sizeof(payload));

    uint8_t payload1[2] = {static_cast<uint8_t>(devType_ >> 8), static_cast<uint8_t>(devType_ & 0xFF)};
    flash_.update(InfoStorageLayout::deviceTypeAddress(), payload1, sizeof(payload1));

    // // MCU UID
    // const uint8_t *uid = mcu::getMcuUID();
    // flash_.update(InfoStorageLayout::deviceMacAddress(), uid, sizeof(uid));

    flash_.update(InfoStorageLayout::deviceRemarkAddress(), FACTORY_NAME, 20);
    flash_.update(InfoStorageLayout::hardwareVersionAddress(), HARDWARE_VERSION, 30);
    flash_.update(InfoStorageLayout::softwareVersionAddress(), SOFTWARE_VERSION, 20);

    char remark[20];
    for (size_t i = 1; i <= INPUT_CHANNEL_COUNT; i++)
    {
        snprintf(remark, sizeof(remark), "INPUT %d", static_cast<unsigned>(i));
        flash_.update(InfoStorageLayout::channelRemarkAddress(i), remark, sizeof(remark));

        // uint8_t enable = 0x01;

        // flash_.update(InfoStorageLayout::channelEnableAddress(i), &enable, 1);
        flash_.update(InfoStorageLayout::channelOnDelayAddress(i), 0, 1);
        flash_.update(InfoStorageLayout::channelOffDelayAddress(i), 0, 1);

        uint8_t deftype = static_cast<uint8_t>(SwitchType::Mechanical);
        flash_.update(InfoStorageLayout::channelTypeAddress(i), &deftype, 1);
    }

    return true;
}

bool InputModule::syncValues()
{
    uint8_t payload[2] = {};
    flash_.read(InfoStorageLayout::deviceAddress(), payload, sizeof(payload));
    deviceAddress_ = (static_cast<uint16_t>(payload[0]) << 8) | payload[1];

    // flash_.read(InfoStorageLayout::deviceMacAddress(), uid_);
    // flash_.read(InfoStorageLayout::channelEnableAddress(), inputEnable_, sizeof(inputEnable_));
    flash_.read(InfoStorageLayout::channelOnDelayAddress(), inputOnDelay_, sizeof(inputOnDelay_));
    flash_.read(InfoStorageLayout::channelOffDelayAddress(), inputOffDelay_, sizeof(inputOffDelay_));
    flash_.read(InfoStorageLayout::channelTypeAddress(), inputType_, sizeof(inputType_));

    return true;
}

void InputModule::process(const BusproFrame &frame)
{
    if (functionRunnerState_.waitingConfirm &&
        frame.srcAddress == functionRunnerState_.expSrc &&
        frame.opCode == functionRunnerState_.expOp)
    {
        functionRunnerState_.waitingConfirm = false;
    }

    // if (frame.devType != devType_)
    //     return;

    if (frame.srcAddress == deviceAddress_)
    {
        return;
    }

    if (frame.dstAddress == 0xFFFF) // universal comands
    {
        switch (frame.opCode)
        {
        case BusproOp::DEVICE_SEARCH_HDL.req():
            handleSearchDevice(frame);
            break;

        case BusproOp::DEVICE_REMARK.readReq():
            handleReadDeviceRemark(frame);
            break;
        }
    }
    else if (frame.dstAddress == deviceAddress_) // my comands
    {
        switch (frame.opCode)
        {
            /////////////////////////////// UNIVERSAL REQUEST ///////////////////////////////

        case BusproOp::DEVICE_FIRMWARE.req():
            handleReadFirmware(frame);
            break;

        case BusproOp::DEVICE_HARDWARE.req():
            handleReadHardware(frame);
            break;

        case BusproOp::DEVICE_FINDIT.req():
            handleFindDevice(frame);
            break;

        case BusproOp::DEVICE_SEARCH_HDL.req():
            handleSearchDevice(frame);
            break;

        case BusproOp::DEVICE_MAC_ADDRESS.readReq():
            handleReadMacaddress(frame);
            break;

        case BusproOp::DEVICE_MAC_ADDRESS.writeReq():
            handleModifyMacaddress(frame);
            break;

        case BusproOp::DEVICE_REMARK.readReq():
            handleReadDeviceRemark(frame);
            break;

        case BusproOp::DEVICE_REMARK.writeReq():
            handleModifyDeviceRemark(frame);
            break;

            ////////////////////////////////// DRY CONTACT //////////////////////////////////

        case BusproOp::Input::CHANNEL_ENABLE.readReq():
            handleReadChannelEnable(frame);
            break;

        case BusproOp::Input::CHANNEL_ENABLE.writeReq():
            handleModifyChannelEnable(frame);
            break;

        case BusproOp::Input::READ_INFO.readReq():
            handleReadInfoEnable(frame);
            break;

        case BusproOp::Input::READ_INFO.writeReq():
            handleModifyInfoEnable(frame);
            break;

        case BusproOp::Input::CHANNEL_TYPE.readReq():
            handleReadChannelType(frame);
            break;

        case BusproOp::Input::CHANNEL_TYPE.writeReq():
            handleModifyChannelType(frame);
            break;

        case BusproOp::Input::CHANNEL_DIM_MODE.readReq():
            handleReadChannelDim(frame);
            break;

        case BusproOp::Input::CHANNEL_DIM_MODE.writeReq():
            handleModifyChannelDim(frame);
            break;

        case BusproOp::Input::CHANNEL_ENABLE_LOCK.readReq():
            handleReadChannelLock(frame);
            break;

        case BusproOp::Input::CHANNEL_ENABLE_LOCK.writeReq():
            handleModifyChannelLock(frame);
            break;

        case BusproOp::Input::MIN_DIM.readReq():
            handleReadMinDimmer(frame);
            break;

        case BusproOp::Input::MIN_DIM.writeReq():
            handleModifyMinDimmer(frame);
            break;

        case BusproOp::Input::CHANNEL_REMARK_R.req():
            handleReadChannelRemark(frame);
            break;

        case BusproOp::Input::CHANNEL_REMARK_W.req():
            handleModifyChannelRemark(frame);
            break;

        case BusproOp::Input::CHANNEL_DELAY_R.req():
            handleReadChannelDelay(frame);
            break;

        case BusproOp::Input::CHANNEL_DELAY_W.req():
            handleModifyChannelDelay(frame);
            break;

        case BusproOp::Input::CHANNEL_FUNCTION.readReq():
            handleReadChannelFunctions(frame);
            break;

        case BusproOp::Input::CHANNEL_FUNCTION.writeReq():
            handleModifyChannelFunctions(frame);
            break;

        case BusproOp::UNIVERSAL_SWITCH.req():
            handleUniversalSwitch(frame);
            break;

            ///////////////////////////////// INPUT CONTROLL ////////////////////////////////

        default:
            break;
        }

        return;
    }
}

// for sending 1 byte success
void InputModule::sendSuccess(uint16_t opcode, uint16_t dst)
{
    uint8_t payload[1] = {BusproOp::SUCCESS};
    sendResponse(opcode, dst, payload, sizeof(payload));
}

void InputModule::sendResponse(uint16_t opcode, uint16_t dst, const uint8_t *payload, uint8_t payloadLen)
{
    bus_.send(deviceAddress_, devType_, opcode, dst, payload, payloadLen);
}

void InputModule::sendConfirm(FunctionPacket packet)
{
    // Execute: first try
    functionRunnerState_.pendingOp = packet.oprCode;
    functionRunnerState_.pendingDst = packet.dstAddress;
    functionRunnerState_.pendingPacket = packet;
    functionRunnerState_.tries = 1;

    bus_.send(deviceAddress_, devType_, packet.oprCode, packet.dstAddress, packet.data, packet.size);

    functionRunnerState_.expSrc = packet.dstAddress;
    functionRunnerState_.expOp = packet.oprCode + 1;
    functionRunnerState_.confirmStart = millis();
    functionRunnerState_.waitingConfirm = true;
}

////////////////////////////////////////////////////////////////////////////////
/////////////////////////////// DEVICE HANDLERS ////////////////////////////////
////////////////////////////////////////////////////////////////////////////////

void InputModule::handleReadChannelEnable(const BusproFrame &frame)
{
    if (frame.payloadLen != 0)
        return;

    sendResponse(BusproOp::Input::CHANNEL_ENABLE.readResp(), frame.srcAddress, inputEnable_, sizeof(inputEnable_));
}
void InputModule::handleModifyChannelEnable(const BusproFrame &frame)
{
    if (frame.payloadLen != INPUT_CHANNEL_COUNT)
        return;

    // flash_.update(InfoStorageLayout::channelEnableAddress(), frame.payload, INPUT_CHANNEL_COUNT);

    syncValues();

    sendSuccess(BusproOp::Input::CHANNEL_ENABLE.writeResp(), frame.srcAddress);
}

void InputModule::handleReadInfoEnable(const BusproFrame &frame)
{
    if (frame.payloadLen != 0)
        return;

    const uint8_t payload[1] = {BusproOp::SUCCESS};

    sendResponse(BusproOp::Input::READ_INFO.readResp(), frame.srcAddress, payload, sizeof(payload));
}
void InputModule::handleModifyInfoEnable(const BusproFrame &frame)
{
    if (frame.payloadLen != 4)
        return;

    sendSuccess(BusproOp::Input::READ_INFO.writeResp(), frame.srcAddress);
}

void InputModule::handleReadChannelType(const BusproFrame &frame)
{
    if (frame.payloadLen != 0)
        return;

    uint8_t payload[INPUT_CHANNEL_COUNT + 1] = {BusproOp::SUCCESS};

    flash_.read(InfoStorageLayout::channelTypeAddress(), payload + 1, INPUT_CHANNEL_COUNT);

    sendResponse(BusproOp::Input::CHANNEL_TYPE.readResp(), frame.srcAddress, payload, sizeof(payload));
}
void InputModule::handleModifyChannelType(const BusproFrame &frame)
{
    if (frame.payloadLen != INPUT_CHANNEL_COUNT)
        return;

    flash_.update(InfoStorageLayout::channelTypeAddress(), frame.payload, INPUT_CHANNEL_COUNT);

    syncValues();

    sendSuccess(BusproOp::Input::CHANNEL_TYPE.writeResp(), frame.srcAddress);
}

void InputModule::handleReadChannelDim(const BusproFrame &frame)
{
    if (frame.payloadLen != 0)
        return;

    uint8_t payload[INPUT_CHANNEL_COUNT + 1] = {INPUT_CHANNEL_COUNT};

    flash_.read(InfoStorageLayout::channelDimmingAddress(), payload + 1, INPUT_CHANNEL_COUNT);

    sendResponse(BusproOp::Input::CHANNEL_DIM_MODE.readResp(), frame.srcAddress, payload, sizeof(payload));
}
void InputModule::handleModifyChannelDim(const BusproFrame &frame)
{
    if (frame.payloadLen != INPUT_CHANNEL_COUNT)
        return;

    flash_.update(InfoStorageLayout::channelDimmingAddress(), frame.payload, INPUT_CHANNEL_COUNT);

    sendSuccess(BusproOp::Input::CHANNEL_DIM_MODE.writeResp(), frame.srcAddress);
}

void InputModule::handleReadChannelLock(const BusproFrame &frame)
{
    if (frame.payloadLen != 0)
        return;

    const uint8_t payload[INPUT_CHANNEL_COUNT + 1] = {BusproOp::SUCCESS};

    sendResponse(BusproOp::Input::CHANNEL_ENABLE_LOCK.readResp(), frame.srcAddress, payload, sizeof(payload));
}
void InputModule::handleModifyChannelLock(const BusproFrame &frame)
{
    if (frame.payloadLen != 4)
        return;

    sendSuccess(BusproOp::Input::CHANNEL_ENABLE_LOCK.writeResp(), frame.srcAddress);
}

void InputModule::handleReadMinDimmer(const BusproFrame &frame)
{
    if (frame.payloadLen != 0)
        return;

    const uint8_t payload[2] = {BusproOp::SUCCESS, 0x00};

    sendResponse(BusproOp::Input::MIN_DIM.readResp(), frame.srcAddress, payload, sizeof(payload));
}
void InputModule::handleModifyMinDimmer(const BusproFrame &frame)
{
    if (frame.payloadLen != 1)
        return;

    sendSuccess(BusproOp::Input::MIN_DIM.writeResp(), frame.srcAddress);
}

void InputModule::handleReadChannelRemark(const BusproFrame &frame)
{
    if (frame.payloadLen != 2)
        return;

    uint8_t payload[22];

    payload[0] = BusproOp::SUCCESS;
    payload[1] = frame.payload[0];
    payload[2] = frame.payload[1];

    flash_.read(InfoStorageLayout::channelRemarkAddress(frame.payload[0] + 1), payload + 3, 20);

    sendResponse(BusproOp::Input::CHANNEL_REMARK_R.resp(), frame.srcAddress, payload, sizeof(payload));
}
void InputModule::handleModifyChannelRemark(const BusproFrame &frame)
{
    if (frame.payloadLen != 22)
        return;

    flash_.update(InfoStorageLayout::channelRemarkAddress(frame.payload[0] + 1), frame.payload + 2, 20);

    const uint8_t payload[3] = {BusproOp::SUCCESS, 0, 0};

    sendResponse(BusproOp::Input::CHANNEL_REMARK_W.resp(), frame.srcAddress, payload, sizeof(payload));
}

void InputModule::handleReadChannelDelay(const BusproFrame &frame)
{
    if (frame.payloadLen != 2)
        return;

    // uint d = frame.payload[1];

    uint8_t payload[5] = {INPUT_CHANNEL_COUNT};

    // if (d == 1)
    // {
    //     flash_.read(InfoStorageLayout::channelOnDelayAddress(), payload + 1, INPUT_CHANNEL_COUNT);
    // }
    // else
    // {
    //     flash_.read(InfoStorageLayout::channelOffDelayAddress(), payload + 1, INPUT_CHANNEL_COUNT);
    // }

    sendResponse(BusproOp::Input::CHANNEL_DELAY_R.resp(), frame.srcAddress, payload, sizeof(payload));
}
void InputModule::handleModifyChannelDelay(const BusproFrame &frame)
{
    if (frame.payloadLen != 4)
        return;

    // uint d = frame.payload[1];

    // if (d == 1)
    // {
    //     flash_.update(InfoStorageLayout::channelOnDelayAddress(), frame.payload + 4, INPUT_CHANNEL_COUNT);
    // }
    // else
    // {
    //     flash_.update(InfoStorageLayout::channelOffDelayAddress(), frame.payload + 4, INPUT_CHANNEL_COUNT);
    // }

    const uint8_t payload[1] = {BusproOp::SUCCESS};

    sendResponse(BusproOp::Input::CHANNEL_DELAY_W.resp(), frame.srcAddress, payload, sizeof(payload));
}

void InputModule::handleReadChannelFunctions(const BusproFrame &frame)
{
    if (frame.payloadLen != 3)
        return;

    const uint8_t input = frame.payload[0];
    const uint8_t rangeValue = frame.payload[1];
    const uint8_t function = frame.payload[2];

    if (input >= INPUT_CHANNEL_COUNT || rangeValue >= InputFunctionLayout::RANGE_COUNT ||
        function >= InputFunctionLayout::FUNCTIONS_PER_RANGE)
        return;

    const auto range = static_cast<InputFunctionLayout::Range>(rangeValue);

    const uint32_t address = InputFunctionLayout::functionAddress(input + 1, range, function + 1);

    if (address == UINT32_MAX)
        return;

    uint8_t payload[12] = {
        BusproOp::SUCCESS,
        input,
        rangeValue,
        function};

    flash_.read(address, payload + 4, InputFunctionLayout::FUNCTION_SIZE);

    sendResponse(
        BusproOp::Input::CHANNEL_FUNCTION.readResp(),
        frame.srcAddress,
        payload,
        sizeof(payload));
}
void InputModule::handleModifyChannelFunctions(const BusproFrame &frame)
{
    if (frame.payloadLen != 10)
        return;

    const uint8_t input = frame.payload[0];
    const uint8_t rangeValue = frame.payload[1];
    const uint8_t function = frame.payload[2];

    if (input >= INPUT_CHANNEL_COUNT || rangeValue >= InputFunctionLayout::RANGE_COUNT ||
        function >= InputFunctionLayout::FUNCTIONS_PER_RANGE)
        return;

    const auto range =
        static_cast<InputFunctionLayout::Range>(rangeValue);

    const uint32_t address = InputFunctionLayout::functionAddress(
        input + 1, range, function + 1);

    if (address == UINT32_MAX)
        return;

    flash_.update(
        address,
        frame.payload + 3,
        InputFunctionLayout::FUNCTION_SIZE);

    const uint8_t payload[4] = {
        BusproOp::SUCCESS,
        input,
        rangeValue,
        function};

    sendResponse(
        BusproOp::Input::CHANNEL_FUNCTION.writeResp(),
        frame.srcAddress,
        payload,
        sizeof(payload));
}

////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////////
/////////////////////////////// UNIVERSAL REQUEST ///////////////////////////////
/////////////////////////////////////////////////////////////////////////////////

void InputModule::handleReadFirmware(const BusproFrame &frame)
{
    if (frame.payloadLen != 0)
        return;

    uint8_t payload[20] = {0x00};

    flash_.read(InfoStorageLayout::softwareVersionAddress(), payload, sizeof(payload));

    sendResponse(BusproOp::DEVICE_FIRMWARE.resp(), frame.srcAddress, payload, sizeof(payload));
}

void InputModule::handleReadHardware(const BusproFrame &frame)
{
    if (frame.payloadLen != 0)
        return;

    uint8_t payload[30] = {};

    flash_.read(InfoStorageLayout::hardwareVersionAddress(), payload, sizeof(payload));

    sendResponse(BusproOp::DEVICE_HARDWARE.resp(), frame.srcAddress, payload, sizeof(payload));
}

void InputModule::handleFindDevice(const BusproFrame &frame)
{
    if (frame.payloadLen != 0)
        return;

    uint8_t payload[8] = {0x00};

    sendResponse(BusproOp::DEVICE_FINDIT.resp(), frame.srcAddress, payload, sizeof(payload));
}

void InputModule::handleSearchDevice(const BusproFrame &frame)
{
    if (frame.payloadLen != 4 || frame.payloadLen != 2)
        return;

    uint8_t payload[30 + frame.payloadLen] = {0x00};

    payload[0] = frame.payload[0];
    payload[1] = frame.payload[1];

    if (frame.payloadLen == 4)
    {
        payload[2] = frame.payload[2];
        payload[3] = frame.payload[3];
    }

    flash_.read(InfoStorageLayout::deviceRemarkAddress(), payload + frame.payloadLen, 20);

    sendResponse(BusproOp::DEVICE_SEARCH_HDL.resp(), frame.srcAddress, payload, sizeof(payload));
}

void InputModule::handleReadMacaddress(const BusproFrame &frame)
{
    if (frame.payloadLen != 0)
        return;

    uint8_t payload[12] = {0x00};

    // mcu::copyArray(mcu::getMcuUID(), payload, 8);

    sendResponse(BusproOp::DEVICE_MAC_ADDRESS.readResp(), frame.srcAddress, payload, sizeof(payload));
}
void InputModule::handleModifyMacaddress(const BusproFrame &frame)
{
    if (frame.payloadLen != 10)
        return;

    // if (!mcu::bufferEquals(frame.payload, mcu::getMcuUID()))
    //     return;

    uint8_t address[2] = {frame.payload[8], frame.payload[9]};

    flash_.update(InfoStorageLayout::deviceAddress(), address, 2);
    syncValues();

    sendSuccess(BusproOp::DEVICE_MAC_ADDRESS.writeResp(), frame.srcAddress);
}

void InputModule::handleReadDeviceRemark(const BusproFrame &frame)
{
    static uint32_t lastResponseTime = 0;
    static bool hasResponded = false;

    if (frame.payloadLen != 0)
        return;

    uint32_t now = millis();

    // 10-second cooldown after the previous response.
    if (hasResponded &&
        (uint32_t)(now - lastResponseTime) < 10000)
        return;

    // Random delay to reduce simultaneous responses.
    delay(random(100, 2001));

    // Check cooldown again in case time passed during the delay.
    now = millis();

    if (hasResponded &&
        (uint32_t)(now - lastResponseTime) < 10000)
        return;

    uint8_t payload[20];

    flash_.read(InfoStorageLayout::deviceRemarkAddress(), payload, sizeof(payload));

    sendResponse(BusproOp::DEVICE_REMARK.readResp(), 0xFFFF, payload, sizeof(payload));
}

void InputModule::handleModifyDeviceRemark(const BusproFrame &frame)
{
    if (frame.payloadLen != 20)
        return;

    if (strncmp(reinterpret_cast<const char *>(frame.payload), "RESET", 5) == 0)
    {
        refactor();
    }
    else
    {
        flash_.update(InfoStorageLayout::deviceRemarkAddress(), frame.payload, frame.payloadLen);
    }

    sendSuccess(BusproOp::DEVICE_REMARK.writeResp(), frame.srcAddress);
}

////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////

bool InputModule::readRawActive(uint8_t channel) const
{
    if (channel >= INPUT_CHANNEL_COUNT || !inputEnable_[channel])
        return false;

    // With INPUT_PULLUP: idle/open reads HIGH, closed-to-ground reads LOW.
    const int level = digitalRead(inputPins_[channel]);
    const bool physicallyClosed = (level == LOW);

    switch (polarity_[channel])
    {
    case ContactPolarity::NORMALLY_OPEN:
        return physicallyClosed;

    case ContactPolarity::NORMALLY_CLOSED:
        return !physicallyClosed;
    }

    return false;
}

void InputModule::pollInputsAndDebounce()
{
    const uint32_t now = millis();

    for (uint8_t i = 0; i < INPUT_CHANNEL_COUNT; ++i)
    {
        const bool raw = readRawActive(i);

        if (raw != debouncedState_[i])
        {
            if (!candidatePending_[i] || candidateState_[i] != raw)
            {
                candidateState_[i] = raw;
                candidateSinceMs_[i] = now;
                candidatePending_[i] = true;
            }
            else if (now - candidateSinceMs_[i] >= debounceMs_)
            {
                previousState_[i] = debouncedState_[i];
                debouncedState_[i] = candidateState_[i];
                candidatePending_[i] = false;

                const InputEdge edge = debouncedState_[i]
                                           ? InputEdge::Rising
                                           : InputEdge::Falling;

                handleSwitchOperation(i, edge);
            }
        }
        else
        {
            candidatePending_[i] = false;
        }
    }
}

bool InputModule::getPreviousInputState(uint8_t channel) const
{
    if (channel >= INPUT_CHANNEL_COUNT)
        return false;

    return previousState_[channel];
}

bool InputModule::hasInputChanged(uint8_t channel) const
{
    if (channel >= INPUT_CHANNEL_COUNT)
        return false;

    return debouncedState_[channel] != previousState_[channel];
}

bool InputModule::getInputState(uint8_t channel) const
{
    if (channel >= INPUT_CHANNEL_COUNT)
        return false;
    return debouncedState_[channel];
}

bool InputModule::isRisingEdge(uint8_t channel) const
{
    if (channel >= INPUT_CHANNEL_COUNT)
        return false;

    return !previousState_[channel] && debouncedState_[channel];
}

bool InputModule::isFallingEdge(uint8_t channel) const
{
    if (channel >= INPUT_CHANNEL_COUNT)
        return false;

    return previousState_[channel] && !debouncedState_[channel];
}

// void InputModule::sendStatusPush()
// {
//     uint8_t payload[INPUT_CHANNEL_COUNT];

//     for (uint8_t i = 0; i < INPUT_CHANNEL_COUNT; ++i)
//     {
//         payload[i] = debouncedState_[i] ? 1 : 0;
//     }

//     sendResponse(0xDDDD, 0xFFFF, payload, sizeof(payload));
// }

void InputModule::handleSwitchOperation(uint8_t channel, InputEdge edge)
{
    // bool isOn = true;
    bool state = true;
    uint8_t functionEnd = 1;

    uint8_t keyType = static_cast<uint8_t>(switchTypes_[channel]);

    const auto isType = [keyType](SwitchType type)
    {
        return keyType == static_cast<uint8_t>(type);
    };

    switch (switchTypes_[channel])
    {
    case SwitchType::Mechanical:
        if (edge == InputEdge::Rising)
        {
            state = true;
        }
        else if (edge == InputEdge::Falling)
        {
            state = false;
        }

        functionEnd = 99;
        break;

    case SwitchType::SingleON:
    case SwitchType::CombinationON:
        if (edge == InputEdge::Rising)
        {
            state = true;
            functionEnd = isType(SwitchType::CombinationON) ? 99 : 1;
        }
        break;

    case SwitchType::SingleOFF:
    case SwitchType::CombinationOFF:
        if (edge == InputEdge::Falling)
        {
            state = true;
            functionEnd = isType(SwitchType::CombinationOFF) ? 99 : 1;
        }
        break;

    case SwitchType::SingleONOFF:
    case SwitchType::CombinationONOFF:
        state = true;
        functionEnd = isType(SwitchType::CombinationONOFF) ? 99 : 1;
        break;

    case SwitchType::ParallelSwitch:
    case SwitchType::MultiFunction:
        functionEnd = isType(SwitchType::MultiFunction) ? 99 : 1;
        break;
    default:
        return;
    }

    functionRunnerState_.switchNumber = channel;
    functionRunnerState_.state = state;
    functionRunnerState_.switchType = keyType;
    functionRunnerState_.functionEnd = functionEnd;

    functionRunnerState_.active = true;
    functionRunnerState_.functionExecuting = false;
    functionRunnerState_.functionIndex = 1;

    // uint8_t payload[10] =
    //     {
    //         functionRunnerState_.switchNumber,
    //         functionRunnerState_.state,
    //         functionRunnerState_.switchType,
    //         functionRunnerState_.functionEnd,
    //         functionRunnerState_.active,
    //         functionRunnerState_.functionExecuting,
    //         functionRunnerState_.functionIndex

    // };

    // sendResponse(0xDDDD, 0xFFFF, payload, sizeof(payload));
}

void InputModule::updateFunctionRunner()
{
    if (!functionRunnerState_.active)
        return;

    // Waiting for the previous function's response: don't send the next one yet
    if (functionRunnerState_.waitingConfirm)
    {
        if (millis() - functionRunnerState_.confirmStart <= FunctionRunnerState::TRY_WINDOW_MS)
            return; // still inside this try's window

        if (functionRunnerState_.tries < FunctionRunnerState::MAX_TRIES)
        {
            // no response: send the same packet again
            functionRunnerState_.tries++;
            functionRunnerState_.confirmStart = millis();
            sendResponse(functionRunnerState_.pendingOp,
                         functionRunnerState_.pendingDst,
                         functionRunnerState_.pendingPacket.data,
                         functionRunnerState_.pendingPacket.size);
            return;
        }

        // 3 tries used, give up on this function and move on
        functionRunnerState_.waitingConfirm = false;
    }

    // 2. Process functions
    uint8_t processed = 0;

    while (functionRunnerState_.functionIndex <= functionRunnerState_.functionEnd &&
           processed < functionRunnerState_.functionsPerUpdate)
    {
        const uint8_t functionIndex = functionRunnerState_.functionIndex++;

        uint8_t function[8];

        const auto range = static_cast<InputFunctionLayout::Range>(functionRunnerState_.state);

        const uint32_t address = InputFunctionLayout::functionAddress(functionRunnerState_.switchNumber + 1, range, functionIndex+1);

        flash_.read(address, function, sizeof(function));

    //     uint8_t payload[10] =
    //         {
    //             functionRunnerState_.switchNumber,
    //             functionRunnerState_.state,
    //             functionRunnerState_.switchType,
    //             functionRunnerState_.functionEnd,
    //             functionRunnerState_.active,
    //             functionRunnerState_.functionExecuting,
    //             functionRunnerState_.functionIndex

    //     };

    //     sendResponse(0xDDDD, 0xFFFF, payload, sizeof(payload));
    // sendResponse(0xCCCC, 0xCCCC, function, sizeof(function));
        // getKeyFunction(function, functionRunnerState_.switchNumber, functionRunnerState_.state, functionIndex);

        processed++;

        // Invalid / unused function
        if (function[0] == 0xFF)
        {
            functionRunnerState_.active = false;
            functionRunnerState_.functionExecuting = false;
            functionRunnerState_.waitingConfirm = false;
            break;
        }

        FunctionPacket spacket{};
        spacket.size = makeFunction(spacket, functionRunnerState_.switchType, functionRunnerState_.state, function);

        sendResponse(0xCCCC, 0xCCCC, function, sizeof(function));
        sendResponse(0xCCCC, 0xCCCC, spacket.data, spacket.size);

        if (spacket.size == UINT16_MAX)
            continue;

        // Execute: first try
        functionRunnerState_.pendingOp = spacket.oprCode;
        functionRunnerState_.pendingDst = spacket.dstAddress;
        functionRunnerState_.pendingPacket = spacket;
        functionRunnerState_.tries = 1;

        sendConfirm(spacket);

        return; // the finish block runs on a later call, after confirm or timeout
    }

    // Finished
    if (functionRunnerState_.functionIndex >= functionRunnerState_.functionEnd)
    {
        functionRunnerState_.active = false;
        functionRunnerState_.functionExecuting = false;
        functionRunnerState_.waitingConfirm = false;
    }
}

// 9 byte return
void InputModule::getKeyFunction(uint8_t *payload, uint8_t button, uint8_t state, uint8_t function)
{
    const auto range = static_cast<InputFunctionLayout::Range>(state);

    const uint32_t address = InputFunctionLayout::functionAddress(button + 1, range, function + 1);

    if (address == UINT32_MAX)
        return;

    // Read the complete 7-byte function record
    flash_.read(address, payload, 7);
}

uint8_t InputModule::getOperationLen(uint8_t type)
{
    switch (static_cast<OperationType>(type))
    {
    case OperationType::Scene:
        return 2;

    // param 1 -> Zone no
    // param 2 -> Sequence
    case OperationType::Sequence:
        return 2;

    // param 1 -> Switch no
    // param 2 -> Switch Status
    case OperationType::UniversalSwitch:
        return 2;

    // param 1 -> Channel no
    // param 2 -> Intensity
    // param 3 -> Running time
    // param 4 -> ---
    case OperationType::SingleChannelControl:
        return 4;

    // param 1 -> Curtain no
    // param 2 -> Switch Status
    case OperationType::CurtainSwitch:
        return 2;

    // param 1 -> Message
    // param 2 -> no
    case OperationType::GPRSControl:
        return 2;

    // param 1 -> Function
    // param 2 -> par1
    // param 3 -> par2
    // param 4 -> ---
    case OperationType::PanelControl:
        return 4;

    // param 1 -> All Zone
    // param 2 -> Scene no
    case OperationType::BroadcastScene:
        return 2;

    // param 1 -> All Channel
    // param 2 -> Channel no
    // param 3 -> Running time
    case OperationType::BroadcastChannel:
        return UINT8_MAX;

    // param 1 -> Zone no
    // param 2 -> Mode
    case OperationType::SecurityModule:
        return UINT8_MAX;

    // param 1 -> par1
    // param 2 -> par2
    // param 3 -> par3
    case OperationType::MusicControl:
        return UINT8_MAX;

    default:
        return UINT8_MAX;
    }
}

uint16_t InputModule::getOperationCode(uint8_t type)
{
    switch (static_cast<OperationType>(type))
    {
    case OperationType::Scene:
        return BusproOp::SCENE_CONTROL.req();

    case OperationType::Sequence:
        return BusproOp::SEQUENCE_CONTROL.req();

    case OperationType::UniversalSwitch:
        return BusproOp::UNIVERSAL_SWITCH.req();

    case OperationType::SingleChannelControl:
        return BusproOp::CONTROL_SINGLE.req();

    case OperationType::CurtainSwitch:
        return BusproOp::CURTAIN_CONTROL.req();

    case OperationType::GPRSControl:
        return UINT16_MAX;

    case OperationType::PanelControl:
        return BusproOp::Touch::PANEL_CONTROL.req();

    case OperationType::BroadcastScene:
        return UINT16_MAX;

    case OperationType::BroadcastChannel:
        return UINT16_MAX;

    case OperationType::SecurityModule:
        return UINT16_MAX;

    case OperationType::MusicControl:
        return UINT16_MAX;

    default:
        return UINT16_MAX;
    }
}

uint8_t InputModule::makeFunction(FunctionPacket &packet, uint8_t type, uint8_t state, const uint8_t *function)
{
    uint8_t len = getOperationLen(function[0]);

    packet.dstAddress = (static_cast<uint16_t>(function[1]) << 8) | function[2];
    packet.oprCode = getOperationCode(function[0]);

    switch (static_cast<OperationType>(function[0]))
    {
    case OperationType::Scene:
        packet.data[0] = function[3];
        switch (type)
        {
        case static_cast<uint8_t>(SwitchType::SingleOFF):
        case static_cast<uint8_t>(SwitchType::CombinationOFF):
            packet.data[1] = 0x00;
            break;

        case static_cast<uint8_t>(SwitchType::SingleONOFF):
        case static_cast<uint8_t>(SwitchType::CombinationONOFF):
            packet.data[1] = state ? function[4] : 0x00;
            break;

        case static_cast<uint8_t>(SwitchType::SingleON):
        case static_cast<uint8_t>(SwitchType::CombinationON):
            packet.data[1] = function[4];
            break;
        }

        break;

    case OperationType::Sequence:
    case OperationType::UniversalSwitch:
        packet.data[0] = function[3];
        packet.data[1] = function[4];
        break;

    case OperationType::SingleChannelControl:
        packet.data[0] = function[3];

        switch (type)
        {
        case static_cast<uint8_t>(SwitchType::SingleON):
        case static_cast<uint8_t>(SwitchType::CombinationON):
            packet.data[1] = function[4];
            break;

        case static_cast<uint8_t>(SwitchType::SingleOFF):
        case static_cast<uint8_t>(SwitchType::CombinationOFF):
            packet.data[1] = 0x00;
            break;

        case static_cast<uint8_t>(SwitchType::SingleONOFF):
        case static_cast<uint8_t>(SwitchType::CombinationONOFF):
            packet.data[1] = state ? 0x64 : 0x00;
            break;
        }

        packet.data[2] = function[5];
        packet.data[3] = function[6];
        break;

    case OperationType::CurtainSwitch:
    case OperationType::GPRSControl:
        packet.data[0] = function[3];
        packet.data[1] = function[4];
        break;

    case OperationType::PanelControl:
        packet.data[0] = function[3];
        packet.data[1] = function[4];
        packet.data[2] = function[5];
        packet.data[3] = function[6];
        break;

    case OperationType::BroadcastScene:
    case OperationType::BroadcastChannel:
    case OperationType::SecurityModule:
    case OperationType::MusicControl:
        // packet.data[0] = function[3];
        // packet.data[1] = function[4];
        // packet.data[2] = function[5];
        // packet.data[3] = function[6];
        break;

    default:
        break;
    }

    return len;
}

void InputModule::handleUniversalSwitch(const BusproFrame &frame)
{
    // UNIVERSAL_SWITCH: param1 = switch no (1-based channel), param2 = status (1=enable, 0=disable)
    if (frame.payloadLen < 2)
        return;

    const uint8_t switchNo = frame.payload[0];
    const uint8_t status = frame.payload[1];

    switch (switchNo)
    {
    case 251:
        inputEnable_[0] = status;
        break;
    case 252:
        inputEnable_[1] = status;
        break;
    case 253:
        inputEnable_[2] = status;
        break;
    case 254:
        inputEnable_[3] = status;
        break;

    case 255:
        inputEnable_[0] = 1;
        inputEnable_[1] = 1;
        inputEnable_[2] = 1;
        inputEnable_[3] = 1;
        break;

    default:
        break;
    }

    syncValues();

    sendSuccess(BusproOp::UNIVERSAL_SWITCH.resp(), frame.srcAddress);
}