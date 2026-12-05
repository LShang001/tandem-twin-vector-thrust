#include "CrsfSerial.h"

// 通道帧 payload 的线宽由 16 通道 × 11 bit 决定，必须恰好 22 字节。
// 长度校验与解包循环都依赖这个常量，改结构体时必须同步（见 processPacketIn）。
static_assert(sizeof(crsf_channels_t) == 22,
              "CRSF 通道帧 payload 必须是 16×11bit = 22 字节");
static_assert(sizeof(crsfLinkStatistics_t) == 10,
              "CRSF 链路统计帧 payload 必须是 10 字节");
static_assert(sizeof(crsf_sensor_gps_t) == 15,
              "CRSF GPS 帧 payload 必须是 15 字节");

// static void hexdump(void *p, size_t len)
// {
//     char *data = (char *)p;
//     while (len > 0)
//     {
//         uint8_t linepos = 0;
//         char* linestart = data;
//         // Binary part
//         while (len > 0 && linepos < 16)
//         {
//             if (*data < 0x0f)
//             Serial.write('0');
//             Serial.print(*data, HEX);
//             Serial.write(' ');
//             ++data;
//             ++linepos;
//             --len;
//         }

//         // Spacer to align last line
//         for (uint8_t i = linepos; i < 16; ++i)
//             Serial.print("   ");

//         // ASCII part
//         for (uint8_t i = 0; i < linepos; ++i)
//             Serial.write((linestart[i] < ' ') ? '.' : linestart[i]);
//         Serial.println();
//     }
// }

CrsfSerial::CrsfSerial(HardwareSerial &port, uint32_t baud) :
    _port(port), _crc(0xd5), _baud(baud),
    _lastReceive(0), _lastChannelsPacket(0), _linkIsUp(false),
    _passthroughBaud(0)
{}

void CrsfSerial::begin(uint32_t baud)
{
    // ★ 2026-11-25：显式传参时必须同步 _baud。
    //   原实现的缺陷：begin(460800) 只重开串口、不更新 _baud，导致
    //   ① getBaud() 与实际速率不一致；② 之后任何无参 begin() 会用旧的
    //   _baud（出厂 420000）重开串口，静默把调用方设的速率覆盖掉
    //   （实测症状：ELRS MAVLink 模式 460800 被覆盖回 420000，frames 恒 0）。
    if (baud != 0)
    {
        _baud = baud;
    }
    _port.begin(_baud);
}

/**
 * @brief 字节注入入口（HIL 台架）：与 handleSerialIn() 逐字节逻辑一致，只是数据源换成调用方
 *
 * @note 与 handleSerialIn 的唯一差别是这里不读 _port；末尾同样跑一次
 *       checkPacketTimeout() / checkLinkDown()，保证超时与断链语义与真实链路一致。
 */
void CrsfSerial::injectBytes(const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; ++i)
    {
        const uint8_t b = buf[i];
        _lastReceive = millis();

        if (getPassthroughMode())
        {
            if (onOobData)
                onOobData(b);
            continue;
        }

        _rxBuf[_rxBufPos++] = b;
        handleByteReceived();

        if (_rxBufPos == (sizeof(_rxBuf) / sizeof(_rxBuf[0])))
        {
            _bufferResyncs++;
            _rxBufPos = 0;
        }
    }

    checkPacketTimeout();
    checkLinkDown();
}

// Call from main loop to update
void CrsfSerial::loop()
{
    handleSerialIn();
}

void CrsfSerial::handleSerialIn()
{
    while (_port.available())
    {
        uint8_t b = _port.read();
        _lastReceive = millis();

        if (getPassthroughMode())
        {
            if (onOobData)
                onOobData(b);
            continue;
        }

        _rxBuf[_rxBufPos++] = b;
        handleByteReceived();

        if (_rxBufPos == (sizeof(_rxBuf)/sizeof(_rxBuf[0])))
        {
            // Packet buffer filled and no valid packet found, dump the whole thing
            _bufferResyncs++;
            _rxBufPos = 0;
        }
    }

    checkPacketTimeout();
    checkLinkDown();
}

/**
 * @brief 帧首字节是否落在 CRSF 设备地址表内
 * @details 地址取值来自 crsf_addr_e。白名单取**全部已定义地址**而不是只留
 *          "飞控/接收机"两个：宁可放宽（随机字节通过率 13/256）也不误杀真实
 *          接收机的地址；误杀会让整条 RC 失联，代价远大于重同步慢几拍。
 * @param a 候选帧首字节
 * @return 命中地址表返回 true
 */
static bool isCrsfSyncAddress(uint8_t a)
{
    switch (a)
    {
    case CRSF_ADDRESS_BROADCAST:
    case CRSF_ADDRESS_USB:
    case CRSF_ADDRESS_TBS_CORE_PNP_PRO:
    case CRSF_ADDRESS_RESERVED1:
    case CRSF_ADDRESS_CURRENT_SENSOR:
    case CRSF_ADDRESS_GPS:
    case CRSF_ADDRESS_TBS_BLACKBOX:
    case CRSF_ADDRESS_FLIGHT_CONTROLLER:
    case CRSF_ADDRESS_RESERVED2:
    case CRSF_ADDRESS_RACE_TAG:
    case CRSF_ADDRESS_RADIO_TRANSMITTER:
    case CRSF_ADDRESS_CRSF_RECEIVER:
    case CRSF_ADDRESS_CRSF_TRANSMITTER:
        return true;
    default:
        return false;
    }
}

void CrsfSerial::handleByteReceived()
{
    bool reprocess;
    do
    {
        reprocess = false;

        // ★ 2026-11-26：帧首地址白名单。
        //   原实现不看首字节，坏帧后只能靠"长度合理 + CRC 通过"逐字节滑窗，
        //   实测要滑过约一整帧（~26 字节、3 次 CRC 错 + 5 次长度错）才重新对齐，
        //   期间紧随的第一帧好帧会被吞掉。首字节不在地址表内就直接滑一个字节，
        //   随机数据里 95% 的字节在这里被一步淘汰，对齐速度提升约一个数量级。
        //   白名单覆盖 crsf_addr_e 全部定义值，不会误杀合法接收机。
        if (_rxBufPos > 0 && !isCrsfSyncAddress(_rxBuf[0]))
        {
            ++_addrErrors;
            shiftRxBuffer(1);
            reprocess = (_rxBufPos > 0);
            continue;
        }
        if (_rxBufPos > 1)
        {
            uint8_t len = _rxBuf[1];
            // Sanity check the declared length isn't outside Type + X{1,CRSF_MAX_PAYLOAD_LEN} + CRC
            // assumes there never will be a CRSF message that just has a type and no data (X)
            if (len < 3 || len > (CRSF_MAX_PAYLOAD_LEN + 2))
            {
                _lenErrors++;
                shiftRxBuffer(1);
                reprocess = true;
            }

            else if (_rxBufPos >= (len + 2))
            {
                uint8_t inCrc = _rxBuf[2 + len - 1];
                uint8_t crc = _crc.calc(&_rxBuf[2], len - 1);
                if (crc == inCrc)
                {
                    _packetsIn++;
                    _lastFrameAddr = _rxBuf[0]; // 接线/配置诊断：最后一条合法帧的首地址
                    processPacketIn(len);
                    shiftRxBuffer(len + 2);
                    reprocess = true;
                }
                else
                {
                    _crcErrors++;
                    shiftRxBuffer(1);
                    reprocess = true;
                }
            }  // if complete packet
        } // if pos > 1
    } while (reprocess);
}

void CrsfSerial::checkPacketTimeout()
{
    // If we haven't received data in a long time, flush the buffer a byte at a time (to trigger shiftyByte)
    if (_rxBufPos > 0 && millis() - _lastReceive > CRSF_PACKET_TIMEOUT_MS)
        while (_rxBufPos)
            shiftRxBuffer(1);
}

void CrsfSerial::checkLinkDown()
{
    if (_linkIsUp && millis() - _lastChannelsPacket > CRSF_FAILSAFE_STAGE1_MS)
    {
        if (onLinkDown)
            onLinkDown();
        _linkIsUp = false;
    }
}

void CrsfSerial::processPacketIn(uint8_t len)
{
    const crsf_header_t *hdr = (crsf_header_t *)_rxBuf;

    // ★ 2026-11-26：按帧类型校验声明长度，不足则丢弃并计长度错。
    //   原实现只在外层检查 3 ≤ len ≤ 62，三个 packetXxx 处理函数都按"payload
    //   一定够长"直接读固定字节数（通道帧要读满 16×11bit = 22 字节）。一旦干扰
    //   凑出 type 匹配 + 声明长度偏短 + CRC 恰好通过（1/256），就会越过 _rxBuf
    //   尾部去读相邻成员，把垃圾当通道值喂进控制层。长度校验放在解析之前，
    //   命中时直接返回、由调用方的 shiftRxBuffer 继续滑窗重同步。
    uint8_t payload_min = 0;
    switch (hdr->type)
    {
    case CRSF_FRAMETYPE_RC_CHANNELS_PACKED:
        payload_min = static_cast<uint8_t>(sizeof(crsf_channels_t));
        break;
    case CRSF_FRAMETYPE_GPS:
        payload_min = static_cast<uint8_t>(sizeof(crsf_sensor_gps_t));
        break;
    case CRSF_FRAMETYPE_LINK_STATISTICS:
        payload_min = static_cast<uint8_t>(sizeof(crsfLinkStatistics_t));
        break;
    default:
        break;
    }
    // len 统计的是 type + payload + crc，payload 实际长度 = len - 2
    if (payload_min != 0 && len < static_cast<uint8_t>(payload_min + 2))
    {
        _lenErrors++;
        return;
    }

    switch (hdr->type)
    {
    case CRSF_FRAMETYPE_GPS:
        packetGps(hdr);
        break;
    case CRSF_FRAMETYPE_RC_CHANNELS_PACKED:
        packetChannelsPacked(hdr);
        break;
    case CRSF_FRAMETYPE_LINK_STATISTICS:
        packetLinkStatistics(hdr);
        break;
    default:
        break;
    }
}

// Shift the bytes in the RxBuf down by cnt bytes
void CrsfSerial::shiftRxBuffer(uint8_t cnt)
{
    // If removing the whole thing, just set pos to 0
    if (cnt >= _rxBufPos)
    {
        _rxBufPos = 0;
        return;
    }

    if (cnt == 1 && onOobData)
        onOobData(_rxBuf[0]);

    // Otherwise do the slow shift down
    uint8_t *src = &_rxBuf[cnt];
    uint8_t *dst = &_rxBuf[0];
    _rxBufPos -= cnt;
    uint8_t left = _rxBufPos;
    while (left--)
        *dst++ = *src++;
}

void CrsfSerial::packetChannelsPacked(const crsf_header_t *p)
{
    // Unpack CRSF channel data stored bytewise 11 bits / channel
    // Code assumes there is enough payload for all the channels
    constexpr unsigned inputMask = (1 << CRSF_BITS_PER_CHANNEL) - 1;
    const uint8_t *buf = p->data;
    unsigned scratch = 0; 
    unsigned bitsInScratch = 0;
    for (unsigned ch=0; ch<CRSF_NUM_CHANNELS; ++ch)
    {
        while (bitsInScratch < CRSF_BITS_PER_CHANNEL)
        {
            scratch |= (*buf++) << bitsInScratch;
            bitsInScratch += 8;
        }

        _channels[ch] = CRSF_to_US(scratch & inputMask);
        scratch >>= CRSF_BITS_PER_CHANNEL;
        bitsInScratch -= CRSF_BITS_PER_CHANNEL;
    }

    if (!_linkIsUp && onLinkUp)
        onLinkUp();
    _linkIsUp = true;
    _lastChannelsPacket = millis();
    _channelPackets++;

    if (onPacketChannels)
        onPacketChannels();
}

void CrsfSerial::packetLinkStatistics(const crsf_header_t *p)
{
    const crsfLinkStatistics_t *link = (crsfLinkStatistics_t *)p->data;
    memcpy(&_linkStatistics, link, sizeof(_linkStatistics));

    // This is for the TX, but checkLinkDown() will keep triggering
    // due to no channels coming in, so this is disabled for now
    // because the timeout needs to be a function of packet rate
    // bool linkIsUp = _linkStatistics.uplink_Link_quality != 0;
    // if (linkIsUp != _linkIsUp)
    // {
    //     _linkIsUp = linkIsUp;
    //     if (_linkIsUp && onLinkUp)
    //         onLinkUp();
    //     else if (!_linkIsUp && onLinkDown)
    //         onLinkDown();
    // }

    if (onPacketLinkStatistics)
        onPacketLinkStatistics(&_linkStatistics);
}

void CrsfSerial::packetGps(const crsf_header_t *p)
{
    const crsf_sensor_gps_t *gps = (crsf_sensor_gps_t *)p->data;
    _gpsSensor.latitude = be32toh(gps->latitude);
    _gpsSensor.longitude = be32toh(gps->longitude);
    _gpsSensor.groundspeed = be16toh(gps->groundspeed);
    _gpsSensor.heading = be16toh(gps->heading);
    _gpsSensor.altitude = be16toh(gps->altitude);
    _gpsSensor.satellites = gps->satellites;

    if (onPacketGps)
        onPacketGps(&_gpsSensor);
}

void CrsfSerial::write(uint8_t b)
{
    _port.write(b);
}

void CrsfSerial::write(const uint8_t *buf, size_t len)
{
    _port.write(buf, len);
}

void CrsfSerial::queuePacket(uint8_t type, const void *payload, uint8_t len)
{
    if (getPassthroughMode())
        return;
    if (len > CRSF_MAX_PAYLOAD_LEN)
        return;

    uint8_t buf[CRSF_MAX_PACKET_SIZE];
    buf[0] = CRSF_SYNC_BYTE;
    buf[1] = len + 2; // type + payload + crc
    buf[2] = type;
    memcpy(&buf[3], payload, len);
    buf[len+3] = _crc.calc(&buf[2], len + 1);

    write(buf, len + 4);
}

/***
 * @brief: Write 16 channels out as a handset would
 * @details:    TX ONLY! Packs the us channel data which has been set with setChannel()
 *              and writes it to the connected CRSF transmitter module.
 *              External CRSF transmitters are usually half duplex inverted
 *              and also scheduled by the module sending timing data, this
 *              code handles none of that. This will, however, get a
 *              transmitter to start transmitting channels.
 */
void CrsfSerial::queuePacketChannels()
{
   // 11 bits per channel * 16 channels = 176 bits = 22 bytes
    uint8_t packedChannels[(CRSF_NUM_CHANNELS * CRSF_BITS_PER_CHANNEL + 7) / 8];
    uint8_t *pbuf = packedChannels;

    // Pack 11 bit channels low byte first into packedChannels
    uint32_t scratch = 0;
    uint32_t bitsInScratch = 0;
    for (unsigned ch=0; ch<CRSF_NUM_CHANNELS; ++ch)
    {
        uint32_t crsfVal = US_to_CRSF(_channels[ch]);
        scratch |= crsfVal << bitsInScratch;
        bitsInScratch += CRSF_BITS_PER_CHANNEL;
        while (bitsInScratch > 8)
        {
            *pbuf++ = scratch;
            scratch >>= 8;
            bitsInScratch -= 8;
        }
    }

    queuePacket(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, packedChannels, sizeof(packedChannels));
}

/**
 * @brief   Enter passthrough mode (serial sent directly to shiftybyte),
 *          optionally changing the baud rate used during passthrough mode
 * @param val
 *          True to start passthrough mode, false to resume processing CRSF
 * @param passthroughBaud
 *          New baud rate for passthrough mode, or 0 to not change baud
 *          Not used if disabling passthough
*/
void CrsfSerial::setPassthroughMode(bool val, uint32_t passthroughBaud)
{
    if (val)
    {
        // If not requesting any baud change
        if (passthroughBaud == 0)
        {
            // Enter passthrough mode if not yet
            if (_passthroughBaud == 0)
                _passthroughBaud = _baud;
            return;
        }

        _passthroughBaud = passthroughBaud;
    }
    else
    {
        // Not in passthrough, can't leave it any harder than we already are
        if (_passthroughBaud == 0)
            return;

        // Leaving passthrough, but going back to same baud, just disable
        if (_passthroughBaud == _baud)
        {
            _passthroughBaud = 0;
            return;
        }

        _passthroughBaud = 0;
    }

    // Can only get here if baud is changing, close and reopen the port
    _port.end(); // assumes flush()
    begin(_passthroughBaud);
}
