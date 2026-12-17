/**
 * net.cpp - W5500 (SPI1) + UDP memakai WIZnet ioLibrary_Driver.
 *   SPI1 : PB3 = SCK, PB4 = MISO, PB5 = MOSI
 *   PA15 = CS (software), PB7 = RST
 *   Socket 0 = UDP di CMD_PORT (RX dan TX non-blocking)
 */
#include "net.h"
#include "config.h"

extern "C" {
#include "wizchip_conf.h"
#include "socket.h"
}

extern SPI_HandleTypeDef hspi1;

#define UDP_SOCKET  0

namespace {

enum NetResetState : uint8_t {
    NET_RST_IDLE = 0,
    NET_RST_LOW,
    NET_RST_WAIT
};

NetResetState s_initState = NET_RST_IDLE;
uint32_t      s_initTick  = 0;
bool          s_txPending = false;
uint32_t      s_txStartMs = 0;

void cbCsSelect(void)   { HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_RESET); }
void cbCsDeselect(void) { HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET); }

uint8_t cbReadByte(void)
{
    uint8_t tx = 0xFF, rx = 0;
    HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 50);
    return rx;
}

void cbWriteByte(uint8_t b)
{
    HAL_SPI_Transmit(&hspi1, &b, 1, 50);
}

void cbReadBurst(uint8_t *buf, uint16_t len)
{
    HAL_SPI_Receive(&hspi1, buf, len, 200);
}

void cbWriteBurst(uint8_t *buf, uint16_t len)
{
    HAL_SPI_Transmit(&hspi1, buf, len, 200);
}

bool openSocket(void)
{
    s_txPending = false;
    if (socket(UDP_SOCKET, Sn_MR_UDP, CMD_PORT, 0) != UDP_SOCKET) {
        return false;
    }
    uint8_t nb = SOCK_IO_NONBLOCK;
    ctlsocket(UDP_SOCKET, CS_SET_IOMODE, &nb);
    return true;
}

bool netConfigure(void)
{
    s_txPending = false;
    reg_wizchip_cs_cbfunc(cbCsSelect, cbCsDeselect);
    reg_wizchip_spi_cbfunc(cbReadByte, cbWriteByte);
    reg_wizchip_spiburst_cbfunc(cbReadBurst, cbWriteBurst);

    uint8_t bufSize[2][8] = { {2, 2, 2, 2, 2, 2, 2, 2}, {2, 2, 2, 2, 2, 2, 2, 2} };
    if (wizchip_init(bufSize[0], bufSize[1]) != 0) {
        return false;
    }
    if (getVERSIONR() != 0x04) {          /* W5500 selalu membalas 0x04 */
        return false;
    }

    wiz_NetInfo info = {};
    const uint8_t mac[6] = NET_MAC, ip[4] = NET_IP, sn[4] = NET_SUBNET, gw[4] = NET_GATEWAY, dns[4] = NET_DNS;
    for (int i = 0; i < 6; i++) { info.mac[i] = mac[i]; }
    for (int i = 0; i < 4; i++) { info.ip[i] = ip[i]; info.sn[i] = sn[i]; info.gw[i] = gw[i]; info.dns[i] = dns[i]; }
    info.dhcp = NETINFO_STATIC;
    wizchip_setnetinfo(&info);

    /* Timeout ARP/TX harus lebih singkat dari periode telemetri */
    wiz_NetTimeout_t to;
    to.retry_cnt  = 1;
    to.time_100us = 200;
    ctlnetwork(CN_SET_TIMEOUT, &to);

    return openSocket();
}

} // namespace

bool Net_Init(void)
{
    s_initState = NET_RST_IDLE;
    HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(150);
    return netConfigure();
}

bool Net_StepInit(uint32_t now)
{
    switch (s_initState) {
    case NET_RST_IDLE:
        HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_RESET);
        s_initTick  = now;
        s_initState = NET_RST_LOW;
        return false;

    case NET_RST_LOW:
        if ((now - s_initTick) >= 10U) {
            HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_SET);
            s_initTick  = now;
            s_initState = NET_RST_WAIT;
        }
        return false;

    case NET_RST_WAIT:
        if ((now - s_initTick) >= 150U) {
            s_initState = NET_RST_IDLE;
            return netConfigure();
        }
        return false;
    }
    s_initState = NET_RST_IDLE;
    return false;
}

bool Net_InitBusy(void)
{
    return s_initState != NET_RST_IDLE;
}

bool Net_IsHealthy(void)
{
    return (getVERSIONR() == 0x04) && (getSn_SR(UDP_SOCKET) == SOCK_UDP);
}

bool Net_LinkUp(void)
{
    return (getVERSIONR() == 0x04) && (wizphy_getphylink() == PHY_LINK_ON);
}

bool Net_PollCommand(CmdPacket *out)
{
    if (!out) { return false; }
    if (getSn_SR(UDP_SOCKET) != SOCK_UDP && !openSocket()) {
        return false;
    }

    bool got = false;
    /* Kuras maksimal 16 datagram per tick; hanya terima datagram utuh tepat sizeof(CmdPacket) */
    for (int iter = 0; iter < 16 && getSn_RX_RSR(UDP_SOCKET) > 0; iter++) {
        uint16_t remBefore = 0;
        getsockopt(UDP_SOCKET, SO_REMAINSIZE, &remBefore);

        uint8_t  buf[32];
        uint8_t  srcIp[4];
        uint16_t srcPort = 0;
        const int32_t n = recvfrom(UDP_SOCKET, buf, sizeof(buf), srcIp, &srcPort);
        if (n <= 0) { break; }

        uint16_t remAfter = 0;
        getsockopt(UDP_SOCKET, SO_REMAINSIZE, &remAfter);

        if (remBefore == 0U && remAfter == 0U && n == (int32_t)sizeof(CmdPacket)) {
            const CmdPacket *p = (const CmdPacket *)buf;
            if (p->magic0 == CMD_MAGIC0 && p->magic1 == CMD_MAGIC1 &&
                p->crc16 == proto_crc16(p, sizeof(CmdPacket) - sizeof(uint16_t))) {
                *out = *p;
                got = true;
            }
        }
        /* Jika ada paket korup/kebesaran > sizeof(buf), buang sisanya agar tidak diparsing ulang */
        for (int d = 0; d < 64 && remAfter > 0U; d++) {
            const int32_t r = recvfrom(UDP_SOCKET, buf, sizeof(buf), srcIp, &srcPort);
            if (r <= 0) { break; }
            getsockopt(UDP_SOCKET, SO_REMAINSIZE, &remAfter);
        }
    }
    return got;
}

void Net_SendTelemetry(const TelemPacket *pkt)
{
    if (!pkt || getSn_SR(UDP_SOCKET) != SOCK_UDP) {
        s_txPending = false;
        return;
    }

    const uint32_t now = HAL_GetTick();
    if (s_txPending) {
        const uint8_t ir = getSn_IR(UDP_SOCKET);
        if (ir & (Sn_IR_SENDOK | Sn_IR_TIMEOUT)) {
            setSn_IR(UDP_SOCKET, (uint8_t)(ir & (Sn_IR_SENDOK | Sn_IR_TIMEOUT)));
            s_txPending = false;
        } else if ((now - s_txStartMs) < 200U) {
            return;   /* TX/ARP sebelumnya masih berlangsung */
        } else {
            close(UDP_SOCKET);
            openSocket();
            return;
        }
    }

    if (getSn_CR(UDP_SOCKET) != 0U || getSn_TX_FSR(UDP_SOCKET) < sizeof(TelemPacket)) {
        return;
    }

    const uint8_t irStale = (uint8_t)(getSn_IR(UDP_SOCKET) & (Sn_IR_SENDOK | Sn_IR_TIMEOUT));
    if (irStale) { setSn_IR(UDP_SOCKET, irStale); }

    uint8_t ip[4] = PC_IP;
    setSn_DIPR(UDP_SOCKET, ip);
    setSn_DPORT(UDP_SOCKET, TELEM_PORT);
    wiz_send_data(UDP_SOCKET, (uint8_t *)pkt, (uint16_t)sizeof(TelemPacket));
    setSn_CR(UDP_SOCKET, Sn_CR_SEND);
    for (uint32_t g = 0; g < 1000U && getSn_CR(UDP_SOCKET) != 0U; g++) { }

    s_txPending = true;
    s_txStartMs = now;
}
