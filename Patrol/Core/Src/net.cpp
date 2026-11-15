/**
 * net.cpp - W5500 (SPI1) + UDP memakai WIZnet ioLibrary_Driver.
 *   SPI1 : PB3 = SCK, PB4 = MISO, PB5 = MOSI
 *   PA15 = CS (software), PB7 = RST
 *   Socket 0 = UDP di CMD_PORT
 */
#include "net.h"
#include "config.h"

extern "C" {
#include "wizchip_conf.h"
#include "socket.h"
}

extern SPI_HandleTypeDef hspi1;

#define UDP_SOCKET  0

static const uint8_t kPcIp[4] = PC_IP;

/* ---------- callback SPI untuk ioLibrary ---------- */
static void cbCsSelect(void)   { HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_RESET); }
static void cbCsDeselect(void) { HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET); }

static uint8_t cbReadByte(void)
{
    uint8_t tx = 0xFF, rx = 0;
    HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 100);
    return rx;
}

static void cbWriteByte(uint8_t b)
{
    HAL_SPI_Transmit(&hspi1, &b, 1, 100);
}

static void cbReadBurst(uint8_t *buf, uint16_t len)
{
    HAL_SPI_Receive(&hspi1, buf, len, 1000);
}

static void cbWriteBurst(uint8_t *buf, uint16_t len)
{
    HAL_SPI_Transmit(&hspi1, buf, len, 1000);
}

static bool openSocket(void)
{
    return socket(UDP_SOCKET, Sn_MR_UDP, CMD_PORT, 0) == UDP_SOCKET;
}

bool Net_Init(void)
{
    /* Reset hardware W5500 */
    HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(150);

    reg_wizchip_cs_cbfunc(cbCsSelect, cbCsDeselect);
    reg_wizchip_spi_cbfunc(cbReadByte, cbWriteByte);
    reg_wizchip_spiburst_cbfunc(cbReadBurst, cbWriteBurst);

    uint8_t bufSize[2][8] = { {2, 2, 2, 2, 2, 2, 2, 2}, {2, 2, 2, 2, 2, 2, 2, 2} };   /* KB per socket */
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

    /* Percepat timeout ARP/kirim jika PC tidak ada: 3 x 100 ms */
    wiz_NetTimeout_t to;
    to.retry_cnt = 2;
    to.time_100us = 1000;
    ctlnetwork(CN_SET_TIMEOUT, &to);

    return openSocket();
}

bool Net_LinkUp(void)
{
    return wizphy_getphylink() == PHY_LINK_ON;
}

bool Net_PollCommand(CmdPacket *out)
{
    bool got = false;

    if (getSn_SR(UDP_SOCKET) != SOCK_UDP) {       /* socket tertutup -> buka lagi */
        openSocket();
        return false;
    }

    /* kuras semua paket yang menunggu, simpan yang valid dan terbaru */
    while (getSn_RX_RSR(UDP_SOCKET) > 0) {
        uint8_t  buf[32];
        uint8_t  srcIp[4];
        uint16_t srcPort = 0;
        int32_t  n = recvfrom(UDP_SOCKET, buf, sizeof buf, srcIp, &srcPort);
        if (n == (int32_t)sizeof(CmdPacket)) {
            const CmdPacket *p = (const CmdPacket *)buf;
            if (p->magic0 == CMD_MAGIC0 && p->magic1 == CMD_MAGIC1 &&
                p->chk == proto_xor(p, sizeof(CmdPacket) - 1U)) {
                *out = *p;
                got = true;
            }
        } else if (n <= 0) {
            break;
        }
    }
    return got;
}

void Net_SendTelemetry(const TelemPacket *pkt)
{
    uint8_t ip[4] = PC_IP;
    (void)kPcIp;
    sendto(UDP_SOCKET, (uint8_t *)pkt, sizeof(TelemPacket), ip, TELEM_PORT);
}
