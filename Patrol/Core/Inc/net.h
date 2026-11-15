#ifndef NET_H
#define NET_H

#include "main.h"
#include "protocol.h"

/* W5500 lewat SPI1: PB3 = SCK, PB4 = MISO, PB5 = MOSI, PA15 = CS, PB7 = RST */
bool Net_Init(void);                              /* false jika W5500 tidak terdeteksi */
bool Net_LinkUp(void);                            /* kabel Ethernet tersambung */
bool Net_PollCommand(CmdPacket *out);             /* true jika ada paket perintah valid (terbaru) */
void Net_SendTelemetry(const TelemPacket *pkt);   /* kirim ke PC_IP:TELEM_PORT */

#endif
