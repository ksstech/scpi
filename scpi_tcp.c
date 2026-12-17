// SPDX-License-Identifier: MIT
// scpi_tcp.c - Copyright (c) 2026 - André M Maree / KSS Technologies (Pty) Ltd. See include/scpi.h.
//
// SCPI-RAW server (ESP-IDF, lwIP). No prompt, no echo, nothing unsolicited: a query gives one line, a set gives nothing.
// ONE session: while it is live, a second connection is accepted and closed at once, without a byte (testbed 0.5.1.52:
// the controller owns the session; a new connection must not displace it). SO_KEEPALIVE 10 s / 5 s / 3 probes frees the
// port about 25 s after a peer that dies without a FIN. The session is dropped after cfg TcpIdleS without new input.
//
// Origin: ate-esp-testbed jig/main/scpi_tcp.c. Changes: port, idle time, task core, priority and stack from scpi_cfg_t;
// every line runs through xScpiAsmRun (the line lock). Testbed: also a raw block reader (MMEMory:DATA); not here.

#ifdef ESP_PLATFORM

#include <errno.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "scpi.h"

#define KEEP_IDLE_S		10
#define KEEP_INTVL_S	5
#define KEEP_CNT		3

static const char * const TAG = "scpi";
static volatile int iFd = -1;							// the session socket, -1 = none
static volatile bool bUp;								// listening
static bool bSendErr;									// M4: send failed / timed out -> close session

static int xWrite(const void * p, int n, void * pvUd) {
	if (bSendErr) return -1;
	int fd = (int) (intptr_t) pvUd;
	const char * b = p;
	int Done = 0;
	while (fd >= 0 && Done < n) {						// a blocking send can return less than asked
		int r = send(fd, b + Done, (size_t) (n - Done), 0);
		if (r <= 0) { bSendErr = true; return -1; }
		Done += r;
	}
	return n;
}

static int xListen(uint16_t Port) {
	int s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (s < 0) return -1;
	int On = 1;
	setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &On, sizeof(On));
	struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(Port), .sin_addr.s_addr = htonl(INADDR_ANY) };
	if (bind(s, (struct sockaddr *) &sa, sizeof(sa)) < 0 || listen(s, 1) < 0) {
		close(s);
		return -1;
	}
	return s;
}

// No Nagle (one write per reply line leaves as one segment), 1 s receive timeout, 2 s send timeout, keepalive.
static void vSessionOpts(int fd) {
	int On = 1, Ki = KEEP_IDLE_S, Kn = KEEP_INTVL_S, Kc = KEEP_CNT;
	setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &On, sizeof(On));
	struct timeval tv = { .tv_sec = 1 };
	setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	struct timeval stv = { .tv_sec = 2 };				// M4: bound stalled zero-window peer so line lock is released
	setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));
	setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &On, sizeof(On));
	setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &Ki, sizeof(Ki));
	setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &Kn, sizeof(Kn));
	setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &Kc, sizeof(Kc));
}

static void vTcpTask(void * pv) {
	(void) pv;
	const scpi_cfg_t * c = psScpiCfg();
	uint16_t Port = c->TcpPort ? c->TcpPort : 5025;
	TickType_t tIdle = pdMS_TO_TICKS((c->TcpIdleS ? c->TcpIdleS : 60) * 1000UL);
	int lfd = xListen(Port);
	bUp = (lfd >= 0);
	if (lfd < 0) {
		ESP_LOGE(TAG, "tcp/%u listen failed (%d)", Port, errno);
		vTaskDelete(NULL);
		return;
	}
	ESP_LOGI(TAG, "SCPI-RAW on tcp/%u", Port);
	static scpi_asm_t sAsm;
	static scpi_t sCtx;									// static: the 1 KB reply buffer stays off the task stack
	uint8_t Buf[128];
	for (;;) {
		int nfd = accept(lfd, NULL, NULL);
		if (nfd < 0) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
		vSessionOpts(nfd);
		bSendErr = false;
		iFd = nfd;
		vScpiAsmInit(&sAsm);
		memset(&sCtx, 0, sizeof(sCtx));
		sCtx.pfWrite = xWrite;
		sCtx.pvUd = (void *) (intptr_t) nfd;
		sCtx.Chan = 0;
		TickType_t tActive = xTaskGetTickCount();
		for (;;) {
			fd_set rf;
			FD_ZERO(&rf);
			FD_SET(lfd, &rf);
			FD_SET(nfd, &rf);
			struct timeval stv = { .tv_sec = 1 };
			int sr = select((lfd > nfd ? lfd : nfd) + 1, &rf, NULL, NULL, &stv);
			if (sr < 0 && errno != EINTR) break;
			if (sr > 0 && FD_ISSET(lfd, &rf)) {			// a second connection: closed without a byte
				int rfd = accept(lfd, NULL, NULL);
				if (rfd >= 0) close(rfd);
				if (!FD_ISSET(nfd, &rf)) continue;
			}
			if (sr <= 0 || !FD_ISSET(nfd, &rf)) {
				if ((xTaskGetTickCount() - tActive) > tIdle) break;
				continue;
			}
			int n = recv(nfd, Buf, sizeof(Buf), 0);
			if (n == 0 || (n < 0 && errno != EWOULDBLOCK && errno != EAGAIN && errno != EINTR)) break;	// FIN, reset, keepalive
			if (n < 0) continue;
			for (int i = 0; i < n && !bSendErr; ++i) (void) xScpiAsmRun(&sCtx, &sAsm, xScpiAsmFeed(&sAsm, Buf[i]), -1);
			if (bSendErr) break;						// M4: drop stalled peer immediately
			tActive = xTaskGetTickCount();				// idle = no NEW input: a handler that blocked long (*OPC?) must not
		}												// close the session on return (testbed 0.5.1.53)
		iFd = -1;
		close(nfd);
	}
}

int xScpiTcpStart(void) {
	const scpi_cfg_t * c = psScpiCfg();
	BaseType_t rv = xTaskCreatePinnedToCore(vTcpTask, "scpi_tcp", c->TcpStack ? c->TcpStack : 6144, NULL,
		c->TcpPrio ? c->TcpPrio : 5, NULL, c->TcpCore);
	return rv == pdPASS ? 0 : -1;
}

bool bScpiTcpUp(void) { return bUp; }
bool bScpiTcpSession(void) { return iFd >= 0; }

#endif
