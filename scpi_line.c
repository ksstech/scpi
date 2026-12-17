// SPDX-License-Identifier: MIT
// scpi_line.c - Copyright (c) 2026 - André M Maree / KSS Technologies (Pty) Ltd. See include/scpi.h.
//
// The one line assembler for every transport, and the line lock: one line runs at a time across all transports.
// Origin: ate-esp-testbed jig/main/scpi.c (xScpiAsmFeed, 0.5.1.136) and scpi_cmds.c (xScpiLineTake, 0.5.1.78).
// Testbed: the lock also selected the channel; here the channel is in each scpi_t (psCtx->Chan).

#include <string.h>
#include "scpi.h"

// ######################################### assembler #############################################

void vScpiAsmInit(scpi_asm_t * a) { memset(a, 0, sizeof(*a)); }

int xScpiAsmFeed(scpi_asm_t * a, uint8_t c) {
	if (a->bDone) {										// the previous line was handed out: start the next one (bCr stays:
		a->bDone = 0; a->Len = 0; a->bOver = 0; a->bCtl = 0; a->Err = 0;	// it pairs a CR LF)
	}
	if (c == '\n' && a->bCr) { a->bCr = 0; return scpiASM_MORE; }
	a->bCr = (c == '\r');
	if (c == '\r' || c == '\n') {
		if (a->Len == 0 && !a->bOver && !a->bCtl) return scpiASM_MORE;
		a->bDone = 1;
		if (a->bOver) { a->Err = -363; return scpiASM_REJECT; }
		if (a->bCtl) { a->Err = -102; return scpiASM_REJECT; }
		a->acBuf[a->Len] = 0;
		return scpiASM_LINE;
	}
	if (c == 0x08 || c == 0x7F) {
		if (a->Len && !a->bOver) --a->Len;
		return scpiASM_MORE;
	}
	if (c == '\t' || c >= 0x20) {
		if (a->Len < scpiLINE_MAX) a->acBuf[a->Len++] = (char) c; else a->bOver = 1;
		return scpiASM_MORE;
	}
	a->bCtl = 1;
	return scpiASM_MORE;
}

// ######################################### line lock #############################################

#ifdef ESP_PLATFORM
	#include "freertos/FreeRTOS.h"
	#include "freertos/semphr.h"

	static StaticSemaphore_t sLockBuf;
	static SemaphoreHandle_t hLock;
	static portMUX_TYPE sLockInit = portMUX_INITIALIZER_UNLOCKED;

	int xScpiLineTake(int TmoMs) {
		if (hLock == NULL) {							// the first use may come from any task
			taskENTER_CRITICAL(&sLockInit);
			if (hLock == NULL) hLock = xSemaphoreCreateMutexStatic(&sLockBuf);
			taskEXIT_CRITICAL(&sLockInit);
		}
		return xSemaphoreTake(hLock, TmoMs < 0 ? portMAX_DELAY : pdMS_TO_TICKS(TmoMs)) == pdTRUE ? 0 : -1;
	}

	void vScpiLineGive(void) { if (hLock) xSemaphoreGive(hLock); }
#else
	// Host build (native tests): one thread, no wait. A second take without a give fails at once.
	static int iHeld;
	int xScpiLineTake(int TmoMs) { (void) TmoMs; if (iHeld) return -1; iHeld = 1; return 0; }
	void vScpiLineGive(void) { iHeld = 0; }
#endif

int xScpiAsmRun(scpi_t * x, scpi_asm_t * a, int Rv, int TmoMs) {
	if (Rv == scpiASM_MORE) return 0;
	if (xScpiLineTake(TmoMs) != 0) return -1;
	if (Rv == scpiASM_LINE) vScpiExec(x, a->acBuf);
	else vScpiError(x, a->Err, NULL);					// too long or a control character: nothing ran, the error is queued
	vScpiLineGive();
	return 0;
}
