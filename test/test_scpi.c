// SPDX-License-Identifier: MIT
// Copyright (c) 2026 - André M Maree / KSS Technologies (Pty) Ltd.
// test_scpi.c - native tests of z-comp/scpi: scpi.c (table, parameters, errors, status, reply rule), scpi_ieee.c (kernel)
// and scpi_line.c (assembler, host lock). scpi_tcp.c is ESP-IDF only and not tested here.
// Build and run: sh test/run.sh (needs cc). The handlers below stand in for a project's tables.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "scpi.h"

static int nCheck, nFail;
#define CHECK(c) do { ++nCheck; if (!(c)) { ++nFail; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

// ############################################ transport ##########################################

static char acOut[4096];
static int nOut;
static int xWrite(const void * p, int n, void * pvUd) {
	(void) pvUd;
	if (nOut + n < (int) sizeof(acOut)) { memcpy(acOut + nOut, p, (size_t) n); nOut += n; acOut[nOut] = 0; }
	return n;
}

static scpi_t sCtx;
static bool bNoWait;
static void vCtx(int Chan) {								// a fresh context on channel Chan, output cleared
	nOut = 0;
	acOut[0] = 0;
	memset(&sCtx, 0, sizeof(sCtx));
	sCtx.pfWrite = xWrite;
	sCtx.Chan = (uint8_t) Chan;
	sCtx.bNoWait = bNoWait;
}
static void vRun(int Chan, const char * pcLine) {			// run one line on channel Chan, capture the replies
	char Line[scpiLINE_MAX + 1];
	snprintf(Line, sizeof(Line), "%s", pcLine);
	vCtx(Chan);
	vScpiExec(&sCtx, Line);
}

// Feed n bytes to the assembler; acLines gets each line as "<text>|" and each rejected line as "E<code>|".
static char acLines[1024];
static void vFeed(scpi_asm_t * a, const char * s, int n) {
	int k = 0;
	acLines[0] = 0;
	for (int i = 0; i < n; ++i) {
		int r = xScpiAsmFeed(a, (uint8_t) s[i]);
		if (r == scpiASM_LINE) k += snprintf(acLines + k, sizeof(acLines) - (size_t) k, "%.*s|", 600, a->acBuf);
		else if (r == scpiASM_REJECT) k += snprintf(acLines + k, sizeof(acLines) - (size_t) k, "E%d|", a->Err);
		if (k >= (int) sizeof(acLines)) k = (int) sizeof(acLines) - 1;
	}
}

static int xErr(int Chan) { int c; xScpiErrPop(Chan, &c, NULL, 0); return c; }	// next error code, 0 = none

// ############################################ table ##############################################

static int iState = -1, iCount, iMode = -1;
static uint32_t uMask = 0xFFFFFFFF;
static bool bMaskGiven;
static double dVolt = -1, dDel = -1;
static char acName[64], acPass[32];
static bool bChan5 = true;

static bool bChanOK(int Ch) { return Ch != 5 || bChan5; }

// device hooks of the IEEE kernel
static int nRst, nCls, iTst, iBusy, iIdleTmo = -2;
static uint32_t uOper, uQues;
static void vRst(void) { ++nRst; }
static void vCls(void) { ++nCls; }
static int xTst(void) { return iTst; }
static int xIdle(int TmoMs) { iIdleTmo = TmoMs; return iBusy ? -1 : 0; }
static uint32_t uOperCond(void) { return uOper; }
static uint32_t uQuesCond(void) { return uQues; }

static int fnOut(scpi_t * x, const scpi_val_t * v, int n) {
	(void) n; iState = v[0].i; uMask = v[1].mask; bMaskGiven = bScpiGiven(x, 1); return 0;
}
static int fnOutQ(scpi_t * x, const scpi_val_t * v, int n) {
	(void) n;
	for (int b = 0; b < 32; ++b) if ((v[0].mask >> b) & 1) vScpiReplyAdd(x, "%s%d", x->nReply ? "," : "", xScpiChanNum(b));
	return 0;
}
static int fnVolt(scpi_t * x, const scpi_val_t * v, int n) { (void) x; (void) n; dVolt = v[0].d; return 0; }
static int fnVoltQ(scpi_t * x, const scpi_val_t * v, int n) { (void) v; (void) n; vScpiReply(x, "%.3f", dVolt); return 0; }
static int fnDel(scpi_t * x, const scpi_val_t * v, int n) { (void) x; (void) n; dDel = v[0].d; return 0; }
static int fnCnt(scpi_t * x, const scpi_val_t * v, int n) { (void) x; (void) n; iCount = v[0].i; return 0; }
static int fnCntQ(scpi_t * x, const scpi_val_t * v, int n) { (void) v; (void) n; vScpiReply(x, "%d", iCount); return 0; }
static int fnMode(scpi_t * x, const scpi_val_t * v, int n) { (void) x; (void) n; iMode = v[0].i; return 0; }
static int fnName(scpi_t * x, const scpi_val_t * v, int n) { (void) x; (void) n; snprintf(acName, sizeof(acName), "%s", v[0].s); return 0; }
static int fnPass(scpi_t * x, const scpi_val_t * v, int n) { (void) x; (void) n; snprintf(acPass, sizeof(acPass), "%s", v[0].s); return 0; }
static int fnFailQ(scpi_t * x, const scpi_val_t * v, int n) { (void) v; (void) n; vScpiReply(x, "partial"); return -200; }

static const char * const apcMode[] = { "FIXed", "AUTO", NULL };
static const scpi_par_t pOut[] = { { "state", scpiT_BOOL, 0, NULL, 0, 0, 0, NULL }, { "channels", scpiT_CLIST, scpiPF_OPT, NULL, 0, 0, 0, NULL } };
static const scpi_par_t pList[] = { { "channels", scpiT_CLIST, scpiPF_OPT, NULL, 0, 0, 0, NULL } };
static const scpi_par_t pVolt[] = { { "level", scpiT_REAL, scpiPF_MMD, "V", 0.0, 25.0, 12.0, NULL } };
static const scpi_par_t pDel[] = { { "delay", scpiT_REAL, 0, "S", 0.001, 10.0, 0.05, NULL } };
static const scpi_par_t pCnt[] = { { "count", scpiT_INT, 0, NULL, 1, 100, 1, NULL } };
static const scpi_par_t pMode[] = { { "mode", scpiT_KW, 0, NULL, 0, 0, 0, apcMode } };
static const scpi_par_t pName[] = { { "name", scpiT_STR, 0, NULL, 0, 0, 0, NULL } };

static const scpi_cmd_t asCmd[] = {								// *IDN, SYST:ERR, SYST:HELP: the kernel's
	{ "OUTPut[:STATe]", 0, pOut, 2, fnOut, pList, 1, fnOutQ, "relay on/off" },
	{ "SOURce:VOLTage[:LEVel]", 0, pVolt, 1, fnVolt, NULL, 0, fnVoltQ, "level" },
	{ "[SOURce:]TIMer[:LEVel]", 0, pCnt, 1, fnCnt, NULL, 0, fnCntQ, "optional prefix" },
	{ "TEST:DELay", 0, pDel, 1, fnDel, NULL, 0, NULL, "delay" },
	{ "TEST:COUNt", 0, pCnt, 1, fnCnt, NULL, 0, fnCntQ, "count" },
	{ "TEST:MODE", 0, pMode, 1, fnMode, NULL, 0, NULL, "mode" },
	{ "TEST:NAME", 0, pName, 1, fnName, NULL, 0, NULL, "name" },
	{ "SYSTem:PASSword", scpiCF_SECRET, pName, 1, fnPass, NULL, 0, NULL, "password" },
	{ "TEST:FAIL", 0, NULL, 0, NULL, NULL, 0, fnFailQ, "a query that fails" },
};
static const scpi_table_t sTab = { "TEST", asCmd, sizeof(asCmd) / sizeof(asCmd[0]) };

// ############################################# tests #############################################

int main(void) {
	const scpi_cfg_t sCfg = { .pcIdn = "KSS,TEST,0,1", .ChanFirst = 1, .ChanLast = 6, .pfChanOK = bChanOK, .ErrDepth = 16, .nChan = 2,
		.pfRst = vRst, .pfCls = vCls, .pfTst = xTst, .pfIdle = xIdle, .pfOper = uOperCond, .pfQues = uQuesCond };
	CHECK(xScpiStart(&sCfg) == 0);
	CHECK(xScpiAdd(&sTab) == 0);

	// headers, reply rule
	vRun(0, "*IDN?");								CHECK(strcmp(acOut, "KSS,TEST,0,1\n") == 0);
	vRun(0, "*idn?");								CHECK(strcmp(acOut, "KSS,TEST,0,1\n") == 0);
	vRun(0, "*IDN?;TEST:COUN?");					CHECK(strcmp(acOut, "KSS,TEST,0,1\n0\n") == 0);
	vRun(0, "OUTPU ON");							CHECK(nOut == 0 && xErr(0) == -113);		// partial long form
	vRun(0, "VOLT 3");								CHECK(xErr(0) == -113);						// SOURce is not optional
	vRun(0, "TIM 12;TIM?");							CHECK(strcmp(acOut, "12\n") == 0);			// optional [SOURce:] omitted
	vRun(0, "SOUR:TIM 34;SOUR:TIM?");				CHECK(strcmp(acOut, "34\n") == 0);			// optional [SOURce:] short form
	vRun(0, "SOURCE:TIMER:LEVEL 56;SOURCE:TIMER?");	CHECK(strcmp(acOut, "56\n") == 0);			// optional [SOURce:] long form
	vRun(0, "TEST:COUN ?");							CHECK(nOut == 0 && xErr(0) == -102);		// "HDR ?" is not a query
	vRun(0, "TEST:FAIL?");							CHECK(strcmp(acOut, "\n") == 0 && xErr(0) == -200);	// empty line, error queued
	vRun(0, "NOPE?");								CHECK(strcmp(acOut, "\n") == 0 && xErr(0) == -113);

	// BOOL + CLIST, optional parameter, Given
	vRun(0, "OUTP ON,(@1:3)");						CHECK(nOut == 0 && iState == 1 && uMask == 0x7 && bMaskGiven);
	vRun(0, "OUTPUT:STATE OFF");					CHECK(iState == 0 && uMask == 0 && !bMaskGiven);
	vRun(0, "OUTP 1,(@6,2)");						CHECK(iState == 1 && uMask == ((1u << 5) | (1u << 1)));
	vRun(0, "OUTP? (@4,2)");						CHECK(strcmp(acOut, "2,4\n") == 0);
	vRun(0, "OUTP ON,(@7)");						CHECK(xErr(0) == -222);
	bChan5 = false;
	vRun(0, "OUTP ON,(@4:5)");						CHECK(xErr(0) == -221);
	bChan5 = true;
	vRun(0, "OUTP MAYBE");							CHECK(xErr(0) == -104);
	vRun(0, "OUTP ON (@1)");						CHECK(xErr(0) == -104);						// missing comma
	vRun(0, "OUTP");								CHECK(xErr(0) == -109);
	vRun(0, "OUTP ON,(@1),3");						CHECK(xErr(0) == -108);
	vRun(0, "OUTP ON,(@1");							CHECK(xErr(0) == -102);

	// REAL with unit, SI prefix, range, MIN/MAX/DEF
	vRun(0, "SOUR:VOLT 12.5");						CHECK(fabs(dVolt - 12.5) < 1e-9);
	vRun(0, "SOURCE:VOLTAGE:LEVEL 500 MV");			CHECK(fabs(dVolt - 0.5) < 1e-9);
	vRun(0, "SOUR:VOLT 2V");						CHECK(fabs(dVolt - 2.0) < 1e-9);
	vRun(0, "SOUR:VOLT MAX");						CHECK(fabs(dVolt - 25.0) < 1e-9);
	vRun(0, "SOUR:VOLT def");						CHECK(fabs(dVolt - 12.0) < 1e-9);
	vRun(0, "SOUR:VOLT 30");						CHECK(xErr(0) == -222 && fabs(dVolt - 12.0) < 1e-9);
	vRun(0, "SOUR:VOLT 12 A");						CHECK(xErr(0) == -131);
	vRun(0, "SOUR:VOLT abc");						CHECK(xErr(0) == -104);
	vRun(0, "SOUR:VOLT \"12\"");					CHECK(xErr(0) == -104);
	vRun(0, "SOUR:VOLT 1,2");						CHECK(xErr(0) == -108);
	vRun(0, "SOUR:VOLT");							CHECK(xErr(0) == -109);
	vRun(0, "SOUR:VOLT?");							CHECK(strcmp(acOut, "12.000\n") == 0);
	vRun(0, "TEST:DEL 50 MS");						CHECK(fabs(dDel - 0.05) < 1e-12);
	vRun(0, "TEST:DEL 5 US");						CHECK(xErr(0) == -222);						// below 1 ms

	// INT, KW, STR (quoted ';' and ',')
	vRun(0, "TEST:COUN 7.6");						CHECK(iCount == 8);
	vRun(0, "TEST:COUN 0");							CHECK(xErr(0) == -222);
	vRun(0, "TEST:MODE AUTO");						CHECK(iMode == 1);
	vRun(0, "TEST:MODE fixed");						CHECK(iMode == 0);
	vRun(0, "TEST:MODE FIX");						CHECK(iMode == 0);
	vRun(0, "TEST:MODE BAD");						CHECK(xErr(0) == -224);
	// M3: non-finite numeric parameters rejected as -104
	vRun(0, "SOUR:VOLT NAN");						CHECK(xErr(0) == -104);
	vRun(0, "SOUR:VOLT INF");						CHECK(xErr(0) == -104);
	vRun(0, "SOUR:VOLT -INF");						CHECK(xErr(0) == -104);
	vRun(0, "SOUR:VOLT 1e999");						CHECK(xErr(0) == -104);
	vRun(0, "TEST:COUN NAN");						CHECK(xErr(0) == -104);
	vRun(0, "TEST:NAME \"a,b;c\";TEST:COUN 3");		CHECK(strcmp(acName, "a,b;c") == 0 && iCount == 3);
	vRun(0, "TEST:NAME 'x y'");						CHECK(strcmp(acName, "x y") == 0);
	vRun(0, "TEST:NAME \"open");					CHECK(xErr(0) == -102);

	// errors: order, overflow (-350), per channel, ESR / STB
	vScpiErrClear(0);
	(void) u8ScpiEsr(0, true);
	vRun(0, "NOPE");								CHECK((u8ScpiEsr(0, false) & scpiESR_CME) != 0);
	vRun(0, "SOUR:VOLT 99");						CHECK((u8ScpiEsr(0, false) & scpiESR_EXE) != 0);
	CHECK((u8ScpiStb(0) & 0x04) != 0);												// EAV
	vRun(0, "SYST:ERR?");							CHECK(strcmp(acOut, "-113,\"Undefined header\"\n") == 0);
	vRun(0, "SYSTEM:ERROR:NEXT?");					CHECK(strcmp(acOut, "-222,\"Data out of range\"\n") == 0);
	vRun(0, "SYST:ERR?");							CHECK(strcmp(acOut, "0,\"No error\"\n") == 0);
	for (int i = 0; i < 20; ++i) vRun(0, "NOPE");
	CHECK(xScpiErrCount(0) == 16);
	{	int c, last = 0;
		while (xScpiErrPop(0, &c, NULL, 0)) last = c;
		CHECK(last == -350); }
	vRun(1, "NOPE");								CHECK(xScpiErrCount(1) == 1 && xScpiErrCount(0) == 0);
	vScpiErrClear(1);

	// secret, help, reference
	CHECK(bScpiLineSecret("SYST:PASS \"x\""));
	CHECK(bScpiLineSecret("*IDN?;SYSTEM:PASSWORD 'y'"));
	CHECK(!bScpiLineSecret("*IDN?;TEST:COUN 2"));
	vRun(0, "SYST:PASS \"abc\"");					CHECK(strcmp(acPass, "abc") == 0 && nOut == 0);
	vRun(0, "SYST:HELP:HEAD?");
	CHECK(strstr(acOut, "OUTPut[:STATe]?") != NULL && strstr(acOut, "OUTPut[:STATe],") != NULL);
	CHECK(nOut > 0 && acOut[nOut - 1] == '\n' && strchr(acOut, '\n') == acOut + nOut - 1);	// one line
	nOut = 0;
	acOut[0] = 0;
	CHECK(xScpiDumpJson(xWrite, NULL) > 0);
	CHECK(acOut[0] == '[' && strstr(acOut, "\"path\":\"SOURce:VOLTage[:LEVel]\"") != NULL && strstr(acOut, "\"unit\":\"V\"") != NULL);

	// IEEE kernel (scpi_ieee.c): *RST, *CLS, *ESE, *SRE, *STB, *ESR
	vScpiErrClear(0);
	(void) u8ScpiEsr(0, true);
	vRun(0, "NOPE;*RST");							CHECK(nRst == 1 && xScpiErrCount(0) == 1);	// *RST keeps the queue
	vRun(0, "*CLS");								CHECK(nCls == 1 && xScpiErrCount(0) == 0 && u8ScpiEsr(0, false) == 0);
	vRun(0, "*ESE 32;*ESE?");						CHECK(strcmp(acOut, "32\n") == 0);
	vRun(0, "*ESE 256");							CHECK(xErr(0) == -222);
	vRun(0, "*SRE 255;*SRE?");						CHECK(strcmp(acOut, "191\n") == 0);			// bit 6 cannot be enabled
	vRun(0, "*CLS;*SRE 0;NOPE;*STB?");				CHECK(strcmp(acOut, "36\n") == 0);			// EAV + ESB (CME, ESE 32)
	vRun(0, "*SRE 4;*STB?");						CHECK(strcmp(acOut, "100\n") == 0);			// + MSS
	vRun(0, "*ESR?;*ESR?");							CHECK(strcmp(acOut, "32\n0\n") == 0);		// read and clear
	vRun(0, "*CLS;*SRE 0;*ESE 255");				CHECK(xScpiErrCount(0) == 0);

	// *OPC, *OPC?, *WAI, *TST?, SYST:VERS?, SYST:ERR:COUN?
	iBusy = 0;
	vRun(0, "*OPC?");								CHECK(strcmp(acOut, "1\n") == 0 && iIdleTmo == scpiOPC_MS);
	iBusy = 1;
	vRun(0, "*OPC?");								CHECK(strcmp(acOut, "0\n") == 0);
	vRun(0, "*OPC");								CHECK((u8ScpiEsr(0, false) & scpiESR_OPC) == 0);
	bNoWait = true;
	vRun(0, "*WAI");								CHECK(iIdleTmo == 0);
	bNoWait = false;
	iBusy = 0;
	vRun(0, "*OPC");								CHECK((u8ScpiEsr(0, true) & scpiESR_OPC) != 0);
	iTst = 3;
	vRun(0, "*TST?");								CHECK(strcmp(acOut, "3\n") == 0);
	iTst = 0;
	vRun(0, "SYST:VERS?");							CHECK(strcmp(acOut, "1999.0\n") == 0);
	vRun(0, "NOPE;NOPE;SYST:ERR:COUN?");			CHECK(strcmp(acOut, "2\n") == 0);
	vRun(0, "*CLS");

	// STATus: condition, enable, event (latched, read and clear), summary bits, PRESet, *CLS
	uOper = 0x8200;									// bit 15 is dropped
	vRun(0, "STAT:OPER:COND?");						CHECK(strcmp(acOut, "512\n") == 0);
	vRun(0, "STAT:OPER:ENAB 512;STAT:OPER:ENAB?");	CHECK(strcmp(acOut, "512\n") == 0);
	vRun(0, "*STB?");								CHECK(strcmp(acOut, "128\n") == 0);			// OPER summary
	uOper = 0;
	vRun(0, "*STB?");								CHECK(strcmp(acOut, "128\n") == 0);			// latched in the event register
	vRun(0, "STAT:OPER?;STATUS:OPERATION:EVENT?");	CHECK(strcmp(acOut, "512\n0\n") == 0);
	vRun(0, "*STB?");								CHECK(strcmp(acOut, "0\n") == 0);
	vScpiStatEvent(0, 0x0400);
	vRun(1, "STAT:QUES?");							CHECK(strcmp(acOut, "1024\n") == 0);		// every channel
	vRun(0, "STAT:QUES:EVEN?");						CHECK(strcmp(acOut, "1024\n") == 0);
	uQues = 2;
	vRun(0, "STAT:QUES:COND?");						CHECK(strcmp(acOut, "2\n") == 0);
	uQues = 0;
	vRun(0, "STAT:QUES:ENAB 65535;STAT:QUES:ENAB?");	CHECK(strcmp(acOut, "32767\n") == 0);
	vRun(0, "STAT:PRES;STAT:OPER:ENAB?;STAT:QUES:ENAB?");	CHECK(strcmp(acOut, "0\n0\n") == 0);
	vScpiStatEvent(1, 1);
	vRun(0, "*CLS;STAT:OPER?;STAT:QUES?");			CHECK(strcmp(acOut, "0\n0\n") == 0);
	vScpiStatClear(1);

	// line assembler (scpi_line.c)
	{	scpi_asm_t a;
		vScpiAsmInit(&a);
		vFeed(&a, "AB\r\nCD\n", 7);					CHECK(strcmp(acLines, "AB|CD|") == 0);
		vFeed(&a, "\r\n\n\r", 4);					CHECK(acLines[0] == 0);						// empty lines ignored
		vFeed(&a, "AX\bB\x7f C\n", 8);				CHECK(strcmp(acLines, "A C|") == 0);		// backspace, delete
		vFeed(&a, "A\tB\n", 4);						CHECK(strcmp(acLines, "A\tB|") == 0);
		vFeed(&a, "A\x01" "B\nX\n", 6);				CHECK(strcmp(acLines, "E-102|X|") == 0);
		vFeed(&a, "A\rB\r", 4);						CHECK(strcmp(acLines, "A|B|") == 0);
		char Big[scpiLINE_MAX + 2];
		memset(Big, 'x', sizeof(Big));
		Big[scpiLINE_MAX] = '\n';
		vFeed(&a, Big, scpiLINE_MAX + 1);			CHECK(strlen(acLines) == scpiLINE_MAX + 1);	// 512 characters: a line
		Big[scpiLINE_MAX] = 'x';
		Big[scpiLINE_MAX + 1] = '\n';
		vFeed(&a, Big, scpiLINE_MAX + 2);			CHECK(strcmp(acLines, "E-363|") == 0);
	}

	// line lock (host stub) and xScpiAsmRun
	CHECK(xScpiLineTake(0) == 0);
	CHECK(xScpiLineTake(0) == -1);
	vScpiLineGive();
	{	scpi_asm_t a;
		vScpiAsmInit(&a);
		vCtx(0);
		const char * s = "*IDN?\n";
		for (const char * p = s; *p; ++p) CHECK(xScpiAsmRun(&sCtx, &a, xScpiAsmFeed(&a, (uint8_t) *p), -1) == 0);
		CHECK(strcmp(acOut, "KSS,TEST,0,1\n") == 0);
		vCtx(0);
		CHECK(xScpiLineTake(0) == 0);				// another transport holds the lock: nothing runs
		int Rv = 0;
		for (const char * p = s; *p; ++p) Rv = xScpiAsmRun(&sCtx, &a, xScpiAsmFeed(&a, (uint8_t) *p), 0);
		CHECK(Rv == -1 && nOut == 0);
		vScpiLineGive();
		vCtx(0);
		for (const char * p = "A\x01\n"; *p; ++p) (void) xScpiAsmRun(&sCtx, &a, xScpiAsmFeed(&a, (uint8_t) *p), -1);
		CHECK(nOut == 0 && xErr(0) == -102);
	}

	printf("scpi: %d checks, %d failed\n", nCheck, nFail);
	return nFail ? 1 : 0;
}
