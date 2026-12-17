// SPDX-License-Identifier: MIT
// scpi.h - Copyright (c) 2026 - André M Maree / KSS Technologies (Pty) Ltd.
//
// SCPI host core, table-driven. A project describes each command in a table row: its header path, the parameters of
// the set and the query form (type, unit, range, default, keywords) and one handler per form. The core matches the
// header, splits and checks every parameter against the table, and calls the handler with typed, valid values. The
// handler does the work and gives the reply; it never parses text. The same core serves several projects unchanged.
//
// Origin: ate-esp-testbed jig/main/scpi.c (matcher, reply rule, per-channel error queue and status, line rules),
// generalised 2026-11-20 for ate-pdu-ext6ch (docs/firmware/scpi-plan.md section 6).
//
// Reply rule (testbed docs/99 A section 4.1): EVERY query unit produces exactly ONE reply line. A query that fails
// (undefined header, bad parameter, refused) produces an EMPTY line and queues its error. A set produces nothing.
//
// Files: scpi.c (matcher, parameters, errors, status), scpi_ieee.c (IEEE 488.2 / SCPI-99 kernel table), scpi_line.c
// (line assembler, line lock), scpi_tcp.c (SCPI-RAW server, ESP-IDF only). Native tests: test/run.sh.

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ########################################### limits ##############################################

#ifndef scpiLINE_MAX
	#define scpiLINE_MAX		512						// characters of one line, without the terminator
#endif
#ifndef scpiREPLY_MAX
	#define scpiREPLY_MAX		1024					// one reply line (longer replies: xScpiReplyBlock)
#endif
#ifndef scpiPAR_MAX
	#define scpiPAR_MAX			8						// parameters of one command form
#endif
#ifndef scpiTAB_MAX
	#define scpiTAB_MAX			16						// tables, the IEEE kernel included
#endif
#ifndef scpiOPC_MS
	#define scpiOPC_MS			120000					// *OPC, *OPC?, *WAI: longest wait for pfIdle
#endif
#define scpiERR_DEPTH_MAX		32						// error queue entries per channel (cfg ErrDepth <= this)
#define scpiERR_MSG				48						// error text, including the terminator
#define scpiCHAN_MAX			4						// transport channels with their own queue and status
#define scpiCLIST_MAX			32						// channel list: up to 32 channels (bit = channel - ChanFirst)

// ########################################### tables ##############################################

typedef enum {
	scpiT_INT = 1,										// integer NR1; a real is rounded; unit suffix allowed if pcUnit
	scpiT_REAL,											// real NR2/NR3; unit suffix with SI prefix if pcUnit
	scpiT_BOOL,											// ON | OFF | number (0 = OFF, else ON)
	scpiT_KW,											// one of ppcKw (SCPI mnemonics, e.g. "ONCE", "AUTO"); value = index
	scpiT_STR,											// quoted or plain string; value = pointer into the line
	scpiT_CLIST,										// channel list "(@1,3:5)"; value = mask, bit = channel - ChanFirst
} scpi_type_e;

enum {													// scpi_par_t.Flags
	scpiPF_OPT = 0x01,									// may be absent: the value is Def (CLIST: mask 0), Given bit clear
	scpiPF_MMD = 0x02,									// MINimum | MAXimum | DEFault accepted (INT, REAL)
};

enum {													// scpi_cmd_t.Flags
	scpiCF_SECRET = 0x01,								// the line carries a password: never echoed or logged
	scpiCF_LOCAL_OK = 0x02,								// runs while the instrument is locked to another channel
};

typedef struct scpi_par_t {
	const char * pcName;								// for help, the reference and error texts
	uint8_t Type;										// scpi_type_e
	uint8_t Flags;										// scpiPF_*
	const char * pcUnit;								// base unit ("V", "A", "W", "S", "HZ", "OHM"), NULL = no suffix
	double Min, Max, Def;								// range (Min < Max: outside = -222); MIN/MAX/DEF map here
	const char * const * ppcKw;							// scpiT_KW: the keywords, NULL-terminated
} scpi_par_t;

typedef union { int32_t i; double d; uint32_t mask; const char * s; } scpi_val_t;

typedef struct scpi scpi_t;
typedef int (*scpi_fn_t)(scpi_t * psCtx, const scpi_val_t * pV, int nV);	// 0, or a SCPI error code (core queues it)

typedef struct scpi_cmd_t {
	const char * pcPath;								// "OUTPut[:STATe]"; UPPER = short form, lower = long rest, [..] optional
	uint8_t Flags;										// scpiCF_*
	const scpi_par_t * psSet;	uint8_t nSet;			// parameters of the set form
	scpi_fn_t pfSet;									// NULL = no set form
	const scpi_par_t * psQry;	uint8_t nQry;			// parameters of the query form
	scpi_fn_t pfQry;									// NULL = no query form
	const char * pcHelp;								// one line for the generated reference
} scpi_cmd_t;

typedef struct scpi_table_t {
	const char * pcName;								// "IEEE", "PDU", "PSU" ...
	const scpi_cmd_t * psCmd;
	uint16_t nCmd;
} scpi_table_t;

// ######################################## configuration ##########################################

typedef struct scpi_cfg_t {
	const char * pcIdn;									// *IDN? reply
	uint8_t ChanFirst, ChanLast;						// channel numbers on the wire (PDU 1..6, testbed 0..7)
	bool (*pfChanOK)(int Ch);							// present / usable now; NULL = all in range (else -221)
	uint8_t ErrDepth;									// error queue per channel, 1..scpiERR_DEPTH_MAX (0 = 16)
	uint8_t nChan;										// transport channels 1..scpiCHAN_MAX (0 = 1)
	void (*pfRst)(void);								// *RST device part; NULL = nothing
	void (*pfCls)(void);								// *CLS device part (sticky device flags); NULL = nothing
	int (*pfTst)(void);									// *TST? result; NULL = 0
	int (*pfIdle)(int TmoMs);							// *OPC / *WAI: wait up to TmoMs; 0 = idle; NULL = always idle
	uint32_t (*pfOper)(void), (*pfQues)(void);			// STATus:OPERation / QUEStionable condition; NULL = 0
	bool (*pfGate)(const scpi_cmd_t * psCmd, bool bQuery);	// false = refuse now (-221); NULL = no gate
	uint16_t TcpPort;									// 0 = 5025
	uint16_t TcpIdleS;									// session dropped after this many s without input; 0 = 60
	uint8_t TcpCore, TcpPrio;							// task core; priority (0 = 5)
	uint16_t TcpStack;									// task stack; 0 = 6144
} scpi_cfg_t;

// ###################################### program-message context ##################################

struct scpi {
	int (*pfWrite)(const void * p, int n, void * pvUd);	// the transport; NULL = no reply wanted
	void * pvUd;
	uint8_t Chan;										// transport channel: its own error queue and status (TCP = 0)
	bool bNoWait;										// this transport must not block: *OPC / *WAI do not wait
	// set by the core for the handler:
	const scpi_cmd_t * psCmd;							// the command being run
	bool bQuery;
	uint32_t Given;										// bit i = parameter i was in the message
	char * pcArgs;										// the raw parameter text (already split; for diagnostics)
	char caReply[scpiREPLY_MAX];
	int nReply;
	bool bReplied;										// the handler wrote its own reply (block / stream)
};

// ############################################# API ###############################################

int  xScpiStart(const scpi_cfg_t * psCfg);				// 0 = ok; keeps a copy of the configuration; clears the tables
														// and adds the IEEE kernel (scpi_ieee.c) as the first table
const scpi_cfg_t * psScpiCfg(void);
int  xScpiAdd(const scpi_table_t * psTab);				// 0 = ok, -1 = full / NULL. The first match wins: a project row
														// cannot replace a kernel row (use the pfRst ... hooks)
void vScpiExec(scpi_t * psCtx, char * pcLine);			// one line (';' program messages); mutates the line. Caller
														// holds the line lock when transports share the core

// replies (handlers)
void vScpiReply(scpi_t * psCtx, const char * pcFmt, ...) __attribute__((format(printf, 2, 3)));
void vScpiReplyAdd(scpi_t * psCtx, const char * pcFmt, ...) __attribute__((format(printf, 2, 3)));	// append
int  xScpiReplyBlock(scpi_t * psCtx, const void * p, int n);	// "#<d><len>" + bytes + NL to the transport; -1 = none

// errors (per channel)
void vScpiError(scpi_t * psCtx, int Code, const char * pcMsg);	// queue; msg NULL = the standard text
int  xScpiErrPop(int Chan, int * pCode, char * pcMsg, int Len);	// 1 = popped, 0 = empty (0,"No error")
int  xScpiErrCount(int Chan);
void vScpiErrClear(int Chan);
const char * pcScpiStdErr(int Code);

// IEEE 488.2 status (per channel)
enum { scpiESR_OPC = 0x01, scpiESR_QYE = 0x04, scpiESR_DDE = 0x08, scpiESR_EXE = 0x10, scpiESR_CME = 0x20,
	scpiESR_PON = 0x80 };
uint8_t u8ScpiEsr(int Chan, bool bClear);
void vScpiEsrOr(int Chan, uint8_t Bits);
void vScpiEseSet(int Chan, uint8_t v);	uint8_t u8ScpiEse(int Chan);
void vScpiSreSet(int Chan, uint8_t v);	uint8_t u8ScpiSre(int Chan);
void vScpiQuesEnaSet(int Chan, uint16_t v);	uint16_t u16ScpiQuesEna(int Chan);
void vScpiOperEnaSet(int Chan, uint16_t v);	uint16_t u16ScpiOperEna(int Chan);
// SCPI-99 status: event register = condition bits latched (sampled at each status read, and set by vScpiStatEvent),
// cleared when read (STAT:...[:EVENt]?) and by *CLS. Bit 15 is never used.
uint16_t u16ScpiOperEvt(int Chan, bool bClear);
uint16_t u16ScpiQuesEvt(int Chan, bool bClear);
void vScpiStatEvent(uint16_t Oper, uint16_t Ques);		// latch event bits in every channel (short device events)
void vScpiStatClear(int Chan);							// clear the OPER and QUES event registers (*CLS)
uint8_t u8ScpiStb(int Chan);							// bit 2 EAV, 3 QUES summary, 5 ESB, 6 MSS, 7 OPER summary

// helpers
bool bScpiGiven(const scpi_t * psCtx, int i);			// parameter i was in the message
int  xScpiChanNum(int Bit);								// channel number of mask bit Bit
int  xScpiHelpStream(scpi_t * psCtx);					// all headers, one line, to the transport; -1 = none
int  xScpiDumpJson(int (*pfWrite)(const void * p, int n, void * pvUd), void * pvUd);	// tables as JSON (reference)
bool bScpiLineSecret(const char * pcLine);				// a program message of the line has a scpiCF_SECRET header

// ###################################### line assembler, line lock (scpi_line.c) ##################
// Every transport (TCP, console, web) builds its line here, so the rules are the same on every channel (testbed
// 0.5.1.136):
//   CR, LF or CR LF end a line; an empty line is ignored.
//   Backspace (0x08, 0x7F) removes the last character.
//   Tab (0x09) and 0x20..0xFF are kept (the parser treats tab as white space).
//   Any other control character: the line is rejected at its end with -102 Syntax error, nothing runs.
//   More than scpiLINE_MAX characters: the line is rejected at its end with -363 Input buffer overrun, nothing runs.
// The line lock: one line runs at a time across all transports (handlers and status are not re-entrant).

typedef struct {
	char acBuf[scpiLINE_MAX + 1];						// the line, NUL-terminated; valid after scpiASM_LINE until the next feed
	int Len;
	int Err;											// with scpiASM_REJECT: the SCPI error code (-363 or -102)
	uint8_t bCr, bOver, bCtl, bDone;
} scpi_asm_t;

enum { scpiASM_REJECT = -1, scpiASM_MORE = 0, scpiASM_LINE = 1 };

void vScpiAsmInit(scpi_asm_t * psAsm);
int  xScpiAsmFeed(scpi_asm_t * psAsm, uint8_t c);		// one input byte: MORE, LINE (run acBuf) or REJECT (queue Err)
int  xScpiLineTake(int TmoMs);							// 0 = held, -1 = not in TmoMs (< 0 = wait for ever)
void vScpiLineGive(void);
int  xScpiAsmRun(scpi_t * psCtx, scpi_asm_t * psAsm, int Rv, int TmoMs);	// Rv from xScpiAsmFeed, under the lock: LINE
														// runs, REJECT queues Err. 0 = done, -1 = lock not got (nothing ran)

// ###################################### SCPI-RAW server (scpi_tcp.c, ESP-IDF only) ###############
// TCP port cfg TcpPort, transport channel 0. ONE session: a second connection is accepted and closed at once, without a
// byte. TCP_NODELAY; keepalive 10 s / 5 s / 3 probes; the session is dropped after TcpIdleS without input.
int  xScpiTcpStart(void);								// after xScpiStart; 0 = task started
bool bScpiTcpUp(void);									// listening
bool bScpiTcpSession(void);								// a client is connected

#ifdef __cplusplus
}
#endif
